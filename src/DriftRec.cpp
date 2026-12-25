// SPDX-License-Identifier: GPL-3.0-or-later
#include "DriftRec.hpp"

#ifdef ESP_PLATFORM
#include <pthread.h>
#include <unistd.h>
#else
#include <chrono>
#include <system_error>
#include <thread>
#endif

#include <algorithm>
#include <cstdio>
#include <memory>
#include <new>

#include <crosspad/audio/WavWriter.hpp>

#include "DriftEngine.hpp"

namespace drift {

namespace {
constexpr uint32_t kChunk = 2048;          // frames per write
constexpr uint32_t kIdleUs = 20000;        // the ring is empty: wait a little
#ifdef ESP_PLATFORM
constexpr size_t kPathMax = 64;
void idle() { usleep(kIdleUs); }
#else
constexpr size_t kPathMax = 512;           // the card is a folder of the computer's
void idle() { std::this_thread::sleep_for(std::chrono::microseconds(kIdleUs)); }
#endif

/* A cut take's header and its file disagree: the sizes say what was handed
 * to stdio, the card took less (the last buffer, or the write back of the
 * sizes itself was refused and they still read zero). Write the sizes the
 * file really has; they overwrite bytes the card already holds, so a full
 * card takes them. Not for a file past 2 GB (ftell is a long). */
void put32(uint8_t* p, uint32_t v)
{
    p[0] = (uint8_t)v; p[1] = (uint8_t)(v >> 8); p[2] = (uint8_t)(v >> 16); p[3] = (uint8_t)(v >> 24);
}
void sizesFromFile(const char* path)
{
    FILE* f = std::fopen(path, "r+b");
    if (!f) return;
    const long size = std::fseek(f, 0, SEEK_END) == 0 ? std::ftell(f) : -1;
    if (size >= (long)crosspad::WavWriter::kHeaderBytes) {
        const uint32_t data = ((uint32_t)size - crosspad::WavWriter::kHeaderBytes) & ~3u;   // whole stereo frames
        uint8_t b[4];
        put32(b, 36u + data);
        if (std::fseek(f, 4, SEEK_SET) == 0 && std::fwrite(b, 1, 4, f) == 4) {
            put32(b, data);
            if (std::fseek(f, 40, SEEK_SET) == 0) std::fwrite(b, 1, 4, f);
        }
    }
    std::fclose(f);
}
} // namespace

bool TakeWriter::start(DriftEngine& engine, PathFn path, uint32_t maxFramesPerFile)
{
    State idle = State::Idle;
    if (!path || !maxFramesPerFile || !state_.compare_exchange_strong(idle, State::Running)) return false;
    engine_ = &engine;
    path_ = path;
    maxFrames_ = maxFramesPerFile;
    rate_ = engine.sampleRate() ? engine.sampleRate() : 44100;
    end_.store(End::None);
    engine.setRecording(true);

#ifdef ESP_PLATFORM
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 6144);           // stdio + FATFS; a host refuses one this small and keeps its own
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_t t;
    const bool made = pthread_create(&t, &attr, entry, this) == 0;
    pthread_attr_destroy(&attr);
#else
    bool made = true;
    try {
        std::thread(entry, this).detach();
    } catch (const std::system_error&) {
        made = false;
    }
#endif
    if (!made) {
        engine.setRecording(false);
        state_.store(State::Idle);
    }
    return made;
}

void TakeWriter::stop()
{
    State running = State::Running;
    if (state_.compare_exchange_strong(running, State::Stopping) && engine_) engine_->setRecording(false);
}

bool TakeWriter::stopAndWait(uint32_t timeoutMs)
{
    stop();
    /* Whole ticks: on the board a usleep() shorter than one spins instead of
     * yielding, and the writer may be the task that is waited for. */
    for (uint32_t waited = 0; busy(); waited += kIdleUs / 1000) {
        if (waited >= timeoutMs) return false;
        idle();
    }
    return true;
}

void* TakeWriter::entry(void* self)
{
    static_cast<TakeWriter*>(self)->run();
    return nullptr;
}

void TakeWriter::run()
{
    DriftEngine& e = *engine_;
    crosspad::WavWriter wav;
    char path[kPathMax] = "";
    std::unique_ptr<int16_t[]> buf(new (std::nothrow) int16_t[kChunk * 2]);
    uint64_t frames = 0;        // over every file of the take
    uint32_t files = 0;
    End end = End::Saved;

    if (!buf || !path_(path, sizeof path) || !wav.open(path, rate_, 2)) {
        end = End::NoFile;
    } else {
        files = 1;
        while (end == End::Saved) {
            const uint32_t got = e.readRecording(buf.get(), kChunk);
            if (!got) {
                if (state_.load() == State::Stopping) break;
                idle();
                continue;
            }
            for (uint32_t done = 0; done < got;) {
                if (wav.frames() >= maxFrames_) {
                    /* The file is as long as a WAV gets: close it and go on
                     * in the next one. The ring (3 s) holds what is heard
                     * meanwhile. */
                    if (!wav.close() || !path_(path, sizeof path) || !wav.open(path, rate_, 2)) {
                        end = End::Cut;
                        break;
                    }
                    ++files;
                }
                const uint32_t n = std::min(got - done, maxFrames_ - wav.frames());
                if (!wav.write(buf.get() + 2 * done, n)) {
                    end = End::Cut;
                    break;
                }
                done += n;
                frames += n;
            }
        }
    }

    /* However it ended, the engine stops filling the ring (a cut take would
     * otherwise keep it recording, and awake, for good) and the file is
     * closed: what was written before a refused write is still a take. */
    e.setRecording(false);
    if (!wav.close() && end == End::Saved) end = End::Cut;
    if (end == End::Cut) sizesFromFile(path);
    /* Nothing of this take may open the next one: let the block the render
     * was in land, then empty the ring. */
    if (buf) {
        idle();
        while (e.readRecording(buf.get(), kChunk)) {}
    }
    seconds_.store((uint32_t)(frames / rate_));
    files_.store(files);
    end_.store(end);
    state_.store(State::Idle);
}

} // namespace drift
