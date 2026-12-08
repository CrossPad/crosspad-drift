// SPDX-License-Identifier: GPL-3.0-or-later
//
// REC's writer against real files: a take that is stopped, a card that is
// not there, a write the card refuses mid-take (/dev/full, and a real file
// under a file-size limit) and a take longer than one WAV holds.

#include <catch2/catch_test_macros.hpp>

#include "DriftEngine.hpp"
#include "DriftRec.hpp"

#include <sys/resource.h>
#include <sys/stat.h>
#include <unistd.h>

#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

using namespace drift;

namespace {

constexpr uint32_t kRate = 44100;
constexpr uint32_t kBlock = 64;

/// The render thread's part: the engine with one drone on, played in blocks.
struct Render {
    DriftEngine e;
    std::vector<float> in = std::vector<float>(kBlock * 2, 0.0f);
    std::vector<float> out = std::vector<float>(kBlock * 2, 0.0f);
    uint32_t frames = 0;

    Render()
    {
        e.onPrepare(kBlock, kRate);
        e.setMaster(1.0f, 0);
        e.setLayer(Warm, true, 1.0f);
    }
    void block()
    {
        e.process(in.data(), out.data(), kBlock);
        frames += kBlock;
        Event ev;
        while (e.popEvent(ev)) {}
    }
    void render(float sec)
    {
        const uint32_t blocks = (uint32_t)(sec * kRate / kBlock);
        for (uint32_t b = 0; b < blocks; ++b) block();
    }
    /// Plays on, at about real time x 8, until the writer has ended the take
    /// by itself; false = it was still writing after @p sec of audio.
    bool renderUntilEnded(TakeWriter& w, float sec)
    {
        const uint32_t blocks = (uint32_t)(sec * kRate / kBlock);
        for (uint32_t b = 0; b < blocks && w.busy(); ++b) {
            block();
            if (b % 8 == 7) usleep(1500);
        }
        return !w.busy();
    }
    /// The ring after @p sec more of playing: frames nobody asked for.
    uint32_t leftInRing(float sec)
    {
        render(sec);
        std::vector<int16_t> buf(2 * 4096);
        uint32_t total = 0, got;
        while ((got = e.readRecording(buf.data(), 4096)) > 0) total += got;
        return total;
    }
};

/* Where the takes of a test go: TakeWriter asks a plain function. */
std::string s_dir;
int s_next = 0;
const char* s_fixed = nullptr;

bool nextInDir(char* path, size_t size)
{
    std::snprintf(path, size, "%s/drift_%03d.wav", s_dir.c_str(), ++s_next);
    return true;
}
bool fixedPath(char* path, size_t size)
{
    std::snprintf(path, size, "%s", s_fixed);
    return true;
}
bool nowhere(char*, size_t) { return false; }

void freshDir()
{
    char tmpl[] = "/tmp/drift_rec_XXXXXX";
    REQUIRE(mkdtemp(tmpl) != nullptr);
    s_dir = tmpl;
    s_next = 0;
}
std::string take(int i)
{
    char p[64];
    std::snprintf(p, sizeof p, "%s/drift_%03d.wav", s_dir.c_str(), i);
    return p;
}

struct Wav {
    bool ok = false;
    uint32_t riffSize = 0, rate = 0, dataBytes = 0;
    uint16_t channels = 0, bits = 0;
    long fileBytes = 0;
    int16_t peak = 0;
};
uint32_t le32(const uint8_t* p) { return p[0] | (p[1] << 8) | (p[2] << 16) | ((uint32_t)p[3] << 24); }
Wav readWav(const std::string& path)
{
    Wav w;
    FILE* f = std::fopen(path.c_str(), "rb");
    if (!f) return w;
    uint8_t h[44];
    if (std::fread(h, 1, 44, f) == 44 && !std::memcmp(h, "RIFF", 4) && !std::memcmp(h + 8, "WAVEfmt ", 8) &&
        !std::memcmp(h + 36, "data", 4)) {
        w.ok = true;
        w.riffSize = le32(h + 4);
        w.channels = (uint16_t)(h[22] | (h[23] << 8));
        w.rate = le32(h + 24);
        w.bits = (uint16_t)(h[34] | (h[35] << 8));
        w.dataBytes = le32(h + 40);
        int16_t s;
        for (uint32_t i = 0; i < w.dataBytes / 2 && std::fread(&s, 2, 1, f) == 1; ++i) {
            w.peak = std::max<int16_t>(w.peak, (int16_t)std::abs(s));
        }
    }
    std::fseek(f, 0, SEEK_END);
    w.fileBytes = std::ftell(f);
    std::fclose(f);
    return w;
}

} // namespace

TEST_CASE("REC: a stopped take is a closed WAV of everything that was heard")
{
    freshDir();
    Render r;
    TakeWriter w;
    REQUIRE(w.start(r.e, nextInDir));
    REQUIRE(w.busy());
    REQUIRE_FALSE(w.start(r.e, nextInDir));        // one take at a time
    r.render(2.0f);
    REQUIRE(w.takeEnd() == TakeWriter::End::None);

    /* Whoever restarts the board waits on this: the file is closed when it
     * returns, so it is read here without another wait. */
    REQUIRE(w.stopAndWait(3000));
    REQUIRE_FALSE(w.busy());
    const Wav f = readWav(take(1));
    REQUIRE(f.ok);
    REQUIRE(f.rate == kRate);
    REQUIRE(f.channels == 2);
    REQUIRE(f.bits == 16);
    REQUIRE(f.dataBytes == r.frames * 4);
    REQUIRE(f.riffSize == 36 + f.dataBytes);
    REQUIRE(f.fileBytes == (long)(44 + f.dataBytes));
    REQUIRE(f.peak > 100);

    REQUIRE(w.takeEnd() == TakeWriter::End::Saved);
    REQUIRE(w.takeEnd() == TakeWriter::End::None);  // said once
    REQUIRE(w.seconds() == r.frames / kRate);
    REQUIRE(w.files() == 1);
    REQUIRE(r.e.recordingDropped() == 0);
    REQUIRE(r.leftInRing(0.5f) == 0);               // the engine stopped recording
}

TEST_CASE("REC: no card, no take: the start is refused out loud and nothing records")
{
    Render r;
    TakeWriter w;
    SECTION("the folder cannot be written")
    {
        s_fixed = "/nonexistent-drift-card/drift_001.wav";
        REQUIRE(w.start(r.e, fixedPath));
    }
    SECTION("there is nowhere to write")
    {
        REQUIRE(w.start(r.e, nowhere));
    }
    REQUIRE(r.renderUntilEnded(w, 5.0f));
    REQUIRE(w.takeEnd() == TakeWriter::End::NoFile);
    REQUIRE(w.seconds() == 0);
    REQUIRE(w.files() == 0);
    REQUIRE(r.leftInRing(0.5f) == 0);
}

TEST_CASE("REC: a write the card refuses cuts the take, says so, and stops the recording")
{
    /* /dev/full opens and then refuses every write, as a card with no free
     * cluster does. */
    Render r;
    TakeWriter w;
    s_fixed = "/dev/full";
    REQUIRE(w.start(r.e, fixedPath));
    REQUIRE(r.renderUntilEnded(w, 10.0f));
    REQUIRE(w.takeEnd() == TakeWriter::End::Cut);   // not Idle-and-silent: the screen is told
    REQUIRE(w.files() == 1);
    REQUIRE(r.leftInRing(0.5f) == 0);               // the engine is not left recording into a ring nobody reads

    /* STOP after the cut is not "Saved", and the next take can start. */
    w.stop();
    REQUIRE(w.takeEnd() == TakeWriter::End::None);
    freshDir();
    REQUIRE(w.start(r.e, nextInDir));
    r.render(0.5f);
    REQUIRE(w.stopAndWait(3000));
    REQUIRE(w.takeEnd() == TakeWriter::End::Saved);
    const Wav f = readWav(take(1));
    REQUIRE(f.ok);
    REQUIRE(f.dataBytes == (uint32_t)(0.5f * kRate / kBlock) * kBlock * 4);   // nothing of the cut take in front
}

TEST_CASE("REC: a take cut by a full card is closed and keeps what was written")
{
    /* A real file that may not grow past 256 kB: the write that crosses the
     * limit fails, as on a card that fills mid-take. */
    freshDir();
    constexpr rlim_t kLimit = 256 * 1024;
    struct rlimit old;
    REQUIRE(getrlimit(RLIMIT_FSIZE, &old) == 0);
    auto oldSig = std::signal(SIGXFSZ, SIG_IGN);
    struct rlimit lim = old;
    lim.rlim_cur = kLimit;
    REQUIRE(setrlimit(RLIMIT_FSIZE, &lim) == 0);

    Render r;
    TakeWriter w;
    const bool started = w.start(r.e, nextInDir);
    const bool ended = started && r.renderUntilEnded(w, 10.0f);
    w.stopAndWait(3000);
    setrlimit(RLIMIT_FSIZE, &old);
    std::signal(SIGXFSZ, oldSig);

    REQUIRE(started);
    REQUIRE(ended);
    REQUIRE(w.takeEnd() == TakeWriter::End::Cut);
    const Wav f = readWav(take(1));
    REQUIRE(f.ok);
    REQUIRE(f.fileBytes <= (long)kLimit);
    REQUIRE(f.fileBytes > 200 * 1024);
    /* The sizes say what the card took, not what was handed to stdio (the
     * last buffer never got there): whole frames, none past the file's end. */
    REQUIRE(f.dataBytes == (((uint32_t)f.fileBytes - 44) & ~3u));
    REQUIRE(f.riffSize == 36 + f.dataBytes);
    REQUIRE(f.peak > 100);
    REQUIRE(w.seconds() == 1);                      // 256 kB of 16-bit stereo at 44.1 kHz = 1.49 s
}

TEST_CASE("REC: a take longer than one WAV holds goes on in the next file, nothing lost")
{
    freshDir();
    Render r;
    TakeWriter w;
    constexpr uint32_t kPerFile = 20000;            // stands for TakeWriter::kMaxFrames
    REQUIRE(w.start(r.e, nextInDir, kPerFile));
    r.render(2.0f);
    REQUIRE(w.stopAndWait(3000));
    REQUIRE(w.takeEnd() == TakeWriter::End::Saved);

    const uint32_t full = r.frames / kPerFile, rest = r.frames % kPerFile;
    REQUIRE(rest != 0);
    REQUIRE(w.files() == full + 1);
    uint32_t total = 0;
    for (uint32_t i = 1; i <= full + 1; ++i) {
        const Wav f = readWav(take((int)i));
        REQUIRE(f.ok);
        REQUIRE(f.dataBytes == (i <= full ? kPerFile : rest) * 4);
        REQUIRE(f.fileBytes == (long)(44 + f.dataBytes));
        total += f.dataBytes / 4;
    }
    REQUIRE(total == r.frames);
    REQUIRE(w.seconds() == r.frames / kRate);
    REQUIRE(r.e.recordingDropped() == 0);
    struct stat st;
    REQUIRE(stat(take((int)full + 2).c_str(), &st) != 0);   // no empty file after the last
}

TEST_CASE("REC: the file limit is under 4 GB")
{
    REQUIRE((uint64_t)TakeWriter::kMaxFrames * 4 + 44 <= 0xFFFFFFFFull);
    REQUIRE((uint64_t)(TakeWriter::kMaxFrames + 1) * 4 + 44 > 0xFFFFFFFFull);
}
