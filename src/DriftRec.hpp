// SPDX-License-Identifier: GPL-3.0-or-later
//
// REC's writer: a thread of its own drains the engine's recording ring into
// a WAV on the card, never the LVGL thread. Portable (pthread + stdio), so
// the host tests run the same loop against a file that cannot be written.
//
// A take ends in one of three ways and the screen is told which: stopped
// and closed (Saved), never opened (NoFile: no card), or cut by a write the
// card refused (Cut: full, pulled). A take that reaches the size a WAV can
// hold is closed and goes on in the next file, with nothing lost between.
#pragma once

#include <atomic>
#include <cstddef>
#include <cstdint>

namespace drift {

class DriftEngine;

class TakeWriter {
public:
    enum class End : uint8_t {
        None,      ///< nothing new to report
        Saved,     ///< stopped, the file is closed with its sizes written
        NoFile,    ///< the file could not be made: nothing was recorded
        Cut,       ///< a write or the close failed: the take ends where it failed
    };
    /// The next take's path into @p path; false = there is nowhere to write.
    /// Called on the writer's thread (it may touch the card).
    using PathFn = bool (*)(char* path, size_t size);

    /// The most stereo 16-bit frames one WAV holds: the file stays under
    /// 4 GB, which is both the RIFF size field and the most FAT gives a file
    /// (6 h 45 min at 44.1 kHz).
    static constexpr uint32_t kMaxFrames = (0xFFFFFFFFu - 44u) / 4u;

    TakeWriter() = default;
    ~TakeWriter() { stopAndWait(5000); }
    TakeWriter(const TakeWriter&) = delete;
    TakeWriter& operator=(const TakeWriter&) = delete;

    /// Start a take. False: the take before is still being written, or the
    /// thread could not be made; nothing is recording then.
    bool start(DriftEngine& engine, PathFn path, uint32_t maxFramesPerFile = kMaxFrames);
    /// End the take: the writer drains what was heard and closes the file.
    void stop();
    /// stop(), then wait until the file is closed. False: still open after
    /// @p timeoutMs. For whoever is about to restart or cut the power.
    bool stopAndWait(uint32_t timeoutMs);
    /// A take is being written or closed.
    bool busy() const { return state_.load() != State::Idle; }
    /// How the take ended, once; None until there is something to say.
    End takeEnd() { return end_.exchange(End::None); }
    /// Whole seconds written by the take that ended last, over all its files.
    uint32_t seconds() const { return seconds_.load(); }
    /// Files the take that ended last was written into.
    uint32_t files() const { return files_.load(); }

private:
    enum class State : uint8_t { Idle, Running, Stopping };
    static void* entry(void* self);
    void run();

    std::atomic<State> state_{State::Idle};
    std::atomic<End> end_{End::None};
    std::atomic<uint32_t> seconds_{0}, files_{0};
    DriftEngine* engine_ = nullptr;
    PathFn path_ = nullptr;
    uint32_t maxFrames_ = kMaxFrames;
    uint32_t rate_ = 44100;
};

} // namespace drift
