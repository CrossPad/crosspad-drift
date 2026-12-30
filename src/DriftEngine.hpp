// SPDX-License-Identifier: GPL-3.0-or-later
//
// Drift's sound: an ambient machine that plays itself. Its heart is a chord
// that morphs: five voices that glide, every few seconds, to the nearest
// tones of the next chord of the scale, played by up to four drones (a warm
// pad, strings, noise through resonators tuned to the chord, a sub). Over it
// four melody instruments, four textures and four pulses -- every one
// synthesised here, the generator included: the chord's morph, the
// sixteenth-note clock, the random walk the melodies take and the pulse
// patterns run sample-exact on the render thread, not on a screen timer.
//
// The screen and the pads set what plays through atomics; the engine sends
// back what it played (a note, a kick, a heartbeat, a grain) for the
// visuals through a lock-free ring. It runs as the processor of the board's
// FX bus (crosspad::IFxBus), whose input is only ever the microphones while
// MIC SEED listens.
#pragma once

#include "crosspad/audio/IAudioNode.hpp"

#include "DriftTables.hpp"

#include <atomic>
#include <cstdint>
#include <memory>

namespace drift {

/// Something the engine played, for the visuals.
struct Event {
    enum Type : uint8_t { Note, Kick, Heart, Grain };
    uint8_t type = Note;
    uint8_t layer = 0;
    uint8_t midi = 0;
};

class Voices;
struct VoicesGone { void operator()(Voices* v) const; };

class DriftEngine final : public crosspad::IAudioNode {
public:
    DriftEngine();
    ~DriftEngine() override;

    // ── From the screen and the pads (any thread) ─────────────────────────
    /// Layer @p layer on at @p level 0..1 (fades in over 3 s) or off (out
    /// over 4.5 s).
    void setLayer(int layer, bool on, float level);
    bool layerOn(int layer) const { return on_[layer].load(std::memory_order_relaxed); }
    /// Key and scale (kMoodDefs); the chord glides into it over @p glideMs.
    void setMood(int mood, uint32_t glideMs);
    /// The chord morphs to the next one every few seconds (EVOLVE); off, it
    /// holds the one playing.
    void setMorph(bool on) { morph_.store(on, std::memory_order_relaxed); }
    /// The chord playing now: its root's scale degree (0..6) and voicing.
    int chordRoot() const { return chordRoot_.load(std::memory_order_relaxed); }
    int chordStack() const { return chordStack_.load(std::memory_order_relaxed); }
    /// The volume 0..1 (an audio taper), smoothed.
    void setVolume(float v) { volume_.store(v, std::memory_order_relaxed); }
    /// The pulse and everything that breathes run at @p x times (0.25..2).
    void setDrift(float x) { drift_.store(x, std::memory_order_relaxed); }
    /// X = brightness (the tone filter), Y = space (the reverb), 0..1.
    void setSpace(float bright, float space)
    {
        bright_.store(bright, std::memory_order_relaxed);
        space_.store(space, std::memory_order_relaxed);
    }
    /// The moment held: nothing new is played, the reverb's tail stays.
    void setFreeze(bool on) { freeze_.store(on, std::memory_order_relaxed); }
    /// The whole machine to @p gain 0..1 over @p ms (the sleep timer).
    void setMaster(float gain, uint32_t ms);

    /// MIC SEED: the next ~3 s of the input become the Seed layer's grains.
    void startSeed() { seedReq_.store(true, std::memory_order_relaxed); }
    enum class SeedState : uint8_t { Idle, Listening, Planted, TooQuiet };
    SeedState seedState() const { return (SeedState)seedState_.load(std::memory_order_relaxed); }
    void clearSeedState() { seedState_.store((uint8_t)SeedState::Idle, std::memory_order_relaxed); }
    /// True once a mic take is what the Seed layer's grains read (false: the
    /// built-in seed). A refused take does not change it.
    bool seedFromMic() const { return seedFromMic_.load(std::memory_order_relaxed); }

    /// REC: the output into a ring a writer drains (readRecording()).
    void setRecording(bool on) { rec_.store(on, std::memory_order_relaxed); }
    /// Up to @p maxFrames recorded stereo frames, 16 bit interleaved; the
    /// writer's side of the ring (one reader only).
    uint32_t readRecording(int16_t* dst, uint32_t maxFrames);
    /// Frames the ring had no room for since the engine started.
    uint32_t recordingDropped() const { return recDropped_.load(std::memory_order_relaxed); }

    /// What was played since the last call, oldest first (one reader only).
    bool popEvent(Event& e);
    /// The output's peak over the last block, 0..1.
    float level() const { return level_.load(std::memory_order_relaxed); }
    /// The render's rate, once prepared (0 before).
    uint32_t sampleRate() const { return rate_; }

    // ── IAudioNode ─────────────────────────────────────────────────────────
    void process(const float* in, float* out, uint32_t frames) override;
    void onPrepare(uint32_t maxFrames, uint32_t sampleRate) override;
    /// The memory back, when no render is in process() any more; onPrepare() takes it anew.
    void unload();
    const char* name() const override { return "Drift"; }

private:
    friend class Voices;
    void step();
    void push(uint8_t type, uint8_t layer, uint8_t midi);

    std::atomic<bool> on_[kLayers];
    std::atomic<float> want_[kLayers];
    std::atomic<int> mood_{3};
    std::atomic<uint32_t> glideMs_{3000}, harmonyGen_{1};
    std::atomic<bool> morph_{true};
    std::atomic<int> chordRoot_{0}, chordStack_{0};
    std::atomic<float> volume_{0.75f};
    std::atomic<float> drift_{1.0f}, bright_{0.55f}, space_{0.6f};
    std::atomic<bool> freeze_{false}, rec_{false}, seedReq_{false}, seedFromMic_{false};
    std::atomic<float> masterWant_{1.0f};
    std::atomic<uint32_t> masterMs_{1500}, masterGen_{0};
    std::atomic<uint8_t> seedState_{0};
    std::atomic<float> level_{0.0f};
    std::atomic<uint32_t> recDropped_{0};

    // Events, RT -> UI.
    static constexpr uint32_t kEvents = 64;
    Event events_[kEvents];
    std::atomic<uint32_t> evW_{0}, evR_{0};

    // Recording, RT -> writer: 2^17 stereo frames (~3 s) of 16 bit.
    static constexpr uint32_t kRecFrames = 1u << 17;
    std::unique_ptr<int16_t[]> recRing_;
    std::atomic<uint32_t> recW_{0}, recR_{0};

    std::unique_ptr<Voices, VoicesGone> v_;
    uint32_t rate_ = 0;
    bool ready_ = false;
};

} // namespace drift
