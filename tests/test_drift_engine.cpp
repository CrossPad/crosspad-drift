#include <catch2/catch_test_macros.hpp>

#include "DriftEngine.hpp"

#include <chrono>
#include <cmath>
#include <cstdio>
#include <vector>

using namespace drift;

namespace {

constexpr uint32_t kRate = 44100;
constexpr uint32_t kBlock = 64;

struct Run {
    DriftEngine e;
    std::vector<float> in = std::vector<float>(kBlock * 2, 0.0f);
    std::vector<float> out = std::vector<float>(kBlock * 2, 0.0f);
    float peak = 0.0f;
    bool finite = true;
    uint32_t events = 0;

    Run()
    {
        e.onPrepare(kBlock, kRate);
        e.setMaster(1.0f, 0);
    }
    /// @p sec of output; @p tone feeds a 330 Hz sine at @p tone amplitude in.
    void render(float sec, float tone = 0.0f)
    {
        static uint32_t n = 0;
        peak = 0.0f;
        const uint32_t blocks = (uint32_t)(sec * kRate / kBlock);
        for (uint32_t b = 0; b < blocks; ++b) {
            for (uint32_t i = 0; i < kBlock; ++i, ++n) {
                const float s = tone * std::sin(2.0f * 3.14159265f * 330.0f * (float)n / kRate);
                in[2 * i] = in[2 * i + 1] = s;
            }
            e.process(in.data(), out.data(), kBlock);
            for (float v : out) {
                if (!std::isfinite(v)) finite = false;
                peak = std::max(peak, std::fabs(v));
            }
            Event ev;
            while (e.popEvent(ev)) ++events;
        }
    }
};

} // namespace

TEST_CASE("silent until a layer is on")
{
    Run r;
    r.render(2.0f);
    REQUIRE(r.finite);
    REQUIRE(r.peak < 1e-4f);
}

TEST_CASE("every layer on at once: sound, finite, never past full scale, at every corner of X/Y")
{
    for (float bright : {0.0f, 1.0f}) {
        for (float space : {0.0f, 1.0f}) {
            Run r;
            r.e.setSpace(bright, space);
            r.e.setMood(0, 0);
            for (int l = 0; l < kLayers; ++l) r.e.setLayer(l, true, 1.0f);
            r.e.setDrift(2.0f);
            r.render(12.0f);
            INFO("bright " << bright << " space " << space);
            REQUIRE(r.finite);
            REQUIRE(r.peak > 0.05f);
            REQUIRE(r.peak <= 1.0f);
            REQUIRE(r.events > 0);
        }
    }
}

TEST_CASE("each layer alone makes sound")
{
    for (int l = 0; l < kLayers; ++l) {
        Run r;
        r.e.setLayer(l, true, 1.0f);
        // A melody plays by chance, a sixteenth in twenty for the bells: ten seconds may hold none.
        r.render(kLayerDefs[l].family == Family::Melody ? 60.0f : 10.0f);
        INFO("layer " << kLayerDefs[l].name);
        REQUIRE(r.finite);
        REQUIRE(r.peak > 0.005f);
    }
}

TEST_CASE("a layer turned off fades out, the reverb rings out after")
{
    Run r;
    r.e.setSpace(0.5f, 0.3f);
    r.e.setLayer(Warm, true, 1.0f);
    r.render(5.0f);
    REQUIRE(r.peak > 0.05f);
    r.e.setLayer(Warm, false, -1.0f);
    r.render(5.0f);              // 4.5 s fade
    r.render(6.0f);              // the reverb's tail
    r.render(4.0f);
    REQUIRE(r.peak < 1e-3f);
}

TEST_CASE("every mood: the chord glides into it without blowing up")
{
    Run r;
    for (int l = Warm; l <= Sub; ++l) r.e.setLayer(l, true, 1.0f);
    for (int m = 0; m < kMoods; ++m) {
        r.e.setMood(m, 500);
        r.render(4.0f);
        REQUIRE(r.finite);
        REQUIRE(r.peak > 0.01f);
        REQUIRE(r.peak <= 1.0f);
    }
}

TEST_CASE("the chord morphs on its own, and holds with EVOLVE off")
{
    Run r;
    r.e.setLayer(Warm, true, 1.0f);
    r.e.setDrift(2.0f);                       // a morph every 7 s
    int changes = 0, last = r.e.chordRoot();
    for (int i = 0; i < 40; ++i) {
        r.render(1.0f);
        if (r.e.chordRoot() != last) { ++changes; last = r.e.chordRoot(); }
    }
    REQUIRE(changes >= 4);
    REQUIRE(r.finite);
    r.e.setMorph(false);
    last = r.e.chordRoot();
    r.render(30.0f);
    REQUIRE(r.e.chordRoot() == last);
}

TEST_CASE("volume 0 is silence, back up is sound")
{
    Run r;
    r.e.setLayer(Warm, true, 1.0f);
    r.render(4.0f);
    r.e.setVolume(0.0f);
    r.render(1.0f);
    r.render(0.5f);
    REQUIRE(r.peak < 1e-4f);
    r.e.setVolume(1.0f);
    r.render(1.0f);
    REQUIRE(r.peak > 0.05f);
}

TEST_CASE("FREEZE: nothing new is played")
{
    Run r;
    for (int l = Kick; l <= Kalimba; ++l) r.e.setLayer(l, true, 1.0f);
    r.render(3.0f);
    r.e.setFreeze(true);
    r.render(0.2f);
    const uint32_t before = r.events;
    r.render(5.0f);
    REQUIRE(r.events == before);
    r.e.setFreeze(false);
    r.render(5.0f);
    REQUIRE(r.events > before);
}

TEST_CASE("MIC SEED: a sound is planted, silence is refused")
{
    Run r;
    r.e.startSeed();
    r.render(0.1f, 0.3f);
    REQUIRE(r.e.seedState() == DriftEngine::SeedState::Listening);
    r.render(3.2f, 0.3f);
    REQUIRE(r.e.seedState() == DriftEngine::SeedState::Planted);

    Run q;
    q.e.startSeed();
    q.render(3.3f, 0.0f);
    REQUIRE(q.e.seedState() == DriftEngine::SeedState::TooQuiet);

    r.e.setLayer(Seed, true, 1.0f);
    r.render(6.0f);
    REQUIRE(r.finite);
    REQUIRE(r.peak > 0.01f);
    REQUIRE(r.peak <= 1.0f);
}

TEST_CASE("MIC SEED: a too-quiet retake keeps the take already planted")
{
    Run r;
    REQUIRE_FALSE(r.e.seedFromMic());
    r.e.startSeed();
    r.render(3.3f, 0.3f);
    REQUIRE(r.e.seedState() == DriftEngine::SeedState::Planted);
    REQUIRE(r.e.seedFromMic());
    r.e.clearSeedState();
    r.e.setLayer(Seed, true, 1.0f);
    r.render(6.0f);
    const float planted = r.peak;
    REQUIRE(planted > 0.05f);

    /* Pad 8 again in a quiet room: refused, and the grains go on reading
     * the take from before. */
    r.e.startSeed();
    r.render(3.3f, 0.0f);
    REQUIRE(r.e.seedState() == DriftEngine::SeedState::TooQuiet);
    REQUIRE(r.e.seedFromMic());
    r.e.clearSeedState();
    r.render(6.0f);
    REQUIRE(r.finite);
    REQUIRE(r.peak > 0.5f * planted);
}

TEST_CASE("MIC SEED: a too-quiet first take keeps the built-in seed")
{
    Run r;
    r.e.setLayer(Seed, true, 1.0f);
    r.render(6.0f);
    const float builtin = r.peak;
    REQUIRE(builtin > 0.05f);

    r.e.startSeed();
    r.render(3.3f, 0.0f);
    REQUIRE(r.e.seedState() == DriftEngine::SeedState::TooQuiet);
    REQUIRE_FALSE(r.e.seedFromMic());
    r.e.clearSeedState();
    r.render(6.0f);
    REQUIRE(r.peak > 0.5f * builtin);
}

TEST_CASE("MIC SEED: a loud retake replaces the take, levelled to its own peak")
{
    Run r;
    r.e.startSeed();
    r.render(3.3f, 0.3f);
    REQUIRE(r.e.seedState() == DriftEngine::SeedState::Planted);
    r.e.clearSeedState();
    r.e.setLayer(Seed, true, 1.0f);
    r.render(6.0f);
    const float first = r.peak;

    /* Ten times quieter, still over the gate: the new take plays, brought
     * up to the same level -- not the old buffer at the new gain (10x too
     * loud), not the new buffer at the old gain (10x too quiet). */
    r.e.startSeed();
    r.render(3.3f, 0.03f);
    REQUIRE(r.e.seedState() == DriftEngine::SeedState::Planted);
    REQUIRE(r.e.seedFromMic());
    r.e.clearSeedState();
    r.render(6.0f);
    REQUIRE(r.finite);
    REQUIRE(r.peak > 0.4f * first);
    REQUIRE(r.peak < 2.5f * first);
}

TEST_CASE("REC: what is heard reaches the ring")
{
    Run r;
    r.e.setLayer(Warm, true, 1.0f);
    r.e.setRecording(true);
    r.render(1.0f);
    std::vector<int16_t> buf(2 * 4096);
    uint32_t total = 0, got;
    int16_t peak = 0;
    while ((got = r.e.readRecording(buf.data(), 4096)) > 0) {
        total += got;
        for (uint32_t i = 0; i < 2 * got; ++i) peak = std::max<int16_t>(peak, (int16_t)std::abs(buf[i]));
    }
    REQUIRE(total == (uint32_t)(1.0f * kRate / kBlock) * kBlock);
    REQUIRE(peak > 100);
    REQUIRE(r.e.recordingDropped() == 0);
}

TEST_CASE("the master fades to silence and back")
{
    Run r;
    r.e.setLayer(Warm, true, 1.0f);
    r.render(4.0f);
    r.e.setMaster(0.0f, 1000);
    r.render(1.2f);
    r.render(0.5f);
    REQUIRE(r.peak < 1e-4f);
    r.e.setMaster(1.0f, 500);
    r.render(1.0f);
    REQUIRE(r.peak > 0.05f);
}

TEST_CASE("cost: every layer on (informational)")
{
    Run r;
    for (int l = 0; l < kLayers; ++l) r.e.setLayer(l, true, 1.0f);
    r.render(4.0f);
    const auto t0 = std::chrono::steady_clock::now();
    r.render(10.0f);
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    std::printf("all 16 layers: %.1f us per %u-frame block on this host\n", us / (10.0 * kRate / kBlock), kBlock);
    SUCCEED();
}
