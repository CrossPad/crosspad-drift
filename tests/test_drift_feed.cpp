// SPDX-License-Identifier: GPL-3.0-or-later
//
// The live view's bytes (DriftFeed): there and back, and nothing that is not
// whole and in range gets in.

#include <catch2/catch_test_macros.hpp>

#include "DriftFeed.hpp"

#include <cstdio>
#include <cstring>
#include <limits>
#include <vector>

using namespace drift;

namespace {

ScreenState sample()
{
    ScreenState s;
    s.flags = ScreenState::kFlags;
    s.scene = kScenes - 1;
    s.mood = kMoods - 1;
    s.root = 6;
    s.stack = 1;
    s.drift = 8;
    s.on = 0xA5A5;
    for (int i = 0; i < kLayers; ++i) s.level[i] = (uint8_t)(i * 6);
    s.sleep = 60;
    s.rain = 0x12345678;
    s.flashes = 200;
    std::snprintf(s.flash, sizeof s.flash, "%s", "Seed planted");
    std::snprintf(s.sub, sizeof s.sub, "%s", "PAD 8  \xC2\xB7  GRAINS");
    s.flashAge = 3;
    s.sleepLeft = 60u * 60u * 1000u;
    s.evolveLeft = 1234;
    s.recMs = 99;
    s.recCutMs = 7;
    return s;
}

ScreenFrame frame()
{
    ScreenFrame f;
    f.freeze = f.odd = f.status = true;
    f.vt = 1234.5f;
    f.ms = 200;
    f.level = 10;
    f.kick = 255;
    f.rng = 0xCAFEBABE;
    for (int i = 0; i < kLayers; ++i) f.vis[i] = (uint8_t)(i * 17);
    f.n = 3;
    f.spark[0] = {ScreenFrame::Star, 319, 150};
    f.spark[1] = {ScreenFrame::Ring, 0, 0};
    f.spark[2] = {ScreenFrame::Grain, 100, 209};
    return f;
}

} // namespace

TEST_CASE("feed: the state there and back")
{
    uint8_t a[kStateBytes], b[kStateBytes];
    const size_t n = encodeState(sample(), a);
    REQUIRE(n <= kStateBytes);
    ScreenState s;
    REQUIRE(decodeState(a, n, s));
    REQUIRE(encodeState(s, b) == n);
    REQUIRE(std::memcmp(a, b, n) == 0);
    REQUIRE(s.sleepLeft == 60u * 60u * 1000u);
}

TEST_CASE("feed: the frame there and back")
{
    uint8_t a[kFrameBytes], b[kFrameBytes];
    const size_t n = encodeFrame(frame(), a);
    ScreenFrame f;
    REQUIRE(decodeFrame(a, n, f));
    REQUIRE(encodeFrame(f, b) == n);
    REQUIRE(std::memcmp(a, b, n) == 0);
    REQUIRE(f.spark[0].x == 319);
    REQUIRE(f.vt == 1234.5f);
}

TEST_CASE("feed: cut short, too long, another kind or version")
{
    uint8_t a[kStateBytes + 1] = {}, c[kFrameBytes + 1] = {};
    const size_t n = encodeState(sample(), a), m = encodeFrame(frame(), c);
    ScreenState s;
    ScreenFrame f;
    for (size_t l = 0; l < n; ++l) REQUIRE_FALSE(decodeState(a, l, s));
    for (size_t l = 0; l < m; ++l) REQUIRE_FALSE(decodeFrame(c, l, f));
    REQUIRE_FALSE(decodeState(a, n + 1, s));
    REQUIRE_FALSE(decodeFrame(c, m + 1, f));
    REQUIRE_FALSE(decodeState(c, m, s));
    REQUIRE_FALSE(decodeFrame(a, n, f));
    a[1] = c[1] = 2;
    REQUIRE_FALSE(decodeState(a, n, s));
    REQUIRE_FALSE(decodeFrame(c, m, f));
}

TEST_CASE("feed: every state field out of range drops it")
{
    void (*const spoil[])(ScreenState&) = {
        [](ScreenState& s) { s.flags = 128; },
        [](ScreenState& s) { s.scene = kScenes; },
        [](ScreenState& s) { s.mood = kMoods; },
        [](ScreenState& s) { s.root = 7; },
        [](ScreenState& s) { s.stack = 2; },
        [](ScreenState& s) { s.drift = 0; },
        [](ScreenState& s) { s.drift = 9; },
        [](ScreenState& s) { s.bright = 101; },
        [](ScreenState& s) { s.space = 101; },
        [](ScreenState& s) { s.volume = 101; },
        [](ScreenState& s) { s.level[15] = 101; },
        [](ScreenState& s) { s.sleep = 20; },
        [](ScreenState& s) { s.flash[0] = '\n'; },
        [](ScreenState& s) { s.sub[0] = 1; },
        [](ScreenState& s) { s.sleepLeft = 60u * 60u * 1000u + 1; },
        [](ScreenState& s) { s.evolveLeft = 0xFFFFFFFFu; },
        [](ScreenState& s) { s.recMs = 0x80000000u; },
        [](ScreenState& s) { s.recCutMs = 0x80000000u; },
    };
    for (auto* f : spoil) {
        ScreenState s = sample(), out;
        f(s);
        uint8_t a[kStateBytes];
        REQUIRE_FALSE(decodeState(a, encodeState(s, a), out));
    }
}

TEST_CASE("feed: every frame field out of range drops it")
{
    void (*const spoil[])(ScreenFrame&) = {
        [](ScreenFrame& f) { f.vt = -1.0f; },
        [](ScreenFrame& f) { f.vt = 2e7f; },
        [](ScreenFrame& f) { f.vt = std::numeric_limits<float>::quiet_NaN(); },
        [](ScreenFrame& f) { f.vt = std::numeric_limits<float>::infinity(); },
        [](ScreenFrame& f) { f.ms = 201; },
        [](ScreenFrame& f) { f.rng = 0; },
        [](ScreenFrame& f) { f.spark[0].type = 3; },
        [](ScreenFrame& f) { f.spark[0].x = 320; },
        [](ScreenFrame& f) { f.spark[2].y = 240; },
    };
    for (auto* g : spoil) {
        ScreenFrame f = frame(), out;
        g(f);
        uint8_t a[kFrameBytes];
        REQUIRE_FALSE(decodeFrame(a, encodeFrame(f, a), out));
    }
    uint8_t a[kFrameBytes];
    ScreenFrame f = frame(), out;
    f.n = 0;
    const size_t n = encodeFrame(f, a);
    a[n - 1] = ScreenFrame::kSparks + 1;   // more sparks than there is room for
    REQUIRE_FALSE(decodeFrame(a, n, out));
    a[n - 1] = 0;
    a[2] = 8;                              // an unknown flag
    REQUIRE_FALSE(decodeFrame(a, n, out));
}
