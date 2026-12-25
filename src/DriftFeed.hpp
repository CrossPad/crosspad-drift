// SPDX-License-Identifier: GPL-3.0-or-later
//
// What Drift's screen shows, as bytes: a CrossPad sends it to the computer
// that shows it (crosspad-gui twin/app_feed.h). Drift plays itself, so two
// messages: the state (layers, scene, texts, timers; when it changed) and the
// visual's frame (20 a second, about 35 bytes), which the computer draws as
// it comes. What arrives is another program's: every field is checked and one
// that is out of range drops the whole message. Plain C++, no LVGL.
#pragma once

#include "DriftTables.hpp"

#include <cstddef>
#include <cstdint>

namespace drift {

struct ScreenState {
    enum : uint16_t { kFreeze = 1, kEvolve = 2, kRec = 4, kRecCut = 8, kAwake = 16, kChrome = 32, kList = 64, kFlags = 127 };
    uint16_t flags = kAwake;
    uint8_t scene = 0, mood = 0, root = 0, stack = 0;
    uint8_t drift = 4;                         // the speed in quarters, 1..8
    uint8_t bright = 55, space = 60, volume = 75;
    uint16_t on = 0;                           // a bit per layer
    uint8_t level[kLayers] = {};               // 0..100
    uint8_t sleep = 0;                         // minutes: 0, 15, 30, 60
    uint32_t rain = 0;                         // where the rain's drops come from
    uint8_t flashes = 0;                       // counts the messages in the middle
    char flash[32] = "", sub[48] = "";         // ... and the last one
    /* These change by themselves, so they are last. */
    uint8_t flashAge = 255;                    // in 10 ms
    uint32_t sleepLeft = 0, evolveLeft = 0;    // ms
    uint32_t recMs = 0, recCutMs = 0;
};

struct ScreenFrame {
    enum : uint8_t { Star, Ring, Grain };
    static constexpr int kSparks = 8;
    bool freeze = false, odd = false;          // odd: a frame the vinyl's specks skip
    bool status = false;                       // the status line was written again with it
    float vt = 0;                              // the visual's time
    uint8_t ms = 50;                           // since the frame before, 0..200
    uint8_t level = 0, kick = 0;               // 0..255
    uint32_t rng = 1;                          // the dice before this frame's specks
    uint8_t vis[kLayers] = {};                 // how far each layer has faded in, 0..255
    uint8_t n = 0;                             // what was born since the frame before
    struct Spark { uint8_t type; uint16_t x; uint8_t y; } spark[kSparks] = {};
};

constexpr size_t kStateTail = 17;              // the bytes that move by themselves
constexpr size_t kStateBytes = 2 + 2 + 8 + 2 + kLayers + 1 + 4 + 1 + 32 + 48 + kStateTail;   // at most
constexpr size_t kFrameBytes = 2 + 1 + 4 + 3 + 4 + kLayers + 1 + ScreenFrame::kSparks * 4;   // at most

/// Into @p out (kStateBytes / kFrameBytes of room); the bytes written.
size_t encodeState(const ScreenState& s, uint8_t* out);
size_t encodeFrame(const ScreenFrame& f, uint8_t* out);
/// False, and @p out untouched, for anything that is not whole and in range.
bool decodeState(const uint8_t* data, size_t len, ScreenState& out);
bool decodeFrame(const uint8_t* data, size_t len, ScreenFrame& out);

} // namespace drift
