// SPDX-License-Identifier: GPL-3.0-or-later
//
// Drift's picture, painted row by row straight into the draw buffer: the night
// sky, the drones' glows, rain, vinyl specks, the horizon, the sea, the
// heart's rings, stars and grains. As some eighty LVGL objects it took the
// whole of core 0 from three layers on (a frame 70-140 ms on the board):
// every one that moved was an area of its own, two dozen raindrops alone
// overran LVGL's list of areas and brought the whole screen each frame, and
// a wave a few pixels high invalidated its object from the top of the screen.
//
// No LVGL here: the host tests paint with it too.
#pragma once

#include <cstdint>

namespace drift {

struct Rect {
    int x1 = 0, y1 = 0, x2 = -1, y2 = -1;      // both ends inside
    bool empty() const { return x1 > x2 || y1 > y2; }
};

class Painter {
public:
    static constexpr int W = 320, H = 240, kHorizon = 172;
    static constexpr int kRain = 24, kSpecks = 8, kStars = 20, kGrains = 16, kRings = 4, kGlows = 4;
    static constexpr int kRects = 24;          // more places than this and they go as bands

    /// Something small: a filled box, or a disc.
    struct Dot {
        int16_t x = 0, y = 0;
        uint8_t w = 0, h = 0, opa = 0, disc = 0;
        bool operator==(const Dot& o) const
        {
            return x == o.x && y == o.y && w == o.w && h == o.h && opa == o.opa && disc == o.disc;
        }
    };
    struct Ring { float r = 0; uint8_t opa = 0; };
    struct Glow { float x = 0, y = 0; uint8_t opa = 0; };
    /// A line across the screen, a height (1/64 px) every 8 px.
    static constexpr int kStep = 8, kPoints = W / kStep + 1, kUnit = 64;
    struct Curve { int16_t y[kPoints] = {}; uint8_t opa = 0; };

    /// What to paint. Filled by the screen, then taken by commit().
    struct Scene {
        uint32_t top = 0, bottom = 0, a = 0xFFFFFF, b = 0xFFFFFF;      // 0xRRGGBB
        bool frozen = false;                   // a blue tint over it all
        Glow glow[kGlows];
        Dot rain[kRain], speck[kSpecks], star[kStars], grain[kGrains];
        Curve curve[1 + 3];                    // the horizon, the sea
        Ring ring[kRings];
    } next;

    /// next becomes what row() paints; what differs from before into @p out
    /// (kRects of room), the count returned.
    int commit(Rect* out);

    /// Row @p y, pixels @p x1 .. @p x2 of it, RGB565. The pointer is to x1 and
    /// good until the next call.
    const uint16_t* row(int y, int x1, int x2);

private:
    static constexpr int kCell = 4, kCols = W / kCell + 1, kBand = 30, kBands = H / kBand;
    struct Ink { uint32_t spread = 0; int16_t deep[3] = {}; };     // for a row, and for the sky's lattice
    struct Line { int cell = -1, from = 0, to = -1; int16_t c[kCols * 3]; };
    Ink ink(uint32_t rgb) const;
    void add(Rect r);
    void compare(const Dot* was, const Dot* now, int n);
    void compare(const Curve& was, const Curve& now);
    const Line& lattice(int cell, int from, int to);
    void sky(int y, int x1, int x2);
    void dots(const Dot* d, int n, const Ink& c, int y, int x1, int x2);
    void curve(const Curve& l, const Ink& c, int y, int x1, int x2);
    void ring(const Ring& r, const Ink& c, int y, int x1, int x2);

    Scene now_;
    bool first_ = true;
    Ink a_, b_, white_, top_, bottom_;
    int curveTop_[4] = {}, curveEnd_[4] = {};
    Line line_[2];
    int lineAt_ = 0;
    uint16_t px_[W + 2 * kCell];
    Rect rect_[kRects];
    int rects_ = 0, bandFrom_[kBands], bandTo_[kBands];
};

} // namespace drift
