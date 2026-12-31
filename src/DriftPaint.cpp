// SPDX-License-Identifier: GPL-3.0-or-later
#include "DriftPaint.hpp"

#include <algorithm>
#include <cmath>

namespace drift {

namespace {

constexpr int kDeep = 64;                      // the lattice's colours: 0..255 times this
constexpr int kReach = 72;                     // a glow ends this far from its middle
constexpr int kFall = 128;
/* A place of its own costs LVGL and the panel about what this many pixels more
 * in another one do (0.65 ms measured on the board, for a raindrop too). */
constexpr int kJoin = 2000;

/// How strong a glow is by the square of the distance, 0..4080.
struct Fall {
    int16_t at[kFall + 2];
    Fall()
    {
        for (int i = 0; i < kFall + 2; ++i) {
            const float d2 = (float)i / kFall;
            const float a = d2 >= 1 ? 0 : std::exp(-4.0f * d2) - std::exp(-4.0f) * std::sqrt(d2);
            at[i] = (int16_t)(std::max(a, 0.0f) * 4080.0f);
        }
    }
};
const Fall kFallOff;

/// Bayer's 4 x 4, 0..15: the sky's shades between the panel's 32 and 64 steps.
constexpr uint8_t kDither[4][4] = {{0, 8, 2, 10}, {12, 4, 14, 6}, {3, 11, 1, 9}, {15, 7, 13, 5}};

constexpr uint32_t kSpread = 0x07E0F81F;
inline uint16_t mix(uint16_t p, uint32_t ink, int a32)
{
    uint32_t d = (p | (uint32_t)p << 16) & kSpread;
    d = (d + (((ink - d) * (uint32_t)a32) >> 5)) & kSpread;
    return (uint16_t)(d | d >> 16);
}

inline Rect box(const Painter::Dot& d) { return {d.x, d.y, d.x + d.w - 1, d.y + d.h - 1}; }
inline Rect both(const Rect& a, const Rect& b)
{
    if (a.empty()) return b;
    if (b.empty()) return a;
    return {std::min(a.x1, b.x1), std::min(a.y1, b.y1), std::max(a.x2, b.x2), std::max(a.y2, b.y2)};
}
inline int area(const Rect& r) { return r.empty() ? 0 : (r.x2 - r.x1 + 1) * (r.y2 - r.y1 + 1); }

Rect box(const Painter::Glow& g)
{
    if (!g.opa) return {};
    /* The lattice spreads a cell's light over the cells around it. */
    return {(int)g.x - kReach - 5, (int)g.y - kReach - 5, (int)g.x + kReach + 5, (int)g.y + kReach + 5};
}
Rect box(const Painter::Ring& r)
{
    if (!r.opa) return {};
    const int o = (int)r.r + 2;
    return {Painter::W / 2 - o, Painter::kHorizon - o, Painter::W / 2 + o, Painter::kHorizon};
}

} // namespace

Painter::Ink Painter::ink(uint32_t rgb) const
{
    int c[3] = {(int)(rgb >> 16 & 255), (int)(rgb >> 8 & 255), (int)(rgb & 255)};
    if (now_.frozen) {
        static constexpr int kTint[3] = {0x4E, 0xA6, 0xD3};
        for (int i = 0; i < 3; ++i) c[i] += (kTint[i] - c[i]) * 20 / 255;
    }
    Ink k;
    const uint32_t p = (uint32_t)(c[0] >> 3) << 11 | (uint32_t)(c[1] >> 2) << 5 | (uint32_t)(c[2] >> 3);
    k.spread = (p | p << 16) & kSpread;
    /* Full scale is the panel's brightest step, or the dither would run past it. */
    k.deep[0] = (int16_t)(c[0] * kDeep * 248 / 255);
    k.deep[1] = (int16_t)(c[1] * kDeep * 252 / 255);
    k.deep[2] = (int16_t)(c[2] * kDeep * 248 / 255);
    return k;
}

/* ── What changed ────────────────────────────────────────────────────── */

void Painter::add(Rect r)
{
    r = {std::max(r.x1, 0), std::max(r.y1, 0), std::min(r.x2, W - 1), std::min(r.y2, H - 1)};
    if (r.empty()) return;
    for (int b = r.y1 / kBand; b <= r.y2 / kBand; ++b) {
        bandFrom_[b] = std::min(bandFrom_[b], r.x1);
        bandTo_[b] = std::max(bandTo_[b], r.x2);
    }
    /* Into the place it makes the least bigger; that one may then reach the next. */
    while (rects_ <= kRects) {
        int best = kJoin, at = -1;
        for (int i = 0; i < rects_; ++i) {
            const int more = area(both(rect_[i], r)) - area(rect_[i]) - area(r);
            if (more < best) best = more, at = i;
        }
        if (at < 0) break;
        r = both(rect_[at], r);
        rect_[at] = rect_[--rects_];
    }
    if (rects_ < kRects) rect_[rects_] = r;
    ++rects_;                                  // past kRects only counted: the bands have it
}

void Painter::compare(const Dot* was, const Dot* now, int n)
{
    for (int i = 0; i < n; ++i) {
        if (was[i] == now[i] || (!was[i].opa && !now[i].opa)) continue;
        const Rect o = was[i].opa ? box(was[i]) : Rect{}, p = now[i].opa ? box(now[i]) : Rect{}, u = both(o, p);
        if (area(u) <= 400) {                  // moved a little: one place, not two
            add(u);
        } else {
            add(o);
            add(p);
        }
    }
}

void Painter::compare(const Curve& was, const Curve& now)
{
    if (!was.opa && !now.opa) return;
    if (was.opa == now.opa && std::equal(was.y, was.y + kPoints, now.y)) return;
    int lo = H * kUnit, hi = 0;
    for (const Curve* c : {&was, &now}) {
        if (!c->opa) continue;
        const auto m = std::minmax_element(c->y, c->y + kPoints);
        lo = std::min<int>(lo, *m.first);
        hi = std::max<int>(hi, *m.second);
    }
    add({0, lo / kUnit - 1, W - 1, hi / kUnit + 2});
}

int Painter::commit(Rect* out)
{
    rects_ = 0;
    std::fill(bandFrom_, bandFrom_ + kBands, W);
    std::fill(bandTo_, bandTo_ + kBands, -1);
    const bool colours = next.top != now_.top || next.bottom != now_.bottom || next.a != now_.a || next.b != now_.b ||
                         next.frozen != now_.frozen;
    if (first_ || colours) {
        add({0, 0, W - 1, H - 1});
    } else {
        for (int i = 0; i < kGlows; ++i) {
            const Glow &w = now_.glow[i], &n = next.glow[i];
            if ((w.opa || n.opa) && (w.x != n.x || w.y != n.y || w.opa != n.opa)) add(both(box(w), box(n)));
        }
        compare(now_.rain, next.rain, kRain);
        compare(now_.speck, next.speck, kSpecks);
        compare(now_.star, next.star, kStars);
        compare(now_.grain, next.grain, kGrains);
        for (int i = 0; i < 4; ++i) compare(now_.curve[i], next.curve[i]);
        for (int i = 0; i < kRings; ++i) {
            if (now_.ring[i].opa || next.ring[i].opa) add(both(box(now_.ring[i]), box(next.ring[i])));
        }
    }
    first_ = false;
    now_ = next;
    if (colours || !a_.spread) {
        a_ = ink(now_.a);
        b_ = ink(now_.b);
        white_ = ink(0xFFFFFF);
        top_ = ink(now_.top);
        bottom_ = ink(now_.bottom);
    }
    for (int i = 0; i < 4; ++i) {
        const auto m = std::minmax_element(now_.curve[i].y, now_.curve[i].y + kPoints);
        curveTop_[i] = now_.curve[i].opa ? *m.first / kUnit : H;
        curveEnd_[i] = now_.curve[i].opa ? *m.second / kUnit + 1 : -1;
    }
    line_[0].cell = line_[1].cell = -1;

    /* The few places one by one, or -- when they are many, or together more
     * than the bands they lie in -- the bands. */
    int bands = 0, inBands = 0, inRects = 0;
    for (int b = 0; b < kBands; ++b) {
        if (bandTo_[b] < 0) continue;
        ++bands;
        inBands += (bandTo_[b] - bandFrom_[b] + 1) * kBand;
    }
    for (int i = 0; i < std::min(rects_, kRects); ++i) inRects += area(rect_[i]);
    if (rects_ <= kRects && inRects + rects_ * kJoin < inBands + bands * kJoin) {
        std::copy(rect_, rect_ + rects_, out);
        return rects_;
    }
    int n = 0;
    for (int b = 0; b < kBands; ++b) {
        if (bandTo_[b] < 0) continue;
        const Rect r = {bandFrom_[b], b * kBand, bandTo_[b], (b + 1) * kBand - 1};
        if (n && out[n - 1].x1 == r.x1 && out[n - 1].x2 == r.x2 && out[n - 1].y2 == r.y1 - 1) out[n - 1].y2 = r.y2;
        else out[n++] = r;
    }
    return n;
}

/* ── A row ───────────────────────────────────────────────────────────── */

/* The sky and the glows, worked out on a lattice of 4 px: both are smooth, and
 * a glow then moves by less than a pixel. The two lines a row lies between are
 * kept, the rows come from the top down. */
const Painter::Line& Painter::lattice(int cell, int from, int to)
{
    for (const Line& l : line_) {
        if (l.cell == cell && l.from <= from && l.to >= to) return l;
    }
    lineAt_ ^= 1;
    Line& l = line_[lineAt_];
    l.cell = cell;
    l.from = from;
    l.to = to;
    const int y = cell * kCell;
    int base[3];
    for (int k = 0; k < 3; ++k) base[k] = top_.deep[k] + (bottom_.deep[k] - top_.deep[k]) * std::min(y, H - 1) / (H - 1);
    for (int i = from; i <= to; ++i) {
        for (int k = 0; k < 3; ++k) l.c[3 * i + k] = (int16_t)base[k];
    }
    for (int i = 0; i < kGlows; ++i) {
        const Glow& g = now_.glow[i];
        const float dy = (float)y - g.y, span = (float)(kReach * kReach) - dy * dy;
        if (!g.opa || span <= 0) continue;
        const Ink& c = i & 1 ? a_ : b_;
        const int c0 = c.deep[0], c1 = c.deep[1], c2 = c.deep[2], opa = g.opa;
        const float half = std::sqrt(span);
        const int i1 = std::max(from, (int)((g.x - half) / kCell) + 1), i2 = std::min(to, (int)((g.x + half) / kCell));
        const float scale = (float)kFall / (float)(kReach * kReach);
        for (int x = i1; x <= i2; ++x) {
            const float dx = (float)(x * kCell) - g.x, at = (dx * dx + dy * dy) * scale;
            const int n = (int)at, f = (int)((at - (float)n) * 256.0f);
            if (n >= kFall) continue;
            const int fall = kFallOff.at[n] + (((kFallOff.at[n + 1] - kFallOff.at[n]) * f) >> 8);
            const int a = (fall * opa) >> 8;   // 0..4064 of 4096
            int16_t* p = l.c + 3 * x;
            p[0] = (int16_t)(p[0] + (((c0 - p[0]) * a) >> 12));
            p[1] = (int16_t)(p[1] + (((c1 - p[1]) * a) >> 12));
            p[2] = (int16_t)(p[2] + (((c2 - p[2]) * a) >> 12));
        }
    }
    return l;
}

/* Whole cells: px_[0] is the first pixel of the cell x1 is in. */
void Painter::sky(int y, int x1, int x2)
{
    const int from = x1 / kCell, to = x2 / kCell + 1, cell = y / kCell, f = y % kCell;
    const Line& u = lattice(cell, from, to);
    const Line& d = lattice(cell + 1, from, to);
    const uint8_t* t = kDither[y & 3];
    const int t0 = t[0] << 9, t1 = t[1] << 9, t2 = t[2] << 9, t3 = t[3] << 9;
    const int16_t *p = u.c + 3 * from, *q = d.c + 3 * from;
    uint16_t* o = px_;
    /* Times 16: a quarter of a cell down, a quarter across. */
    int r = p[0] * (4 - f) + q[0] * f, g = p[1] * (4 - f) + q[1] * f, b = p[2] * (4 - f) + q[2] * f;
    for (int i = from; i < to; ++i, o += kCell) {
        p += 3, q += 3;
        const int r2 = p[0] * (4 - f) + q[0] * f, g2 = p[1] * (4 - f) + q[1] * f, b2 = p[2] * (4 - f) + q[2] * f;
        const int dr = r2 - r, dg = g2 - g, db = b2 - b;
        int R = 4 * r, G = 4 * g, B = 4 * b;   // 255 is 255 * 1024 here: 5 bits from bit 13, 6 from 12
        o[0] = (uint16_t)((R + t0) >> 13 << 11 | (G + (t0 >> 1)) >> 12 << 5 | (B + t0) >> 13);
        R += dr, G += dg, B += db;
        o[1] = (uint16_t)((R + t1) >> 13 << 11 | (G + (t1 >> 1)) >> 12 << 5 | (B + t1) >> 13);
        R += dr, G += dg, B += db;
        o[2] = (uint16_t)((R + t2) >> 13 << 11 | (G + (t2 >> 1)) >> 12 << 5 | (B + t2) >> 13);
        R += dr, G += dg, B += db;
        o[3] = (uint16_t)((R + t3) >> 13 << 11 | (G + (t3 >> 1)) >> 12 << 5 | (B + t3) >> 13);
        r = r2, g = g2, b = b2;
    }
}

void Painter::dots(const Dot* d, int n, const Ink& c, int y, int x1, int x2)
{
    uint16_t* const o = px_ - (x1 & ~(kCell - 1));
    for (; n--; ++d) {
        const int v = y - d->y;
        if (!d->opa || v < 0 || v >= d->h) continue;
        const int from = std::max<int>(x1, d->x), to = std::min(x2, d->x + d->w - 1);
        const int a = (d->opa + 4) >> 3;
        if (!d->disc || d->w < 3) {
            for (int x = from; x <= to; ++x) o[x] = mix(o[x], c.spread, a);
            continue;
        }
        const float r = 0.5f * (float)d->w, dy = (float)v + 0.5f - r;
        for (int x = from; x <= to; ++x) {
            const float dx = (float)(x - d->x) + 0.5f - r;
            const float in = r + 0.5f - std::sqrt(dx * dx + dy * dy);
            if (in > 0) o[x] = mix(o[x], c.spread, in >= 1 ? a : (int)((float)a * in));
        }
    }
}

void Painter::curve(const Curve& l, const Ink& c, int y, int x1, int x2)
{
    uint16_t* const o = px_ - (x1 & ~(kCell - 1));
    const int at = y * kUnit;
    for (int i = x1 / kStep; i <= x2 / kStep; ++i) {
        const int y0 = l.y[i], dy = l.y[i + 1] - y0;
        if (std::min(y0, y0 + dy) > at + kUnit || std::max(y0, y0 + dy) < at - kUnit) continue;
        const int from = std::max(x1, i * kStep), to = std::min(x2, i * kStep + kStep - 1);
        for (int x = from; x <= to; ++x) {
            const int off = std::abs(y0 + dy * (x - i * kStep) / kStep - at);
            if (off < kUnit) o[x] = mix(o[x], c.spread, ((kUnit - off) * l.opa + 256) >> 9);
        }
    }
}

/* The upper half of a circle on the horizon, two pixels wide. */
void Painter::ring(const Ring& r, const Ink& c, int y, int x1, int x2)
{
    const float dy = (float)(kHorizon - y);
    if (dy < 0 || dy > r.r + 1) return;
    uint16_t* const o = px_ - (x1 & ~(kCell - 1));
    const float out = r.r + 0.5f, in = std::max(r.r - 2.5f, 0.0f);
    const int far = (int)std::sqrt(std::max(out * out - dy * dy, 0.0f)) + 1, near = in > dy ? (int)std::sqrt(in * in - dy * dy) : 0;
    for (int d = near; d <= far; ++d) {
        const float w = 1.5f - std::fabs(std::sqrt((float)(d * d) + dy * dy) - (r.r - 1));
        if (w <= 0) continue;
        const int a = (int)(std::min(w, 1.0f) * (float)r.opa + 4) >> 3, l = W / 2 - d, g = W / 2 + d;
        if (l >= x1 && l <= x2) o[l] = mix(o[l], c.spread, a);
        if (d && g >= x1 && g <= x2) o[g] = mix(o[g], c.spread, a);
    }
}

const uint16_t* Painter::row(int y, int x1, int x2)
{
    sky(y, x1, x2);
    dots(now_.rain, kRain, b_, y, x1, x2);
    dots(now_.speck, kSpecks, white_, y, x1, x2);
    for (int i = 0; i < 4; ++i) {
        if (y >= curveTop_[i] && y <= curveEnd_[i]) curve(now_.curve[i], i ? b_ : a_, y, x1, x2);
    }
    for (const Ring& r : now_.ring) {
        if (r.opa) ring(r, a_, y, x1, x2);
    }
    dots(now_.star, kStars, b_, y, x1, x2);
    dots(now_.grain, kGrains, a_, y, x1, x2);
    return px_ + (x1 & (kCell - 1));
}

} // namespace drift
