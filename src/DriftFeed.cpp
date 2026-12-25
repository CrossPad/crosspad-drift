// SPDX-License-Identifier: GPL-3.0-or-later
//
// See DriftFeed.hpp. A message is its kind ('S' or 'F'), the version, then
// the fields byte by byte (little-endian).
#include "DriftFeed.hpp"

#include <cmath>
#include <cstring>

namespace drift {

namespace {

constexpr uint8_t kVersion = 1;

struct Writer {
    uint8_t* p;
    void u8(uint32_t v) { *p++ = (uint8_t)v; }
    void u16(uint32_t v) { u8(v); u8(v >> 8); }
    void u32(uint32_t v) { u16(v); u16(v >> 16); }
    void text(const char* s, size_t max)
    {
        size_t n = 0;
        while (n < max && s[n]) ++n;
        u8((uint32_t)n);
        std::memcpy(p, s, n);
        p += n;
    }
};

struct Reader {
    const uint8_t* p;
    const uint8_t* end;
    bool ok = true;
    uint32_t u8()
    {
        if (p >= end) { ok = false; return 0; }
        return *p++;
    }
    uint32_t u16() { const uint32_t a = u8(); return a | (u8() << 8); }
    uint32_t u32() { const uint32_t a = u16(); return a | (u16() << 16); }
    uint32_t in(uint32_t v, uint32_t lo, uint32_t hi)
    {
        if (v < lo || v > hi) { ok = false; return lo; }
        return v;
    }
    void text(char* s, uint32_t max)
    {
        const uint32_t n = in(u8(), 0, max);
        for (uint32_t i = 0; i < n; ++i) {
            const uint32_t c = u8();
            if (c < 32) ok = false;
            s[i] = (char)c;
        }
        s[n] = '\0';
    }
};

} // namespace

size_t encodeState(const ScreenState& s, uint8_t* out)
{
    Writer w{out};
    w.u8('S');
    w.u8(kVersion);
    w.u16(s.flags);
    w.u8(s.scene);
    w.u8(s.mood);
    w.u8(s.root);
    w.u8(s.stack);
    w.u8(s.drift);
    w.u8(s.bright);
    w.u8(s.space);
    w.u8(s.volume);
    w.u16(s.on);
    for (uint8_t v : s.level) w.u8(v);
    w.u8(s.sleep);
    w.u32(s.rain);
    w.u8(s.flashes);
    w.text(s.flash, sizeof s.flash - 1);
    w.text(s.sub, sizeof s.sub - 1);
    w.u8(s.flashAge);
    w.u32(s.sleepLeft);
    w.u32(s.evolveLeft);
    w.u32(s.recMs);
    w.u32(s.recCutMs);
    return (size_t)(w.p - out);
}

bool decodeState(const uint8_t* data, size_t len, ScreenState& out)
{
    if (len < 2 || len > kStateBytes || data[0] != 'S' || data[1] != kVersion) return false;
    Reader r{data + 2, data + len};
    ScreenState s;
    s.flags = (uint16_t)r.in(r.u16(), 0, ScreenState::kFlags);
    s.scene = (uint8_t)r.in(r.u8(), 0, kScenes - 1);
    s.mood = (uint8_t)r.in(r.u8(), 0, kMoods - 1);
    s.root = (uint8_t)r.in(r.u8(), 0, 6);
    s.stack = (uint8_t)r.in(r.u8(), 0, 1);
    s.drift = (uint8_t)r.in(r.u8(), 1, 8);
    s.bright = (uint8_t)r.in(r.u8(), 0, 100);
    s.space = (uint8_t)r.in(r.u8(), 0, 100);
    s.volume = (uint8_t)r.in(r.u8(), 0, 100);
    s.on = (uint16_t)r.u16();
    for (uint8_t& v : s.level) v = (uint8_t)r.in(r.u8(), 0, 100);
    s.sleep = (uint8_t)r.u8();
    if (s.sleep != 0 && s.sleep != 15 && s.sleep != 30 && s.sleep != 60) r.ok = false;
    s.rain = r.u32();
    s.flashes = (uint8_t)r.u8();
    r.text(s.flash, sizeof s.flash - 1);
    r.text(s.sub, sizeof s.sub - 1);
    s.flashAge = (uint8_t)r.u8();
    s.sleepLeft = r.in(r.u32(), 0, 60u * 60u * 1000u);
    s.evolveLeft = r.in(r.u32(), 0, 60u * 60u * 1000u);
    s.recMs = r.in(r.u32(), 0, 0x7FFFFFFF);
    s.recCutMs = r.in(r.u32(), 0, 0x7FFFFFFF);
    if (!r.ok || r.p != r.end) return false;
    out = s;
    return true;
}

size_t encodeFrame(const ScreenFrame& f, uint8_t* out)
{
    Writer w{out};
    w.u8('F');
    w.u8(kVersion);
    w.u8((f.freeze ? 1 : 0) | (f.odd ? 2 : 0) | (f.status ? 4 : 0));
    uint32_t bits;
    std::memcpy(&bits, &f.vt, sizeof bits);
    w.u32(bits);
    w.u8(f.ms);
    w.u8(f.level);
    w.u8(f.kick);
    w.u32(f.rng);
    for (uint8_t v : f.vis) w.u8(v);
    const int n = f.n < ScreenFrame::kSparks ? f.n : ScreenFrame::kSparks;
    w.u8(n);
    for (int i = 0; i < n; ++i) {
        w.u8(f.spark[i].type);
        w.u16(f.spark[i].x);
        w.u8(f.spark[i].y);
    }
    return (size_t)(w.p - out);
}

bool decodeFrame(const uint8_t* data, size_t len, ScreenFrame& out)
{
    if (len < 2 || len > kFrameBytes || data[0] != 'F' || data[1] != kVersion) return false;
    Reader r{data + 2, data + len};
    ScreenFrame f;
    const uint32_t flags = r.in(r.u8(), 0, 7);
    f.freeze = flags & 1;
    f.odd = (flags & 2) != 0;
    f.status = (flags & 4) != 0;
    const uint32_t bits = r.u32();
    std::memcpy(&f.vt, &bits, sizeof bits);
    if (!std::isfinite(f.vt) || f.vt < 0.0f || f.vt > 1e7f) r.ok = false;   // months of playing
    f.ms = (uint8_t)r.in(r.u8(), 0, 200);
    f.level = (uint8_t)r.u8();
    f.kick = (uint8_t)r.u8();
    f.rng = r.u32();
    if (!f.rng) r.ok = false;   // the dice would stick at nought
    for (uint8_t& v : f.vis) v = (uint8_t)r.u8();
    f.n = (uint8_t)r.in(r.u8(), 0, ScreenFrame::kSparks);
    for (int i = 0; i < f.n && r.ok; ++i) {
        f.spark[i].type = (uint8_t)r.in(r.u8(), ScreenFrame::Star, ScreenFrame::Grain);
        f.spark[i].x = (uint16_t)r.in(r.u16(), 0, 319);
        f.spark[i].y = (uint8_t)r.in(r.u8(), 0, 239);
    }
    if (!r.ok || r.p != r.end) return false;
    out = f;
    return true;
}

} // namespace drift
