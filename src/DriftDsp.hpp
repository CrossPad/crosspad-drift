// SPDX-License-Identifier: GPL-3.0-or-later
//
// The building blocks Drift's sound is made of. Plain C++, no platform: they
// run on the board's render thread and in the host tests alike. Nothing here
// allocates after init(), takes a lock or calls the OS. The filters, the
// delay and the reverb are the FX Pad's (crosspad-fxpad FxDsp.hpp /
// FxEngine.cpp), measured there on the board.
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <memory>
#include <new>

#if defined(ESP_PLATFORM)
#include "esp_heap_caps.h"
#endif

namespace drift {

constexpr float kPi = 3.14159265358979f;

inline float clampf(float v, float lo, float hi) { return v < lo ? lo : (v > hi ? hi : v); }

/// sin(2 pi p) for p in [0, 1), within 0.1 %.
inline float sin2pi(float p)
{
    const float x = 2.0f * p - 1.0f;
    float y = 4.0f * x * (1.0f - std::fabs(x));
    y = 0.225f * (y * std::fabs(y) - y) + y;
    return -y;
}

/// The fractional part, for phases that may run past 1 or below 0. A cast,
/// not std::floor: that is a libm call on the board, and this runs a few
/// times a sample.
inline float wrap1(float p)
{
    const float f = p - (float)(int)p;
    return f < 0.0f ? f + 1.0f : f;
}

/// A soft clip that never goes past +-1: unity slope at 0, flat at +-1.5.
/// A cubic, no division -- it runs twice a sample.
inline float softClip(float x)
{
    x = clampf(x, -1.5f, 1.5f);
    return x - (4.0f / 27.0f) * x * x * x;
}

/// Floats in the fastest RAM there is: internal RAM on the board (a delay
/// line read every sample from PSRAM misses the cache at every tap), the
/// heap elsewhere. Null when there is none.
inline float* allocFast(uint32_t n)
{
#if defined(ESP_PLATFORM)
    if (void* p = heap_caps_malloc(n * sizeof(float), MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT)) return (float*)p;
    return (float*)heap_caps_malloc(n * sizeof(float), MALLOC_CAP_8BIT);
#else
    return new (std::nothrow) float[n];
#endif
}
/// Floats that may as well be in PSRAM; freeFast() frees them.
inline float* allocSlow(uint32_t n)
{
#if defined(ESP_PLATFORM)
    return (float*)heap_caps_malloc_prefer(n * sizeof(float), 2, MALLOC_CAP_SPIRAM, MALLOC_CAP_8BIT);
#else
    return new (std::nothrow) float[n];
#endif
}
inline void freeFast(float* p)
{
#if defined(ESP_PLATFORM)
    heap_caps_free(p);
#else
    delete[] p;
#endif
}

/// PolyBLEP: the step a naive sawtooth makes, smoothed over a sample each
/// side -- alias low enough for pads under a low pass.
inline float polyBlep(float t, float dt)
{
    if (t < dt) { t /= dt; return t + t - t * t - 1.0f; }
    if (t > 1.0f - dt) { t = (t - 1.0f) / dt; return t * t + t + t + 1.0f; }
    return 0.0f;
}
inline float saw(float p, float dt) { return 2.0f * p - 1.0f - polyBlep(p, dt); }
/// The same with 1 / dt at hand: a division is a library call on the board.
inline float saw(float p, float dt, float perDt)
{
    float y = 2.0f * p - 1.0f;
    if (p < dt) { const float t = p * perDt; y -= t + t - t * t - 1.0f; }
    else if (p > 1.0f - dt) { const float t = (p - 1.0f) * perDt; y -= t * t + t + t + 1.0f; }
    return y;
}

inline float midiHz(float m) { return 440.0f * std::exp2((m - 69.0f) / 12.0f); }

/// midiHz() for what glides and is asked for in every block: within 0.01 cent.
inline float midiHzFast(float m)
{
    const float x = (m - 69.0f) * (1.0f / 12.0f) + 32.0f;       // above 0 for any note
    const int n = (int)x;
    const float f = (x - (float)n - 0.5f) * 0.69314718f;        // e^f, f within +-0.35
    const float e = 1.0f + f * (1.0f + f * (0.5f + f * (0.16666667f + f * (0.041666667f + f * (0.0083333333f + f * 0.0013888889f)))));
    const uint32_t bits = (uint32_t)(n - 32 + 127) << 23;
    float two;
    std::memcpy(&two, &bits, sizeof two);
    return 440.0f * 1.41421356f * two * e;
}

/// xorshift32: noise and dice, per engine (never shared across threads).
struct Rng {
    uint32_t s = 0x9E3779B9u;
    uint32_t next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return s; }
    float unit() { return (float)(next() >> 8) * (1.0f / 16777216.0f); }        // 0..1
    float bi() { return unit() * 2.0f - 1.0f; }                                  // -1..1
};

/// A one-pole low pass.
struct OnePole {
    float z = 0.0f;
    float a = 1.0f;
    void setHz(float hz, float rate) { a = 1.0f - std::exp(-2.0f * kPi * hz / rate); }
    float lp(float x) { z += a * (x - z); return z; }
};

/// Andrew Simper's trapezoidal state-variable filter.
struct Svf {
    float ic1 = 0.0f, ic2 = 0.0f;
    float a1 = 0.0f, a2 = 0.0f, a3 = 0.0f, k = 2.0f, g = 0.0f;
    void set(float hz, float res, float rate)
    {
        g = std::tan(kPi * clampf(hz, 10.0f, rate * 0.45f) / rate);
        shape(res);
    }
    /// A new resonance where it is tuned.
    void shape(float res)
    {
        k = 2.0f - 2.0f * clampf(res, 0.0f, 0.98f);
        a1 = 1.0f / (1.0f + g * (g + k));
        a2 = g * a1;
        a3 = g * a2;
    }
    float low(float v0)
    {
        const float v3 = v0 - ic2;
        const float v1 = a1 * ic1 + a2 * v3;
        const float v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = 2.0f * v1 - ic1;
        ic2 = 2.0f * v2 - ic2;
        return v2;
    }
    float band(float v0)
    {
        const float v3 = v0 - ic2;
        const float v1 = a1 * ic1 + a2 * v3;
        const float v2 = ic2 + a2 * ic1 + a3 * v3;
        ic1 = 2.0f * v1 - ic1;
        ic2 = 2.0f * v2 - ic2;
        return v1;
    }
    void reset() { ic1 = ic2 = 0.0f; }
};

/// A mono ring of floats with a fractional read.
class Delay {
public:
    bool init(uint32_t len)
    {
        len_ = len;
        buf_.reset(new (std::nothrow) float[len]);
        if (!buf_) return false;
        std::memset(buf_.get(), 0, len * sizeof(float));
        pos_ = 0;
        return true;
    }
    uint32_t length() const { return len_; }
    void write(float v)
    {
        buf_[pos_] = v;
        if (++pos_ == len_) pos_ = 0;
    }
    /// @p d samples back from the last write, 1 .. length-2, fractional.
    float read(float d) const { return at(clampf(d, 1.0f, (float)(len_ - 2))); }
    /// The same for a @p d known to be in there.
    float at(float d) const
    {
        const uint32_t di = (uint32_t)d;
        const float f = d - (float)di;
        uint32_t i0 = pos_ + len_ - di;
        if (i0 >= len_) i0 -= len_;
        const uint32_t i1 = i0 == 0 ? len_ - 1 : i0 - 1;
        return buf_[i0] + f * (buf_[i1] - buf_[i0]);
    }

private:
    std::unique_ptr<float[]> buf_;
    uint32_t len_ = 0, pos_ = 0;
};

/// A ring of floats exactly as long as its delay, read and written a run at a
/// time: what goes in comes out @p len samples later. A run is never longer
/// than the delay.
struct Ring {
    float* b = nullptr;
    uint32_t len = 0, pos = 0;
    Ring() = default;
    Ring(const Ring&) = delete;
    Ring& operator=(const Ring&) = delete;
    ~Ring() { if (b) freeFast(b); }
    bool init(uint32_t n, bool fast)
    {
        len = n;
        b = fast ? allocFast(len) : allocSlow(len);
        if (!b) return false;
        std::memset(b, 0, len * sizeof(float));
        return true;
    }
    void read(float* to, uint32_t n) const
    {
        const uint32_t a = std::min(n, len - pos);
        std::memcpy(to, b + pos, a * sizeof(float));
        std::memcpy(to + a, b, (n - a) * sizeof(float));
    }
    void write(const float* from, uint32_t n)
    {
        const uint32_t a = std::min(n, len - pos);
        std::memcpy(b + pos, from, a * sizeof(float));
        std::memcpy(b, from + a, (n - a) * sizeof(float));
        pos += n;
        if (pos >= len) pos -= len;
    }
};

/// Four allpasses diffusing the input, then a four-line Householder feedback
/// network with damping in every line, run at half the sample rate (the
/// input averaged over each pair of frames, the output interpolated back).
/// Line lengths here are the FX Pad's times two: a wider, slower room for
/// tails of ten seconds and more. In runs of up to 32, a stage after the
/// other: every delay in it is longer than that, and the long lines (28 kB)
/// can so be in PSRAM -- a run is two or three cache lines of each.
class Reverb {
public:
    static constexpr uint32_t kMost = 64;      // frames a call
    bool init(float rate)
    {
        rate_ = rate * 0.5f;
        const float s = rate_ / 22050.0f;
        static const uint32_t kAp[4] = {142, 107, 379, 277};
        static const uint32_t kLine[4] = {1427, 1601, 1867, 2053};
        for (int i = 0; i < 4; ++i) {
            if (!ap_[i].init((uint32_t)(kAp[i] * s), true) || !line_[i].init((uint32_t)(kLine[i] * s), false)) return false;
        }
        return true;
    }
    /// Decay time; <= 0 = forever (FREEZE).
    void setDecay(float rt60)
    {
        for (int i = 0; i < 4; ++i) {
            g_[i] = rt60 <= 0.0f ? 1.0f : std::pow(10.0f, -3.0f * (float)line_[i].len / (rt60 * rate_));
        }
    }
    void setDamp(float hz) { for (auto& l : lp_) l.setHz(hz, rate_); }
    /// @p n frames, at most kMost.
    void process(const float* in, float* l, float* r, uint32_t n)
    {
        constexpr uint32_t kRun = kMost / 2 + 1;
        float x[kRun], a[kRun], b[kRun];
        uint32_t h = 0;
        float acc = acc_;
        bool odd = odd_;
        for (uint32_t i = 0; i < n; ++i, odd = !odd) {
            if (odd) x[h++] = 0.5f * (acc + in[i]);
            else acc = in[i];
        }
        acc_ = acc;
        if (h) tank(x, a, b, h);
        odd = odd_;
        float pl = pl_, pr = pr_, cl = cl_, cr = cr_;
        for (uint32_t i = 0, k = 0; i < n; ++i, odd = !odd) {
            if (!odd) {
                l[i] = 0.5f * (pl + cl);
                r[i] = 0.5f * (pr + cr);
                continue;
            }
            l[i] = pl = cl;
            r[i] = pr = cr;
            cl = a[k];
            cr = b[k++];
        }
        pl_ = pl, pr_ = pr, cl_ = cl, cr_ = cr;
        odd_ = odd;
    }

private:
    void tank(float* x, float* l, float* r, uint32_t n)
    {
        constexpr uint32_t kRun = kMost / 2 + 1;
        float y[4][kRun];
        float* z = y[0];
        for (auto& ap : ap_) {
            ap.read(z, n);
            for (uint32_t i = 0; i < n; ++i) {
                const float v = z[i] - 0.65f * x[i];
                z[i] = x[i] + 0.65f * v;
                x[i] = v;
            }
            ap.write(z, n);
        }
        for (int k = 0; k < 4; ++k) {
            float* o = y[k];
            line_[k].read(o, n);
            const float a = lp_[k].a, g = g_[k];
            float s = lp_[k].z;
            for (uint32_t i = 0; i < n; ++i) {
                s += a * (o[i] - s);
                o[i] = s * g;
            }
            lp_[k].z = s;
        }
        for (uint32_t i = 0; i < n; ++i) {
            const float a = y[0][i], b = y[1][i], c = y[2][i], d = y[3][i];
            const float h = x[i] + 1e-20f - 0.5f * (a + b + c + d);
            l[i] = 0.7f * (a - c) + 0.3f * b;
            r[i] = 0.7f * (b - d) + 0.3f * c;
            y[0][i] = a + h;
            y[1][i] = b + h;
            y[2][i] = c + h;
            y[3][i] = d + h;
        }
        for (int k = 0; k < 4; ++k) line_[k].write(y[k], n);
    }

    Ring ap_[4], line_[4];
    OnePole lp_[4];
    float g_[4] = {};
    float rate_ = 22050.0f;
    bool odd_ = false;
    float acc_ = 0.0f, pl_ = 0.0f, pr_ = 0.0f, cl_ = 0.0f, cr_ = 0.0f;
};

} // namespace drift
