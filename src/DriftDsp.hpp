// SPDX-License-Identifier: GPL-3.0-or-later
//
// The building blocks Drift's sound is made of. Plain C++, no platform: they
// run on the board's render thread and in the host tests alike. Nothing here
// allocates after init(), takes a lock or calls the OS. The filters, the
// delay and the reverb are the FX Pad's (crosspad-fxpad FxDsp.hpp /
// FxEngine.cpp), measured there on the board.
#pragma once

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

inline float midiHz(float m) { return 440.0f * std::exp2((m - 69.0f) / 12.0f); }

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
    float a1 = 0.0f, a2 = 0.0f, a3 = 0.0f, k = 2.0f;
    void set(float hz, float res, float rate)
    {
        const float g = std::tan(kPi * clampf(hz, 10.0f, rate * 0.45f) / rate);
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
    float read(float d) const
    {
        d = clampf(d, 1.0f, (float)(len_ - 2));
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

/// A ring of floats exactly as long as it needs (no power-of-two waste: it
/// lives in internal RAM, allocFast()).
struct Ring {
    float* b = nullptr;
    uint32_t len = 0, pos = 0;
    Ring() = default;
    Ring(const Ring&) = delete;
    Ring& operator=(const Ring&) = delete;
    ~Ring() { if (b) freeFast(b); }
    bool init(uint32_t minLen)
    {
        len = minLen + 1;
        b = allocFast(len);
        if (!b) return false;
        std::memset(b, 0, len * sizeof(float));
        return true;
    }
    float tap(uint32_t d) const
    {
        const uint32_t i = pos >= d ? pos - d : pos + len - d;
        return b[i];
    }
    void write(float v)
    {
        b[pos] = v;
        if (++pos == len) pos = 0;
    }
};

/// Four allpasses diffusing the input, then a four-line Householder feedback
/// network with damping in every line, run at half the sample rate (the
/// input averaged over each pair of frames, the output interpolated back).
/// Line lengths here are the FX Pad's times two: a wider, slower room for
/// tails of ten seconds and more.
class Reverb {
public:
    bool init(float rate)
    {
        rate_ = rate * 0.5f;
        const float s = rate_ / 22050.0f;
        static const uint32_t kAp[4] = {142, 107, 379, 277};
        static const uint32_t kLine[4] = {1427, 1601, 1867, 2053};
        for (int i = 0; i < 4; ++i) {
            apLen_[i] = (uint32_t)(kAp[i] * s);
            len_[i] = (uint32_t)(kLine[i] * s);
            if (!ap_[i].init(apLen_[i]) || !line_[i].init(len_[i])) return false;
        }
        return true;
    }
    /// Decay time; <= 0 = forever (FREEZE).
    void setDecay(float rt60)
    {
        for (int i = 0; i < 4; ++i) {
            g_[i] = rt60 <= 0.0f ? 1.0f : std::pow(10.0f, -3.0f * (float)len_[i] / (rt60 * rate_));
        }
    }
    void setDamp(float hz) { for (auto& l : lp_) l.setHz(hz, rate_); }
    void tick(float in, float& l, float& r)
    {
        if (!odd_) {
            odd_ = true;
            acc_ = in;
            l = 0.5f * (pl_ + cl_);
            r = 0.5f * (pr_ + cr_);
            return;
        }
        odd_ = false;
        pl_ = cl_;
        pr_ = cr_;
        tank(0.5f * (acc_ + in), cl_, cr_);
        l = pl_;
        r = pr_;
    }

private:
    void tank(float x, float& l, float& r)
    {
        for (int i = 0; i < 4; ++i) {
            const float z = ap_[i].tap(apLen_[i]);
            const float y = z - 0.65f * x;
            ap_[i].write(x + 0.65f * y);
            x = y;
        }
        float y[4];
        for (int i = 0; i < 4; ++i) y[i] = lp_[i].lp(line_[i].tap(len_[i])) * g_[i];
        const float h = 0.5f * (y[0] + y[1] + y[2] + y[3]);
        for (int i = 0; i < 4; ++i) line_[i].write(y[i] - h + x + 1e-20f);
        l = 0.7f * (y[0] - y[2]) + 0.3f * y[1];
        r = 0.7f * (y[1] - y[3]) + 0.3f * y[2];
    }

    Ring ap_[4], line_[4];
    OnePole lp_[4];
    uint32_t apLen_[4] = {}, len_[4] = {};
    float g_[4] = {};
    float rate_ = 22050.0f;
    bool odd_ = false;
    float acc_ = 0.0f, pl_ = 0.0f, pr_ = 0.0f, cl_ = 0.0f, cr_ = 0.0f;
};

} // namespace drift
