// SPDX-License-Identifier: GPL-3.0-or-later
#include "DriftEngine.hpp"

#include "DriftDsp.hpp"

#include <algorithm>
#include <cstring>

namespace drift {

namespace {

constexpr int kMelVoices = 10;
constexpr int kHitVoices = 14;
constexpr int kGrains = 10;
constexpr float kFadeInSec = 3.0f;
constexpr float kFadeOutSec = 4.5f;
constexpr float kSeedSec = 3.0f;
constexpr float kDelaySec = 2.5f;
constexpr float kSilent = 3e-4f;      // a decaying voice below this is done
constexpr uint32_t kChunk = 256;      // the scratch buffers' length; longer blocks go in pieces

/// exp(-1 / (tau * rate)): the per-sample multiplier of an exponential decay.
inline float decayMul(float tauSec, float rate) { return std::exp(-1.0f / (tauSec * rate)); }

/// One voice of the chord: where it is in pitch (MIDI, gliding in a straight
/// line of pitch), and the state each drone keeps for it.
struct ChordVoice {
    float midi = 60.0f, target = 60.0f;
    float inc = 0.0f;               // per-sample phase increment at midi
    float wph[2] = {};              // warm: two saws
    float sph[2] = {};              // strings: two saws
    float gl = 0.7f, gr = 0.7f;     // pan
    Svf res[2];                     // noise: resonators on the note and its octave
    float resGain[2] = {};
};

struct Mel {
    bool on = false;
    uint8_t layer = 0;
    float ph = 0.0f, mph = 0.0f, inc = 0.0f;
    float amp = 0.0f, ampMul = 1.0f;
    float idx = 0.0f, idxMul = 1.0f;            // FM index (bells, rhodes)
    float part = 0.0f, partMul = 1.0f;          // a decaying partial (rhodes tine, kalimba)
    float att = 0.0f, attInc = 1.0f;
    float lpz = 0.0f, lpa = 0.0f, lpaMul = 1.0f, lpaMin = 0.0f;   // pluck
    float gl = 0.5f, gr = 0.5f;
};

struct Hit {
    enum Kind : uint8_t { Kick, Heart, Shaker, Click, Drop };
    bool on = false;
    uint8_t kind = Kick;
    uint8_t layer = 0;
    float ph = 0.0f, inc = 0.0f, incEnd = 0.0f, incMul = 1.0f;
    float amp = 0.0f, ampMul = 1.0f;
    float att = 1.0f, attInc = 1.0f;
    float gl = 0.5f, gr = 0.5f;
    OnePole hp;
    Svf bp;
};

struct Grain {
    bool on = false;
    float pos = 0.0f, rate = 1.0f;
    uint32_t len = 1, t = 0;
    float gl = 0.5f, gr = 0.5f;
};

inline void panGains(float pan, float& l, float& r)
{
    pan = clampf(pan, 0.0f, 1.0f);
    l = std::sqrt(1.0f - pan);
    r = std::sqrt(pan);
}

} // namespace

/// Everything the render thread owns. Built once in onPrepare(), never
/// touched by another thread.
class Voices {
public:
    explicit Voices(DriftEngine& e) : e_(e) {}

    bool init(uint32_t rate)
    {
        rate_ = (float)rate;
        for (auto* b : {&dL_, &dR_, &mL_, &mR_, &rv_, &tL_, &tR_, &hL_, &hR_, &hV_}) {
            b->reset(new (std::nothrow) float[kChunk]);
            if (!*b) return false;
        }
        const uint32_t seedLen = (uint32_t)(kSeedSec * rate_);
        seed_.reset(new (std::nothrow) float[seedLen]);
        take_.reset(new (std::nothrow) float[seedLen]);
        if (!seed_ || !take_) return false;
        seedLen_ = seedLen;
        makeBuiltinSeed();
        seedGain_ = 1.0f;
        e_.seedFromMic_.store(false, std::memory_order_relaxed);
        if (!rev_.init(rate_) || !dly_[0].init((uint32_t)(kDelaySec * rate_)) ||
            !dly_[1].init((uint32_t)(kDelaySec * rate_))) {
            return false;
        }
        static const float kPan[kChordVoices] = {0.5f, 0.2f, 0.8f, 0.35f, 0.65f};
        static const float kStart[kChordVoices] = {50, 55, 60, 64, 67};
        for (int v = 0; v < kChordVoices; ++v) {
            panGains(kPan[v], cv_[v].gl, cv_[v].gr);
            cv_[v].midi = cv_[v].target = kStart[v];
        }
        dlyFb_[0].setHz(3500.0f, rate_);
        dlyFb_[1].setHz(3500.0f, rate_);
        vinylHiss_.setHz(3000.0f, rate_);
        vinylCrackle_.setHz(900.0f, rate_);
        for (int c = 0; c < 2; ++c) {
            rainLo_[c].setHz(800.0f, rate_);
            rainHi_[c].setHz(5000.0f, rate_);
        }
        rng_.s ^= (uint32_t)(uintptr_t)this;
        return true;
    }

    void process(const float* in, float* out, uint32_t n);

private:
    void makeBuiltinSeed();
    void harmony();
    void voiceChord(bool snap);
    void nextChord();
    int rootDegree() const { return kChordRoot[rootIdx_]; }
    void step();
    void spawnMel(uint8_t layer, uint8_t midi, float vel);
    void spawnHit(Hit::Kind kind, uint8_t layer, float vel);
    void spawnGrain();
    void renderChord(uint32_t n, float blockSec);
    void renderMel(uint32_t n);
    void renderHits(uint32_t n);
    void renderTextures(uint32_t n);
    void renderGrains(float gain, uint32_t n);
    bool active(int layer) const { return gain_[layer] > 0.001f; }

    DriftEngine& e_;
    float rate_ = 44100.0f;
    Rng rng_;

    std::unique_ptr<float[]> dL_, dR_, mL_, mR_, rv_;

    float gain_[kLayers] = {};

    uint32_t harmonyGen_ = 0;
    int mood_ = 3;
    int walk_ = 7;

    // The chord.
    ChordVoice cv_[kChordVoices];
    int rootIdx_ = 0, stack_ = 0;
    float glideTau_ = 0.0f;         // the voices' glide time constant, s; 0 = jump
    double morphAcc_ = 0.0;
    float subMidi_ = 36.0f, subTarget_ = 36.0f, subPh_ = 0.0f;
    float warmLfo_ = 0.0f, vib_[2] = {}, noiseLfo_ = 0.0f, noiseK_ = -1.0f;
    OnePole warmLp_[2][2], strLp_[2][2];
    std::unique_ptr<float[]> tL_, tR_, hL_, hR_, hV_;
    float upL_ = 0.0f, upR_ = 0.0f, upV_ = 0.0f;
    bool voiced_ = false;

    float volume_ = 0.75f;
    uint32_t quietBlocks_ = 0;

    double stepAcc_ = 0.0;
    uint32_t stepCount_ = 0;

    Mel mel_[kMelVoices];
    Hit hit_[kHitVoices];
    Grain grain_[kGrains];

    // Textures.
    OnePole vinylHiss_, vinylCrackle_;
    float crackleL_ = 0.5f, crackleR_ = 0.5f;
    OnePole rainLo_[2], rainHi_[2];
    OnePole seaLp_[2][2];
    float seaPh_ = 0.0f;

    // The Seed's grains. seed_ is what they read: the built-in seed until a
    // mic take is planted. MIC SEED listens into take_ and the two swap only
    // when the take is loud enough, so a refused take leaves seed_ as it was.
    std::unique_ptr<float[]> seed_, take_;
    uint32_t seedLen_ = 0;
    float seedGain_ = 1.0f;
    uint32_t capture_ = 0;           // frames left to listen
    float capturePeak_ = 0.0f;

    // Space.
    Delay dly_[2];
    OnePole dlyFb_[2];
    float dlyTime_ = 0.0f;
    Reverb rev_;
    Svf tone_[2];
    float bright_ = -1.0f, space_ = -1.0f, revIn_ = 0.0f;
    float revWet_ = 0.0f, revDry_ = 1.0f;
    bool revFrozen_ = false;

    // Master.
    uint32_t masterGen_ = 0;
    float master_ = 0.0f, masterStep_ = 0.0f, masterTarget_ = 0.0f;
    uint32_t masterLeft_ = 0;
};

void Voices::makeBuiltinSeed()
{
    /* A breath of a chord: four soft partials swelling against each other,
     * and a little air -- for grains before anything was recorded. */
    float peak = 0.0f;
    OnePole air;
    air.setHz(2000.0f, rate_);
    /* Phases, not sin(2 pi f t): t up to 3 s makes libm's argument
     * reduction crawl -- seconds on the board's FPU for 132k samples. */
    static const float kHz[5] = {220.0f, 330.5f, 440.8f, 586.0f, 0.7f};
    static const float kAmp[4] = {0.30f, 0.20f, 0.15f, 0.10f};
    float ph[5] = {};
    for (uint32_t i = 0; i < seedLen_; ++i) {
        float s = 0.0f;
        for (int k = 0; k < 4; ++k) s += kAmp[k] * sin2pi(ph[k]);
        s *= 0.55f + 0.45f * sin2pi(ph[4]);
        for (int k = 0; k < 5; ++k) {
            ph[k] += kHz[k] / rate_;
            if (ph[k] >= 1.0f) ph[k] -= 1.0f;
        }
        s += 0.12f * air.lp(rng_.bi());
        seed_[i] = s;
        peak = std::max(peak, std::fabs(s));
    }
    const float g = peak > 0.0f ? 0.8f / peak : 1.0f;
    for (uint32_t i = 0; i < seedLen_; ++i) seed_[i] *= g;
}

void Voices::harmony()
{
    mood_ = std::min(kMoods - 1, std::max(0, e_.mood_.load(std::memory_order_relaxed)));
    const float glide = (float)e_.glideMs_.load(std::memory_order_relaxed) / 1000.0f;
    glideTau_ = glide * 0.3f;
    voiceChord(!voiced_ || glide <= 0.0f);
    voiced_ = true;
}

/* The chord's tones in the voices' range, and each voice to the nearest one
 * no other voice took -- preferring a pitch class not already sounding, so a
 * five-note chord keeps its five notes. */
void Voices::voiceChord(bool snap)
{
    constexpr int kLo = 48, kHi = 77;
    int cand[40];
    int nc = 0;
    for (int oct = -1; oct <= 3 && nc < 40; ++oct) {
        for (int k = 0; k < kChordVoices && nc < 40; ++k) {
            const int m = degreeNote(mood_, rootDegree() + kStack[stack_][k], oct);
            if (m < kLo || m > kHi) continue;
            bool dup = false;
            for (int j = 0; j < nc; ++j) dup |= cand[j] == m;
            if (!dup) cand[nc++] = m;
        }
    }
    int order[kChordVoices];
    for (int v = 0; v < kChordVoices; ++v) order[v] = v;
    std::sort(order, order + kChordVoices, [this](int a, int b) { return cv_[a].target < cv_[b].target; });
    bool used[40] = {};
    uint32_t pcs = 0;
    for (int oi = 0; oi < kChordVoices; ++oi) {
        ChordVoice& v = cv_[order[oi]];
        int best = -1;
        float bestCost = 1e9f;
        for (int j = 0; j < nc; ++j) {
            if (used[j]) continue;
            const float cost = std::fabs((float)cand[j] - v.target) + ((pcs >> (cand[j] % 12)) & 1 ? 4.0f : 0.0f);
            if (cost < bestCost) {
                bestCost = cost;
                best = j;
            }
        }
        if (best < 0) continue;
        used[best] = true;
        pcs |= 1u << (cand[best] % 12);
        v.target = (float)cand[best];
        if (snap) v.midi = v.target;
    }
    subTarget_ = (float)degreeNote(mood_, rootDegree(), -1);
    if (subTarget_ > 47.0f) subTarget_ -= 12.0f;
    if (snap) subMidi_ = subTarget_;
    e_.chordRoot_.store(rootDegree(), std::memory_order_relaxed);
    e_.chordStack_.store(stack_, std::memory_order_relaxed);
}

void Voices::nextChord()
{
    int idx = rootIdx_;
    while (idx == rootIdx_) idx = (int)(rng_.unit() * kChordRoots) % kChordRoots;
    rootIdx_ = idx;
    stack_ = rng_.unit() < 0.35f ? 1 : 0;
    voiceChord(false);
}

void Voices::spawnMel(uint8_t layer, uint8_t midi, float vel)
{
    Mel* v = nullptr;
    for (auto& m : mel_) if (!m.on) { v = &m; break; }
    if (!v) {                                    // the quietest one makes room
        v = &mel_[0];
        for (auto& m : mel_) if (m.amp < v->amp) v = &m;
    }
    Mel& m = *v;
    m = Mel{};
    m.on = true;
    m.layer = layer;
    m.inc = midiHz(midi) / rate_;
    m.amp = vel;
    float pan = 0.5f + 0.35f * rng_.bi();
    panGains(pan, m.gl, m.gr);
    switch (layer) {
    case Bells:
        m.idx = 2.2f / (2.0f * kPi);
        m.idxMul = decayMul(1.0f, rate_);
        m.ampMul = decayMul(3.5f, rate_);
        m.attInc = 1.0f / (0.003f * rate_);
        m.amp *= 0.22f;
        break;
    case Rhodes:
        m.idx = (0.3f + 1.2f * vel) / (2.0f * kPi);
        m.idxMul = decayMul(0.5f, rate_);
        m.part = 0.12f;
        m.partMul = decayMul(0.04f, rate_);
        m.ampMul = decayMul(1.8f, rate_);
        m.attInc = 1.0f / (0.002f * rate_);
        m.amp *= 0.26f;
        break;
    case Pluck:
        m.lpa = clampf(2.0f * kPi * 6.0f * midiHz(midi) / rate_, 0.0f, 0.9f);
        m.lpaMin = clampf(2.0f * kPi * 1.2f * midiHz(midi) / rate_, 0.0f, 0.9f);
        m.lpaMul = decayMul(0.25f, rate_);
        m.ampMul = decayMul(0.8f, rate_);
        m.attInc = 1.0f / (0.001f * rate_);
        m.amp *= 0.22f;
        break;
    default:   // Kalimba
        m.part = 0.35f;
        m.partMul = decayMul(0.1f, rate_);
        m.ampMul = decayMul(1.0f, rate_);
        m.attInc = 1.0f / (0.001f * rate_);
        m.amp *= 0.28f;
        break;
    }
}

void Voices::spawnHit(Hit::Kind kind, uint8_t layer, float vel)
{
    Hit* v = nullptr;
    for (auto& h : hit_) if (!h.on) { v = &h; break; }
    if (!v) {
        v = &hit_[0];
        for (auto& h : hit_) if (h.amp < v->amp) v = &h;
    }
    Hit& h = *v;
    h = Hit{};
    h.on = true;
    h.kind = kind;
    h.layer = layer;
    float pan = 0.5f;
    switch (kind) {
    case Hit::Kick:
        h.inc = 120.0f / rate_;
        h.incEnd = 46.0f / rate_;
        h.incMul = decayMul(0.035f, rate_);
        h.amp = 0.7f * vel;
        h.ampMul = decayMul(0.22f, rate_);
        break;
    case Hit::Heart:
        h.inc = 62.0f / rate_;
        h.incEnd = 44.0f / rate_;
        h.incMul = decayMul(0.05f, rate_);
        h.amp = 0.8f * vel;
        h.ampMul = decayMul(0.14f, rate_);
        break;
    case Hit::Shaker:
        h.hp.setHz(4500.0f, rate_);
        h.amp = 0.22f * vel;
        h.ampMul = decayMul(0.03f, rate_);
        h.att = 0.0f;
        h.attInc = 1.0f / (0.004f * rate_);
        pan = 0.5f + 0.15f * rng_.bi();
        break;
    case Hit::Click:
        h.bp.set(2000.0f + 4000.0f * rng_.unit(), 0.85f, rate_);
        h.amp = 0.5f * vel;
        h.ampMul = decayMul(0.004f, rate_);
        pan = 0.5f + 0.45f * rng_.bi();
        break;
    case Hit::Drop:
        h.inc = (1800.0f + 2700.0f * rng_.unit()) / rate_;
        h.incEnd = h.inc * 0.55f;
        h.incMul = decayMul(0.012f, rate_);
        h.amp = 0.07f * vel;
        h.ampMul = decayMul(0.018f, rate_);
        pan = 0.5f + 0.45f * rng_.bi();
        break;
    }
    panGains(pan, h.gl, h.gr);
}

void Voices::spawnGrain()
{
    Grain* g = nullptr;
    for (auto& x : grain_) if (!x.on) { g = &x; break; }
    if (!g) return;
    const uint8_t midi = degreeNote(mood_, rootDegree() + 2 * (int)(rng_.unit() * 4.0f), 0);
    g->on = true;
    g->rate = std::exp2(((float)midi - 57.0f) / 12.0f) * (rng_.unit() < 0.15f ? -1.0f : 1.0f);
    g->len = (uint32_t)((0.12f + 0.18f * rng_.unit()) * rate_);
    g->t = 0;
    g->pos = rng_.unit() * (float)(seedLen_ - 1);
    panGains(0.5f + 0.4f * rng_.bi(), g->gl, g->gr);
    e_.push(Event::Grain, Seed, midi);
}

void Voices::step()
{
    const int s = (int)(stepCount_ % 16);
    if (active(Kick) && (s == 0 || s == 10)) {
        spawnHit(Hit::Kick, Kick, 0.55f);
        e_.push(Event::Kick, Kick, 36);
    }
    if (active(Shaker) && !(s & 1)) spawnHit(Hit::Shaker, Shaker, (s & 3) ? 0.4f : 1.0f);
    if (active(Clicks) && rng_.unit() < 0.22f) spawnHit(Hit::Click, Clicks, 0.5f + 0.5f * rng_.unit());
    if (active(Heart) && (s == 0 || s == 3) && (stepCount_ % 32) < 16) {
        spawnHit(Hit::Heart, Heart, s ? 0.6f : 1.0f);
        if (!s) e_.push(Event::Heart, Heart, 0);
    }
    for (int l = Bells; l <= Kalimba; ++l) {
        if (!e_.on_[l].load(std::memory_order_relaxed) || rng_.unit() > kMelodyChance[l - Bells]) continue;
        walk_ = std::min(13, std::max(2, walk_ + (int)(rng_.unit() * 5.0f) - 2));
        /* Mostly a tone of the chord playing (an even step from its root),
         * sometimes the scale tone between. */
        int deg = walk_;
        if ((deg & 1) && rng_.unit() < 0.6f) deg += rng_.unit() < 0.5f ? 1 : -1;
        const uint8_t m = degreeNote(mood_, rootDegree() + deg, 1);
        spawnMel((uint8_t)l, m, 0.7f + 0.3f * rng_.unit());   // the layer's level is its fade gain
        e_.push(Event::Note, (uint8_t)l, m);
    }
    ++stepCount_;
}

/* The chord renders at half the sample rate: every layer of it sits under
 * ~3 kHz (warm under 1.2 kHz, strings under 2.8, the resonators on tones up
 * to E6), so the oscillators, filters and resonators run 22 050 times a
 * second and the sum is interpolated back up -- half the cost, which on the
 * board is what kept the render inside its block with the drones on. */
void Voices::renderChord(uint32_t n, float blockSec)
{
    const float gk = glideTau_ > 0.0f ? 1.0f - std::exp(-blockSec / glideTau_) : 1.0f;
    const float rateH = 0.5f * rate_;
    bool moving = false;
    for (auto& v : cv_) {
        moving |= std::fabs(v.target - v.midi) > 1e-3f;
        v.midi += (v.target - v.midi) * gk;
        v.inc = midiHz(v.midi) / rateH;
    }
    subMidi_ += (subTarget_ - subMidi_) * gk;

    bool any = false;
    for (int l = Warm; l <= Sub; ++l) any |= active(l);
    if (!any) return;

    const uint32_t h = (n + 1) / 2;
    float* HL = hL_.get();
    float* HR = hR_.get();
    float* HV = hV_.get();
    float* TL = tL_.get();
    float* TR = tR_.get();
    std::memset(HL, 0, h * sizeof(float));
    std::memset(HR, 0, h * sizeof(float));
    std::memset(HV, 0, h * sizeof(float));

    /* Warm: two detuned saws a voice under a two-pole low pass that breathes
     * -- plain saws: the low pass is far below where they would alias. */
    if (active(Warm)) {
        std::memset(TL, 0, h * sizeof(float));
        std::memset(TR, 0, h * sizeof(float));
        for (auto& v : cv_) {
            const float i0 = v.inc * 1.0035f, i1 = v.inc * 0.9965f;
            float p0 = v.wph[0], p1 = v.wph[1];
            for (uint32_t s = 0; s < h; ++s) {
                p0 += i0; if (p0 >= 1.0f) p0 -= 1.0f;
                p1 += i1; if (p1 >= 1.0f) p1 -= 1.0f;
                const float x = p0 + p1 - 1.0f;
                TL[s] += x * v.gl;
                TR[s] += x * v.gr;
            }
            v.wph[0] = p0;
            v.wph[1] = p1;
        }
        warmLfo_ = wrap1(warmLfo_ + 0.04f * blockSec);
        const float hz = 750.0f + 450.0f * sin2pi(warmLfo_);
        for (auto& side : warmLp_) for (auto& lp : side) lp.setHz(hz, rateH);
        const float g = gain_[Warm] * 0.15f;
        for (uint32_t s = 0; s < h; ++s) {
            const float l = warmLp_[0][1].lp(warmLp_[0][0].lp(TL[s])) * g;
            const float r = warmLp_[1][1].lp(warmLp_[1][0].lp(TR[s])) * g;
            HL[s] += l;
            HR[s] += r;
            HV[s] += 0.55f * (l + r);
        }
    }

    /* Strings: two saws a voice, each with its own slow vibrato. */
    if (active(Strings)) {
        std::memset(TL, 0, h * sizeof(float));
        std::memset(TR, 0, h * sizeof(float));
        vib_[0] = wrap1(vib_[0] + 4.7f * blockSec);
        vib_[1] = wrap1(vib_[1] + 5.3f * blockSec);
        const float m0 = 1.0f + 0.0025f * sin2pi(vib_[0]), m1 = 1.0f + 0.0025f * sin2pi(vib_[1]);
        for (auto& v : cv_) {
            const float i0 = v.inc * 0.996f * m0, i1 = v.inc * 1.004f * m1;
            float p0 = v.sph[0], p1 = v.sph[1];
            for (uint32_t s = 0; s < h; ++s) {
                p0 += i0; if (p0 >= 1.0f) p0 -= 1.0f;
                p1 += i1; if (p1 >= 1.0f) p1 -= 1.0f;
                const float a = saw(p0, i0), b = saw(p1, i1);
                TL[s] += a * v.gl + 0.4f * b * v.gr;
                TR[s] += b * v.gr + 0.4f * a * v.gl;
            }
            v.sph[0] = p0;
            v.sph[1] = p1;
        }
        for (auto& side : strLp_) for (auto& lp : side) lp.setHz(2800.0f, rateH);
        const float g = gain_[Strings] * 0.05f;
        for (uint32_t s = 0; s < h; ++s) {
            const float l = strLp_[0][1].lp(strLp_[0][0].lp(TL[s])) * g;
            const float r = strLp_[1][1].lp(strLp_[1][0].lp(TR[s])) * g;
            HL[s] += l;
            HR[s] += r;
            HV[s] += 0.6f * (l + r);
        }
    }

    /* Noise: white noise through resonators on every tone of the chord and
     * its octave -- the chord made of air. Their width morphs slowly between
     * breath (wide) and tone (narrow), the loudness held through it. */
    if (active(Noise)) {
        noiseLfo_ = wrap1(noiseLfo_ + blockSec / 23.0f);
        const float m = 0.5f + 0.5f * sin2pi(noiseLfo_);
        const float k = 0.012f + 0.16f * m * m;
        const bool retune = std::fabs(k - noiseK_) > 1e-4f || moving;
        noiseK_ = k;
        if (retune) {
            for (auto& v : cv_) {
                for (int o = 0; o < 2; ++o) {
                    const float hz = midiHz(v.midi + 12.0f * (float)o);
                    v.res[o].set(hz, 1.0f - 0.5f * k, rateH);
                    v.resGain[o] = std::sqrt(v.res[o].k * 150.0f / hz) * (o ? 0.5f : 1.0f);
                }
            }
        }
        const float g = gain_[Noise] * 0.55f;
        for (uint32_t s = 0; s < h; ++s) {
            const float a = rng_.bi(), b = rng_.bi();
            float l = 0.0f, r = 0.0f;
            for (int vi = 0; vi < kChordVoices; ++vi) {
                ChordVoice& v = cv_[vi];
                const float x = vi & 1 ? b : a;
                const float y = v.res[0].band(x) * v.resGain[0] + v.res[1].band(x) * v.resGain[1];
                l += y * v.gl;
                r += y * v.gr;
            }
            l *= g;
            r *= g;
            HL[s] += l;
            HR[s] += r;
            HV[s] += 0.7f * (l + r);
        }
    }

    /* Sub: the root two octaves down, a sine with a touch of its octave. */
    if (active(Sub)) {
        const float inc = midiHz(subMidi_) / rateH;
        const float g = gain_[Sub] * 0.38f;
        for (uint32_t s = 0; s < h; ++s) {
            subPh_ += inc;
            if (subPh_ >= 1.0f) subPh_ -= 1.0f;
            const float x = (sin2pi(subPh_) + 0.12f * sin2pi(wrap1(2.0f * subPh_))) * g;
            HL[s] += x;
            HR[s] += x;
        }
    }

    /* Back up to the full rate: each half-rate sample, and the midpoint to
     * the one before it. */
    float* L = dL_.get();
    float* R = dR_.get();
    float* V = rv_.get();
    for (uint32_t s = 0; s < h; ++s) {
        const uint32_t o = 2 * s;
        L[o] += 0.5f * (upL_ + HL[s]);
        R[o] += 0.5f * (upR_ + HR[s]);
        V[o] += 0.5f * (upV_ + HV[s]);
        if (o + 1 < n) {
            L[o + 1] += HL[s];
            R[o + 1] += HR[s];
            V[o + 1] += HV[s];
        }
        upL_ = HL[s];
        upR_ = HR[s];
        upV_ = HV[s];
    }
}

void Voices::renderMel(uint32_t n)
{
    float* L = mL_.get();
    float* R = mR_.get();
    for (auto& m : mel_) {
        if (!m.on) continue;
        const float lg = gain_[m.layer];
        for (uint32_t s = 0; s < n; ++s) {
            float v;
            switch (m.layer) {
            case Bells:
                m.mph = wrap1(m.mph + m.inc * 3.5f);
                v = sin2pi(wrap1(m.ph + m.idx * sin2pi(m.mph)));
                m.idx *= m.idxMul;
                break;
            case Rhodes:
                m.mph = wrap1(m.mph + m.inc);
                v = sin2pi(wrap1(m.ph + m.idx * sin2pi(m.mph))) + m.part * sin2pi(wrap1(14.0f * m.ph));
                m.idx *= m.idxMul;
                m.part *= m.partMul;
                break;
            case Pluck:
                m.lpz += m.lpa * (saw(m.ph, m.inc) - m.lpz);
                v = m.lpz;
                m.lpa = std::max(m.lpaMin, m.lpa * m.lpaMul);
                break;
            default:
                v = sin2pi(m.ph) + m.part * sin2pi(wrap1(5.4f * m.ph));
                m.part *= m.partMul;
                break;
            }
            m.ph = wrap1(m.ph + m.inc);
            if (m.att < 1.0f) m.att = std::min(1.0f, m.att + m.attInc);
            v *= m.amp * m.att * lg;
            m.amp *= m.ampMul;
            L[s] += v * m.gl;
            R[s] += v * m.gr;
        }
        if (m.amp < kSilent) m.on = false;
    }
}

void Voices::renderHits(uint32_t n)
{
    float* L = dL_.get();
    float* R = dR_.get();
    float* V = rv_.get();
    for (auto& h : hit_) {
        if (!h.on) continue;
        const float lg = gain_[h.layer];
        const float send = h.kind == Hit::Kick || h.kind == Hit::Heart ? 0.1f : h.kind == Hit::Drop ? 0.6f : 0.3f;
        for (uint32_t s = 0; s < n; ++s) {
            float v;
            switch (h.kind) {
            case Hit::Kick:
            case Hit::Heart:
            case Hit::Drop:
                h.ph = wrap1(h.ph + h.inc);
                h.inc = h.incEnd + (h.inc - h.incEnd) * h.incMul;
                v = sin2pi(h.ph);
                break;
            case Hit::Shaker: {
                const float x = rng_.bi();
                v = x - h.hp.lp(x);
                break;
            }
            default:
                v = h.bp.band(s == 0 && h.ph == 0.0f ? 1.0f : 0.0f);
                h.ph = 1.0f;
                break;
            }
            if (h.att < 1.0f) h.att = std::min(1.0f, h.att + h.attInc);
            v *= h.amp * h.att * lg;
            h.amp *= h.ampMul;
            L[s] += v * h.gl;
            R[s] += v * h.gr;
            V[s] += v * send;
        }
        if (h.amp < kSilent) h.on = false;
    }
}

void Voices::renderTextures(uint32_t n)
{
    float* L = dL_.get();
    float* R = dR_.get();
    float* V = rv_.get();
    const float blockSec = (float)n / rate_;
    const float drift = e_.drift_.load(std::memory_order_relaxed);

    if (active(Vinyl)) {
        const float g = gain_[Vinyl];
        const float p = 14.0f / rate_;
        for (uint32_t s = 0; s < n; ++s) {
            const float hiss = 0.012f * vinylHiss_.lp(rng_.bi());
            float imp = 0.0f;
            if (rng_.unit() < p) {
                const float u = rng_.unit();
                imp = 0.5f * u * u * u * (rng_.next() & 1 ? 1.0f : -1.0f);
                panGains(0.5f + 0.4f * rng_.bi(), crackleL_, crackleR_);
            }
            const float c = imp - vinylCrackle_.lp(imp);
            L[s] += g * (hiss + c * crackleL_);
            R[s] += g * (hiss + c * crackleR_);
        }
    }
    if (active(Rain)) {
        const float g = gain_[Rain] * 0.09f;
        for (uint32_t s = 0; s < n; ++s) {
            const float a = rng_.bi(), b = rng_.bi();
            const float l = rainHi_[0].lp(a) - rainLo_[0].lp(a);
            const float r = rainHi_[1].lp(b) - rainLo_[1].lp(b);
            L[s] += g * l;
            R[s] += g * r;
            V[s] += 0.3f * g * (l + r);
        }
        if (!e_.freeze_.load(std::memory_order_relaxed) && rng_.unit() < 9.0f * blockSec) {
            spawnHit(Hit::Drop, Rain, 0.5f + 0.5f * rng_.unit());
        }
    }
    if (active(Sea)) {
        seaPh_ = wrap1(seaPh_ + 0.065f * drift * blockSec);
        float amp[2];
        for (int c = 0; c < 2; ++c) {
            const float sw = 0.5f + 0.5f * sin2pi(wrap1(seaPh_ + 0.37f * (float)c));
            const float sw2 = sw * sw;
            seaLp_[c][0].setHz(180.0f + 1400.0f * sw2, rate_);
            seaLp_[c][1].setHz(180.0f + 1400.0f * sw2, rate_);
            amp[c] = gain_[Sea] * (0.04f + 0.28f * sw2);
        }
        for (uint32_t s = 0; s < n; ++s) {
            const float l = seaLp_[0][1].lp(seaLp_[0][0].lp(rng_.bi())) * amp[0];
            const float r = seaLp_[1][1].lp(seaLp_[1][0].lp(rng_.bi())) * amp[1];
            L[s] += l;
            R[s] += r;
            V[s] += 0.35f * (l + r);
        }
    }
}

void Voices::renderGrains(float gain, uint32_t n)
{
    float* L = dL_.get();
    float* R = dR_.get();
    float* V = rv_.get();
    const float g = 0.35f * seedGain_ * gain;
    const float last = (float)(seedLen_ - 1);
    for (auto& gr : grain_) {
        if (!gr.on) continue;
        const float invLen = 1.0f / (float)gr.len;
        for (uint32_t s = 0; s < n && gr.t < gr.len; ++s, ++gr.t) {
            float p = gr.pos;
            if (p < 0.0f) p += last;
            if (p >= last) p -= last;
            gr.pos = p + gr.rate;
            const uint32_t i = (uint32_t)p;
            const float f = p - (float)i;
            const float x = seed_[i] + f * (seed_[i + 1 < seedLen_ ? i + 1 : 0] - seed_[i]);
            const float w = sin2pi(0.5f * (float)gr.t * invLen);
            const float v = x * w * w * g;
            L[s] += v * gr.gl;
            R[s] += v * gr.gr;
            V[s] += 0.7f * v;
        }
        if (gr.t >= gr.len) gr.on = false;
    }
}

void Voices::process(const float* in, float* out, uint32_t n)
{
    /* MIC SEED first: the bus is processed in place, the output overwrites
     * the input. */
    if (e_.seedReq_.exchange(false, std::memory_order_relaxed) && !capture_) {
        capture_ = seedLen_;
        capturePeak_ = 0.0f;
        /* The Seed layer is silent while it listens (the mics would hear
         * it); a grain cut there does not come back half-way through. */
        for (auto& g : grain_) g.on = false;
        e_.seedState_.store((uint8_t)DriftEngine::SeedState::Listening, std::memory_order_relaxed);
    }
    if (capture_) {
        const uint32_t at = seedLen_ - capture_;
        const uint32_t take = std::min(capture_, n);
        for (uint32_t i = 0; i < take; ++i) {
            const float x = 0.5f * (in[2 * i] + in[2 * i + 1]);
            take_[at + i] = x;
            capturePeak_ = std::max(capturePeak_, std::fabs(x));
        }
        capture_ -= take;
        if (!capture_) {
            const bool ok = capturePeak_ > 0.004f;
            if (ok) {
                seed_.swap(take_);
                seedGain_ = clampf(0.7f / capturePeak_, 0.5f, 40.0f);
                e_.seedFromMic_.store(true, std::memory_order_relaxed);
            }
            e_.seedState_.store((uint8_t)(ok ? DriftEngine::SeedState::Planted : DriftEngine::SeedState::TooQuiet),
                                std::memory_order_relaxed);
        }
    }

    const float blockSec = (float)n / rate_;
    const bool freeze = e_.freeze_.load(std::memory_order_relaxed);

    // Harmony, master, layer fades.
    const uint32_t hg = e_.harmonyGen_.load(std::memory_order_relaxed);
    if (hg != harmonyGen_) {
        harmony();
        harmonyGen_ = hg;
    }
    const uint32_t mg = e_.masterGen_.load(std::memory_order_relaxed);
    if (mg != masterGen_) {
        masterGen_ = mg;
        const float want = e_.masterWant_.load(std::memory_order_relaxed);
        const uint32_t ms = e_.masterMs_.load(std::memory_order_relaxed);
        masterLeft_ = std::max<uint32_t>(1, (uint32_t)((float)ms * rate_ / 1000.0f));
        masterStep_ = (want - master_) / (float)masterLeft_;
        masterTarget_ = want;
    }
    for (int l = 0; l < kLayers; ++l) {
        const float want = e_.on_[l].load(std::memory_order_relaxed) ? e_.want_[l].load(std::memory_order_relaxed) : 0.0f;
        const float up = blockSec / kFadeInSec, down = blockSec / kFadeOutSec;
        float& g = gain_[l];
        g = want > g ? std::min(want, g + up) : std::max(want, g - down);
    }

    // The generator.
    const float drift = clampf(e_.drift_.load(std::memory_order_relaxed), 0.25f, 2.0f);
    const double stepLen = (double)rate_ * 60.0 / (double)(kPulseBpm * drift) / 4.0;
    if (!freeze) {
        stepAcc_ += (double)n;
        while (stepAcc_ >= stepLen) {
            stepAcc_ -= stepLen;
            step();
        }
        if (active(Seed) && !capture_ && rng_.unit() < 7.0f * blockSec) spawnGrain();
    }

    std::memset(dL_.get(), 0, n * sizeof(float));
    std::memset(dR_.get(), 0, n * sizeof(float));
    std::memset(mL_.get(), 0, n * sizeof(float));
    std::memset(mR_.get(), 0, n * sizeof(float));
    std::memset(rv_.get(), 0, n * sizeof(float));

    /* The chord morphs every ~14 s at DRIFT 1x, gliding most of the way. */
    if (!freeze && e_.morph_.load(std::memory_order_relaxed)) {
        const double period = 14.0 * (double)rate_ / (double)drift;
        morphAcc_ += (double)n;
        if (morphAcc_ >= period) {
            morphAcc_ = 0.0;
            glideTau_ = 0.6f * (float)(period / rate_) * 0.3f;
            nextChord();
        }
    }
    renderChord(n, blockSec);
    renderMel(n);
    renderHits(n);
    renderTextures(n);
    if (!capture_) renderGrains(gain_[Seed], n);

    // Space: the melodies' ping-pong, the reverb, the tone.
    const float bright = e_.bright_.load(std::memory_order_relaxed);
    const float space = e_.space_.load(std::memory_order_relaxed);
    if (bright != bright_ || space != space_ || freeze != revFrozen_) {
        bright_ = bright;
        space_ = space;
        revFrozen_ = freeze;
        rev_.setDecay(freeze ? 0.0f : 1.5f + 13.0f * space * std::sqrt(space));
        rev_.setDamp(1500.0f + 13000.0f * bright * bright);
        const float toneHz = 300.0f * std::pow(60.0f, bright);
        tone_[0].set(toneHz, 0.15f, rate_);
        tone_[1].set(toneHz, 0.15f, rate_);
    }
    const float wantIn = freeze ? 0.0f : 0.25f + space;
    const float wantWet = (0.35f + 0.65f * space) * (freeze ? 1.3f : 1.0f);
    const float wantDry = 1.0f - 0.3f * space;
    const float k = 1.0f - std::exp(-blockSec / 0.08f);
    const float wantTime = std::min((float)(3.0 * stepLen), (kDelaySec - 0.1f) * rate_);
    const float vWant = clampf(e_.volume_.load(std::memory_order_relaxed), 0.0f, 1.0f);
    const float v0 = volume_;
    volume_ += (vWant - volume_) * k;
    const float g0 = 1.4f * v0 * v0, g1 = 1.4f * volume_ * volume_;
    const float gStep = (g1 - g0) / (float)n;
    float vol = g0;
    if (dlyTime_ <= 0.0f) dlyTime_ = wantTime;

    /* Nothing playing and every tail gone: the space has nothing to carry.
     * The delay, the reverb and the tone are skipped (their state is silent
     * already) until a layer or a voice comes back. */
    bool sounding = false;
    for (int l = 0; l < kLayers && !sounding; ++l) sounding = gain_[l] > 0.0f;
    for (const auto& m : mel_) sounding |= m.on;
    for (const auto& h : hit_) sounding |= h.on;
    if (sounding || capture_) quietBlocks_ = 0;
    else if (quietBlocks_ < 0xFFFF) ++quietBlocks_;
    if (quietBlocks_ * blockSec > 20.0f && !freeze && masterLeft_ == 0 && !e_.rec_.load(std::memory_order_relaxed)) {
        std::memset(out, 0, n * 2 * sizeof(float));
        e_.level_.store(0.0f, std::memory_order_relaxed);
        return;
    }

    float* L = dL_.get();
    float* R = dR_.get();
    float* ML = mL_.get();
    float* MR = mR_.get();
    float* V = rv_.get();
    float peak = 0.0f;
    const bool rec = e_.rec_.load(std::memory_order_relaxed);
    int16_t* ring = e_.recRing_.get();
    uint32_t rw = e_.recW_.load(std::memory_order_relaxed);
    const uint32_t rr = e_.recR_.load(std::memory_order_acquire);
    uint32_t dropped = 0;

    for (uint32_t s = 0; s < n; ++s) {
        revIn_ += (wantIn - revIn_) * (k / (float)n);
        revWet_ += (wantWet - revWet_) * (k / (float)n);
        revDry_ += (wantDry - revDry_) * (k / (float)n);
        dlyTime_ += (wantTime - dlyTime_) * 0.0005f;

        const float dl = dly_[0].read(dlyTime_), dr = dly_[1].read(dlyTime_);
        dly_[0].write(0.5f * (ML[s] + MR[s]) + 0.42f * dlyFb_[1].lp(dr));
        dly_[1].write(0.42f * dlyFb_[0].lp(dl));
        const float ml = ML[s] + 0.28f * dl, mr = MR[s] + 0.28f * dr;
        float l = L[s] + ml, r = R[s] + mr;
        V[s] += 0.8f * (ml + mr);

        float wl, wr;
        rev_.tick(V[s] * revIn_ * 0.5f, wl, wr);
        l = l * revDry_ + wl * revWet_;
        r = r * revDry_ + wr * revWet_;

        l = tone_[0].low(l);
        r = tone_[1].low(r);
        if (masterLeft_) {
            master_ = --masterLeft_ ? master_ + masterStep_ : masterTarget_;
        }
        vol += gStep;
        l = softClip(l * master_ * vol);
        r = softClip(r * master_ * vol);
        out[2 * s] = l;
        out[2 * s + 1] = r;
        peak = std::max(peak, std::max(std::fabs(l), std::fabs(r)));

        if (rec && ring) {
            if (rw - rr < DriftEngine::kRecFrames) {
                const uint32_t i = (rw & (DriftEngine::kRecFrames - 1)) * 2;
                ring[i] = (int16_t)(l * 32767.0f);
                ring[i + 1] = (int16_t)(r * 32767.0f);
                ++rw;
            } else {
                ++dropped;
            }
        }
    }
    if (rec) e_.recW_.store(rw, std::memory_order_release);
    if (dropped) e_.recDropped_.fetch_add(dropped, std::memory_order_relaxed);
    e_.level_.store(peak, std::memory_order_relaxed);
}

// ── DriftEngine ────────────────────────────────────────────────────────────

DriftEngine::DriftEngine()
{
    for (int l = 0; l < kLayers; ++l) {
        on_[l].store(false, std::memory_order_relaxed);
        want_[l].store(0.75f, std::memory_order_relaxed);
    }
}

DriftEngine::~DriftEngine() = default;

void DriftEngine::setLayer(int layer, bool on, float level)
{
    if (layer < 0 || layer >= kLayers) return;
    if (level >= 0.0f) want_[layer].store(clampf(level, 0.0f, 1.0f), std::memory_order_relaxed);
    on_[layer].store(on, std::memory_order_relaxed);
}

void DriftEngine::setMood(int mood, uint32_t glideMs)
{
    mood_.store(mood, std::memory_order_relaxed);
    glideMs_.store(glideMs, std::memory_order_relaxed);
    harmonyGen_.fetch_add(1, std::memory_order_release);
}

void DriftEngine::setMaster(float gain, uint32_t ms)
{
    masterWant_.store(clampf(gain, 0.0f, 1.0f), std::memory_order_relaxed);
    masterMs_.store(ms, std::memory_order_relaxed);
    masterGen_.fetch_add(1, std::memory_order_release);
}

void DriftEngine::push(uint8_t type, uint8_t layer, uint8_t midi)
{
    const uint32_t w = evW_.load(std::memory_order_relaxed);
    if (w - evR_.load(std::memory_order_acquire) >= kEvents) return;   // the screen is behind: drop
    events_[w & (kEvents - 1)] = Event{type, layer, midi};
    evW_.store(w + 1, std::memory_order_release);
}

bool DriftEngine::popEvent(Event& e)
{
    const uint32_t r = evR_.load(std::memory_order_relaxed);
    if (r == evW_.load(std::memory_order_acquire)) return false;
    e = events_[r & (kEvents - 1)];
    evR_.store(r + 1, std::memory_order_release);
    return true;
}

uint32_t DriftEngine::readRecording(int16_t* dst, uint32_t maxFrames)
{
    const uint32_t r = recR_.load(std::memory_order_relaxed);
    const uint32_t avail = recW_.load(std::memory_order_acquire) - r;
    const uint32_t take = std::min(avail, maxFrames);
    for (uint32_t i = 0; i < take; ++i) {
        const uint32_t at = ((r + i) & (kRecFrames - 1)) * 2;
        dst[2 * i] = recRing_[at];
        dst[2 * i + 1] = recRing_[at + 1];
    }
    recR_.store(r + take, std::memory_order_release);
    return take;
}

void DriftEngine::onPrepare(uint32_t maxFrames, uint32_t sampleRate)
{
    if (ready_ && sampleRate == rate_) return;
    ready_ = false;
    rate_ = sampleRate;
    std::unique_ptr<Voices> v(new (std::nothrow) Voices(*this));
    (void)maxFrames;
    if (!v || !v->init(sampleRate)) return;
    if (!recRing_) recRing_.reset(new (std::nothrow) int16_t[kRecFrames * 2]);
    v_ = std::move(v);
    ready_ = true;
}

void DriftEngine::unload()
{
    ready_ = false;
    v_.reset();
    recRing_.reset();
}

void DriftEngine::process(const float* in, float* out, uint32_t frames)
{
    if (!ready_ || !v_) {
        std::memset(out, 0, frames * 2 * sizeof(float));
        return;
    }
    /* A block longer than the scratch is rendered in pieces. */
    uint32_t done = 0;
    while (done < frames) {
        const uint32_t n = std::min(frames - done, kChunk);
        v_->process(in + 2 * done, out + 2 * done, n);
        done += n;
    }
}

} // namespace drift
