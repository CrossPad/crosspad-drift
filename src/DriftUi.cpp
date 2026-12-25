// SPDX-License-Identifier: GPL-3.0-or-later
//
// Drift's screen -- see DriftUi.hpp. Ported from the LVGL prototype
// (LVGL PROTO/lvgl_drift/cp_drift.c), the layout and the look 1:1; what
// changed: the generator moved into the engine (a screen timer drifts by a
// whole frame whenever the panel is busy, ~30 ms), the pads' task no longer
// touches LVGL, and every object property is set only when it changed --
// an LVGL style set invalidates its whole object even when the value is the
// same, and a visual of ~140 objects redrawn whole every frame keeps the
// SPI busy all the time.
#include "DriftUi.hpp"

#include "DriftTables.hpp"

#include "crosspad-gui/components/touch_gesture.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <mutex>
#include <new>

using namespace drift;

namespace {

constexpr int W = 320;
constexpr int H = 240;
constexpr int HORIZON_Y = 172;
constexpr int N_STARS = 20;
constexpr int N_RAIN = 24;
constexpr int N_GRAIN = 16;
constexpr int N_SPECK = 8;
constexpr int N_RING = 4;
constexpr int WAVE_PTS = 41;
constexpr int GLOW = 144;            // the drones' glow, an A8 image this many px across
constexpr uint32_t EVOLVE_MS = 4u * 60u * 1000u;
constexpr uint32_t IDLE_MS = 5000;
constexpr int SK_Y = 206;            // the soft keys' row: a press there while hidden only wakes them
constexpr uint32_t HOLD_MS = 350;    // the encoder's switch held this long freezes; shorter is a click
constexpr uint32_t VIZ_MS = 50;      // the visual's frame: slow things, 20 fps is plenty and leaves the SPI time

constexpr uint32_t FAM_COL[4] = {0xA77BF0, 0x4FE0B0, 0x4EA6D3, 0xFFC857};      // drone, melody, texture, pulse
constexpr uint16_t FAM_BREATH_MS[4] = {9000, 6000, 7000, 2000};
constexpr uint8_t SLEEP_OPT[4] = {0, 15, 30, 60};

struct LayerState { bool on; float v; float vis; };

struct State {
    cp_drift_audio_t au;
    bool has_au;
    LayerState L[kLayers];
    int scene, mood, chord_root, chord_stack;
    float drift, bright, space, volume, level, kick_a;
    bool freeze, cap, cap_turned, evolve, rec, rec_cut, awake, touching, chrome;
    uint32_t cap_at;
    uint8_t sleep;
    uint32_t sleep_end, next_evolve, rec_start, rec_cut_ms, last_input;
    float vt;
    uint32_t rng;
    bool saved;
    // For a computer that shows this screen, or for a screen that shows one.
    bool shown, want_frames;
    uint32_t rain, flash_at;
    uint8_t flashes;
    drift::ScreenFrame out;              // the frame being gathered
    // Left by the pads' task for the LVGL thread.
    int pending_pad;
    uint8_t pending_vel;
    bool pending_poke, pending_changed;
};
State S;

struct Ui {
    lv_obj_t *root, *viz, *blob[4], *horizon, *wave[3], *star[N_STARS], *rain[N_RAIN], *grain[N_GRAIN],
        *speck[N_SPECK], *ring[N_RING];
    lv_obj_t *hd, *sn, *md, *st, *rec, *mid, *mid_b, *mid_s, *xy, *sk, *key[5], *list, *row[4], *wake, *wake_b,
        *tint, *cross_h, *cross_v, *cross_o, *exit;
    lv_point_precise_t hp[WAVE_PTS], wp[3][WAVE_PTS], chp[2], cvp[2];
    bool horizon_flat;
    float star_l[N_STARS];
    int star_next;
    float grain_l[N_GRAIN], grain_y[N_GRAIN];
    int grain_next;
    float ring_l[N_RING], ring_r[N_RING];
    int ring_next;
    float rain_seed[N_RAIN][3];
    lv_timer_t *mid_t, *gen_t, *viz_t;
    uint32_t viz_last, st_ms, frame;
};
Ui U;

std::recursive_mutex s_mutex;
#define LOCKED std::lock_guard<std::recursive_mutex> _lock(s_mutex)

/* ── helpers ─────────────────────────────────────────────────────────── */

uint32_t rnd() { S.rng ^= S.rng << 13; S.rng ^= S.rng >> 17; S.rng ^= S.rng << 5; return S.rng; }
float frand() { return (float)(rnd() & 0xFFFF) / 65535.f; }
int clampi(int v, int a, int b) { return v < a ? a : v > b ? b : v; }
float clampf(float v, float a, float b) { return v < a ? a : v > b ? b : v; }
lv_color_t C(uint32_t h) { return lv_color_hex(h); }
uint32_t now() { return lv_tick_get(); }

/* One soft glow, alpha only, made once: every drone draws it recoloured.
 * Three concentric circles a drone up to ~320 px across were a mask
 * computed per pixel for every frame of the visual -- with the drones on,
 * a frame took longer than the frame time and the LVGL thread never let go
 * of core 0 (the CDC verbs and the USB stack starved). An A8 image is a
 * plain alpha blend. */
uint8_t* s_glowPx = nullptr;
lv_image_dsc_t s_glow;

void make_glow()
{
    if (s_glowPx) return;
    s_glowPx = new (std::nothrow) uint8_t[GLOW * GLOW];
    if (!s_glowPx) return;
    const float c = (GLOW - 1) * .5f;
    for (int y = 0; y < GLOW; y++) {
        for (int x = 0; x < GLOW; x++) {
            const float d = sqrtf((x - c) * (x - c) + (y - c) * (y - c)) / c;
            const float a = d >= 1 ? 0 : expf(-4.f * d * d) - expf(-4.f) * d;
            s_glowPx[y * GLOW + x] = (uint8_t)clampf(a * 255.f, 0, 255);
        }
    }
    std::memset(&s_glow, 0, sizeof s_glow);
    s_glow.header.magic = LV_IMAGE_HEADER_MAGIC;
    s_glow.header.cf = LV_COLOR_FORMAT_A8;
    s_glow.header.w = GLOW;
    s_glow.header.h = GLOW;
    s_glow.header.stride = GLOW;
    s_glow.data = s_glowPx;
    s_glow.data_size = GLOW * GLOW;
}

/* Each set only when it changes: see the header comment. */
void set_pos(lv_obj_t* o, int x, int y)
{
    if (lv_obj_get_style_x(o, LV_PART_MAIN) != x || lv_obj_get_style_y(o, LV_PART_MAIN) != y) lv_obj_set_pos(o, x, y);
}
void set_size(lv_obj_t* o, int w, int h)
{
    if (lv_obj_get_style_width(o, LV_PART_MAIN) != w || lv_obj_get_style_height(o, LV_PART_MAIN) != h) lv_obj_set_size(o, w, h);
}
void set_bg_opa(lv_obj_t* o, int v)
{
    const lv_opa_t a = (lv_opa_t)clampi(v, 0, 255);
    if (lv_obj_get_style_bg_opa(o, LV_PART_MAIN) != a) lv_obj_set_style_bg_opa(o, a, 0);
}
void set_line_opa(lv_obj_t* o, int v)
{
    const lv_opa_t a = (lv_opa_t)clampi(v, 0, 255);
    if (lv_obj_get_style_line_opa(o, LV_PART_MAIN) != a) lv_obj_set_style_line_opa(o, a, 0);
}
void show(lv_obj_t* o, bool on)
{
    if (lv_obj_has_flag(o, LV_OBJ_FLAG_HIDDEN) == on) {
        if (on) lv_obj_remove_flag(o, LV_OBJ_FLAG_HIDDEN);
        else lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
    }
}
void set_text(lv_obj_t* l, const char* t)
{
    if (std::strcmp(lv_label_get_text(l), t) != 0) lv_label_set_text(l, t);
}
void set_checked(lv_obj_t* o, bool on)
{
    if (lv_obj_has_state(o, LV_STATE_CHECKED) != on) lv_obj_set_state(o, LV_STATE_CHECKED, on);
}

void poke();
void status();

/* ── the audio bridge ────────────────────────────────────────────────── */

void send_space() { if (S.has_au && S.au.space) S.au.space(S.bright, S.space, S.freeze, S.au.user); }
void send_mood(uint32_t glide) { if (S.has_au && S.au.mood) S.au.mood(S.mood, glide, S.au.user); }
void send_morph() { if (S.has_au && S.au.morph) S.au.morph(S.evolve, S.au.user); }
void send_volume() { if (S.has_au && S.au.volume) S.au.volume(S.volume, S.au.user); }
void changed() { if (S.has_au && S.au.changed) S.au.changed(S.au.user); }
void set_layer(int i, bool on, float v)
{
    LayerState& L = S.L[i];
    L.on = on;
    if (v >= 0) L.v = v;
    if (S.has_au && S.au.layer && S.awake) S.au.layer(i, on, L.v, S.au.user);
}

/* ── transient message + header ──────────────────────────────────────── */

void mid_hide(lv_timer_t*) { lv_obj_fade_out(U.mid, 500, 0); }
void flash(const char* b, const char* s)
{
    S.flashes++;
    S.flash_at = now();
    lv_label_set_text(U.mid_b, b);
    lv_label_set_text(U.mid_s, s ? s : "");
    lv_obj_fade_in(U.mid, 300, 0);
    if (U.mid_t) {
        lv_timer_reset(U.mid_t);
    } else {
        U.mid_t = lv_timer_create(mid_hide, 1800, nullptr);
        /* Kept after it fires: a one-shot LVGL timer deletes itself, and the
         * next flash() would reset a freed one. */
        lv_timer_set_auto_delete(U.mid_t, false);
    }
    lv_timer_set_repeat_count(U.mid_t, 1);
    lv_timer_resume(U.mid_t);
}
void header()
{
    const Scene& sc = kSceneDefs[S.scene];
    const Mood& m = kMoodDefs[S.mood];
    set_text(U.sn, sc.name);
    char b[32];
    std::snprintf(b, sizeof b, "%s  %s", m.key, m.name);
    set_text(U.md, b);
    lv_obj_set_style_bg_color(U.root, C(sc.bg2), 0);
    lv_obj_set_style_bg_grad_color(U.root, C(sc.bg), 0);
    for (auto* k : U.key) lv_obj_set_style_bg_color(k, C(sc.a), LV_STATE_CHECKED);
    for (int i = 0; i < 4; i++) lv_obj_set_style_image_recolor(U.blob[i], C(i & 1 ? sc.a : sc.b), 0);
    lv_obj_set_style_line_color(U.horizon, C(sc.a), 0);
    for (auto* w : U.wave) lv_obj_set_style_line_color(w, C(sc.b), 0);
    for (auto* o : U.star) lv_obj_set_style_bg_color(o, C(sc.b), 0);
    for (auto* o : U.rain) lv_obj_set_style_bg_color(o, C(sc.b), 0);
    for (auto* o : U.grain) lv_obj_set_style_bg_color(o, C(sc.a), 0);
    for (auto* o : U.ring) lv_obj_set_style_arc_color(o, C(sc.a), LV_PART_MAIN);
}

void fmt_t(char* b, size_t n, uint32_t ms)
{
    const uint32_t s = ms / 1000;
    std::snprintf(b, n, "%lu:%02lu", (unsigned long)(s / 60), (unsigned long)(s % 60));
}

void status()
{
    char b[96] = "", t[24];
    const uint32_t n = now();
    std::snprintf(t, sizeof t, "%s%s  ", kChordRootName[S.chord_root % 7], S.chord_stack ? "add9" : "9");
    std::strcat(b, t);
    if (S.freeze) std::strcat(b, "FREEZE  ");
    if (S.evolve) {
        fmt_t(t, sizeof t, S.next_evolve > n ? S.next_evolve - n : 0);
        std::strcat(b, "EVOLVE ");
        std::strcat(b, t);
        std::strcat(b, "  ");
    }
    if (S.sleep) {
        fmt_t(t, sizeof t, S.sleep_end > n ? S.sleep_end - n : 0);
        std::strcat(b, "SLEEP ");
        std::strcat(b, t);
        std::strcat(b, "  ");
    }
    if (S.drift != 1.f) {
        std::snprintf(t, sizeof t, "DRIFT %.2gx", S.drift);
        std::strcat(b, t);
    }
    set_text(U.st, b);
    const lv_color_t sc = S.freeze ? C(0x4EA6D3) : C(0xE8EAED);
    if (!lv_color_eq(lv_obj_get_style_text_color(U.st, LV_PART_MAIN), sc)) lv_obj_set_style_text_color(U.st, sc, 0);
    if (S.rec) {
        fmt_t(t, sizeof t, n - S.rec_start);
        char r[32];
        std::snprintf(r, sizeof r, LV_SYMBOL_STOP " %s", t);
        set_text(U.rec, r);
    } else if (S.rec_cut) {
        /* A take the card cut short: its length stays up, for whoever comes
         * back hours later, until REC is pressed again. */
        fmt_t(t, sizeof t, S.rec_cut_ms);
        char r[32];
        std::snprintf(r, sizeof r, "REC CUT %s", t);
        set_text(U.rec, r);
    }
    show(U.rec, S.rec || S.rec_cut);
    set_checked(U.key[1], S.evolve);
    set_checked(U.key[2], S.sleep != 0);
    set_checked(U.key[4], S.rec);
    char sl[16];
    if (S.sleep) std::snprintf(sl, sizeof sl, "SLEEP %d", S.sleep);
    else std::strcpy(sl, "SLEEP");
    set_text(lv_obj_get_child(U.key[2], 0), sl);
    set_text(lv_obj_get_child(U.key[4], 0), S.rec ? "STOP" : "REC");
}

/* ── scenes, moods, waking, sleeping ─────────────────────────────────── */

void set_mood(int m)
{
    S.mood = (m % kMoods + kMoods) % kMoods;
    header();
    send_mood(3000);
}

void set_scene(int i)
{
    S.scene = clampi(i, 0, kScenes - 1);
    S.mood = kSceneDefs[S.scene].mood;
    header();
    send_mood(3000);
    for (int k = 0; k < kLayers; k++) {
        const bool on = kSceneDefs[S.scene].pads & (1u << k);
        if (on != S.L[k].on) set_layer(k, on, on ? .75f : -1);
    }
    char s[24];
    std::snprintf(s, sizeof s, "%s %s", kMoodDefs[S.mood].key, kMoodDefs[S.mood].name);
    flash(kSceneDefs[S.scene].name, s);
    changed();
}

void wake_up()
{
    if (S.awake) return;
    S.awake = true;
    show(U.wake, false);
    if (S.has_au && S.au.master) S.au.master(1, 1500, S.au.user);
    S.next_evolve = now() + EVOLVE_MS;
    send_space();
    if (S.has_au && S.au.drift) S.au.drift(S.drift, S.au.user);
    send_mood(0);
    send_morph();
    send_volume();
    bool any = false;
    for (int k = 0; k < kLayers; k++) {
        if (S.L[k].on) {
            set_layer(k, true, -1);
            any = true;
        }
    }
    if (!any) set_scene(S.scene);
    poke();
}

void goodnight()
{
    S.awake = false;
    S.sleep = 0;
    for (int k = 0; k < kLayers; k++) {
        if (S.L[k].on && S.has_au && S.au.layer) S.au.layer(k, false, -1, S.au.user);
    }
    if (S.rec) {
        S.rec = false;
        if (S.has_au && S.au.rec) S.au.rec(false, S.au.user);
    }
    lv_label_set_text(U.wake_b, "GOOD NIGHT");
    show(U.wake, true);
    if (S.has_au && S.au.power_off) S.au.power_off(S.au.user);
}

/* ── the chrome fades when nothing touches it ────────────────────────── */

void keys_clickable(bool on)
{
    for (auto* k : U.key) {
        if (on) lv_obj_add_flag(k, LV_OBJ_FLAG_CLICKABLE);
        else lv_obj_remove_flag(k, LV_OBJ_FLAG_CLICKABLE);
    }
}

void poke()
{
    S.last_input = now();
    if (S.chrome) return;
    S.chrome = true;
    lv_anim_delete(U.sk, nullptr);
    lv_anim_delete(U.hd, nullptr);
    lv_anim_delete(U.st, nullptr);
    lv_obj_set_style_opa(U.sk, LV_OPA_COVER, 0);
    lv_obj_set_style_opa(U.hd, LV_OPA_COVER, 0);
    lv_obj_set_style_opa(U.st, 160, 0);
    keys_clickable(true);
}

void opa_cb(void* o, int32_t v) { lv_obj_set_style_opa((lv_obj_t*)o, (lv_opa_t)v, 0); }
void fade_to(lv_obj_t* o, lv_opa_t to)
{
    lv_anim_t a;
    lv_anim_init(&a);
    lv_anim_set_var(&a, o);
    lv_anim_set_exec_cb(&a, opa_cb);
    lv_anim_set_values(&a, lv_obj_get_style_opa(o, LV_PART_MAIN), to);
    lv_anim_set_duration(&a, 1200);
    lv_anim_start(&a);
}
void fade_chrome()
{
    S.chrome = false;
    fade_to(U.sk, 0);
    fade_to(U.hd, 128);
    fade_to(U.st, 77);
    keys_clickable(false);
}

/* ── what the engine played ──────────────────────────────────────────── */

/* A star, a ring or a grain born at x, y; kept for the next frame a computer gets. */
void spark(uint8_t type, int x, int y)
{
    if (S.want_frames && S.out.n < drift::ScreenFrame::kSparks)
        S.out.spark[S.out.n++] = {type, (uint16_t)x, (uint8_t)y};
    if (type == drift::ScreenFrame::Star) {
        const int i = U.star_next++ % N_STARS;
        U.star_l[i] = 1;
        set_pos(U.star[i], x, y);
    } else if (type == drift::ScreenFrame::Ring) {
        const int i = U.ring_next++ % N_RING;
        U.ring_l[i] = 1;
        U.ring_r[i] = 4;
    } else {
        const int i = U.grain_next++ % N_GRAIN;
        U.grain_l[i] = 1;
        U.grain_y[i] = (float)y;
        set_pos(U.grain[i], x, y);
    }
}
void viz_star(uint8_t midi)
{
    const int x = 30 + (int)(frand() * 260);
    spark(drift::ScreenFrame::Star, x, 150 - clampi((midi - 60) * 4, 0, 120));
}
void viz_ring() { spark(drift::ScreenFrame::Ring, 0, 0); }
void viz_grain()
{
    const int y = (int)(150 + frand() * 60);
    spark(drift::ScreenFrame::Grain, (int)(frand() * W), y);
}

/* Where the rain's drops are, from one number. */
void seed_rain(uint32_t seed)
{
    for (auto& drop : U.rain_seed) {
        for (float& v : drop) {
            seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5;
            v = (float)(seed & 0xFFFF) / 65535.f;
        }
    }
}

/* ── EVOLVE and SLEEP (a slow timer) ─────────────────────────────────── */

/* EVOLVE, every few minutes: one melody instrument hands over to another
 * (the chord morphs on its own in the engine meanwhile). */
void evolve()
{
    int on[4], off[4], a = 0, b = 0;
    for (int n = Bells; n <= Kalimba; n++) {
        if (S.L[n].on) on[a++] = n;
        else off[b++] = n;
    }
    if (!a || !b) return;
    const int x = on[rnd() % a], y = off[rnd() % b];
    const float v = S.L[x].v;
    set_layer(x, false, -1);
    set_layer(y, true, v);
    flash(kLayerDefs[y].name, "EVOLVE");
}

void gen_tick(lv_timer_t*)
{
    LOCKED;
    if (!S.awake || S.shown) return;   // a screen that shows a CrossPad decides nothing
    const uint32_t n = now();
    if (S.cap && !S.freeze && !S.cap_turned && n - S.cap_at >= HOLD_MS) {
        S.freeze = true;
        send_space();
        status();
    }
    if (S.evolve && !S.freeze && n >= S.next_evolve) {
        S.next_evolve = n + EVOLVE_MS;
        evolve();
    }
    if (S.sleep && n >= S.sleep_end) goodnight();
}

/* ── the visual ──────────────────────────────────────────────────────── */

/* The kick dies away, stars, rings and grains age: @p dt seconds. */
void age(float dt)
{
    S.kick_a *= powf(.02f, dt);
    if (S.freeze) return;
    for (float& l : U.star_l) {
        l -= dt / 3;
        if (l < 0) l = 0;
    }
    for (int i = 0; i < N_RING; i++) {
        U.ring_r[i] += dt * 70;
        U.ring_l[i] -= dt / 3;
    }
    for (int i = 0; i < N_GRAIN; i++) {
        U.grain_l[i] -= dt / 2;
        U.grain_y[i] -= dt * 14;
    }
}

/* The visual as it stands now; @p odd: a frame the vinyl's specks skip. */
void paint(bool odd)
{
    const float br = .45f + S.bright * .75f;

    /* Drone glows: one each, drifting; brighter with the level and X. */
    for (int i = 0; i < 4; i++) {
        const float a = S.L[Warm + i].vis;
        const int opa = (int)clampf(150 * a * br * (.75f + .5f * S.level) * (.8f + .4f * S.space), 0, 255) & ~7;
        show(U.blob[i], opa > 0);
        if (opa <= 0) continue;
        const int cx = 160 + (int)(sinf(S.vt * .06f + i * 1.7f) * 100), cy = 100 + (int)(cosf(S.vt * .045f + i * 2.3f) * 42);
        set_pos(U.blob[i], (cx - GLOW / 2) & ~3, (cy - GLOW / 2) & ~3);   // a 144 px redraw: every 4 px, not 2
        if (lv_obj_get_style_image_opa(U.blob[i], LV_PART_MAIN) != opa) lv_obj_set_style_image_opa(U.blob[i], (lv_opa_t)opa, 0);
    }

    /* Rain. */
    const float rn = S.L[Rain].vis;
    for (int i = 0; i < N_RAIN; i++) {
        show(U.rain[i], rn >= .01f);
        if (rn < .01f) continue;
        const float* r = U.rain_seed[i];
        const int y = (int)fmodf(r[1] * 260 + S.vt * (150 + r[2] * 80), 270) - 20;
        set_pos(U.rain[i], (int)fmodf(r[0] * 360 - y * .18f + 360, 360) - 20, y);
        set_bg_opa(U.rain[i], (int)(100 * rn));
    }

    /* Vinyl specks. */
    const float vy = S.L[Vinyl].vis;
    for (auto* sp : U.speck) {
        if (odd) break;
        const bool v = vy > .01f && frand() < .5f;
        show(sp, v);
        if (v) {
            set_pos(sp, rnd() % W, rnd() % H);
            set_bg_opa(sp, (int)(90 * vy));
        }
    }

    /* The horizon thumps with the kick. */
    if (S.kick_a > 0.01f || !U.horizon_flat) {
        U.horizon_flat = S.kick_a <= 0.01f;
        for (int i = 0; i < WAVE_PTS; i++) {
            const float x = i * 8.f;
            U.hp[i].x = x;
            U.hp[i].y = U.horizon_flat ? HORIZON_Y
                                       : HORIZON_Y + sinf(x * .06f - S.vt * 3) * S.kick_a * 7 * expf(-fabsf(x - 160) / 90);
        }
        lv_line_set_points(U.horizon, U.hp, WAVE_PTS);
        set_line_opa(U.horizon, (int)(90 + S.kick_a * 100));
    }

    /* The sea. */
    const float se = S.L[Sea].vis;
    for (int k = 0; k < 3; k++) {
        show(U.wave[k], se >= .01f);
        if (se < .01f) continue;
        for (int i = 0; i < WAVE_PTS; i++) {
            const float x = i * 8.f;
            U.wp[k][i].x = x;
            U.wp[k][i].y = (float)(int)(186 + k * 11 + sinf(x * .025f + S.vt * (.5f + k * .13f) + k) * 4);
        }
        lv_line_set_points(U.wave[k], U.wp[k], WAVE_PTS);
        set_line_opa(U.wave[k], (int)((90 - k * 20) * se));
    }

    /* Stars (melody notes), rings (the heart), grains (the seed). */
    for (int i = 0; i < N_STARS; i++) {
        show(U.star[i], U.star_l[i] > 0);
        if (U.star_l[i] <= 0) continue;
        const int sz = 2 + (int)(U.star_l[i] * 4);
        set_size(U.star[i], sz, sz);
        set_bg_opa(U.star[i], (int)(255 * U.star_l[i]) & ~7);
    }
    for (int i = 0; i < N_RING; i++) {
        show(U.ring[i], U.ring_l[i] > 0);
        if (U.ring_l[i] <= 0) continue;
        const int r = (int)U.ring_r[i];
        set_size(U.ring[i], r * 2, r * 2);
        set_pos(U.ring[i], 160 - r, HORIZON_Y - r);
        const lv_opa_t ao = (lv_opa_t)((int)(128 * U.ring_l[i]) & ~7);
        if (lv_obj_get_style_arc_opa(U.ring[i], LV_PART_MAIN) != ao) lv_obj_set_style_arc_opa(U.ring[i], ao, LV_PART_MAIN);
    }
    for (int i = 0; i < N_GRAIN; i++) {
        show(U.grain[i], U.grain_l[i] > 0);
        if (U.grain_l[i] <= 0) continue;
        set_pos(U.grain[i], lv_obj_get_style_x(U.grain[i], LV_PART_MAIN), (int)U.grain_y[i]);
        set_bg_opa(U.grain[i], (int)(200 * U.grain_l[i]) & ~7);
    }
    show(U.tint, S.freeze);
}


void viz_tick(lv_timer_t*)
{
    LOCKED;
    if (S.shown) return;   // the CrossPad's frames draw it
    const uint32_t n = now();
    float dt = (float)(n - U.viz_last) / 1000.f;
    U.viz_last = n;
    if (dt > .2f) dt = .2f;
    U.frame++;
    if (!S.freeze) S.vt += dt * S.drift;
    if (S.chrome && n - S.last_input > IDLE_MS && !S.touching) fade_chrome();
    for (auto& L : S.L) {
        const float tg = (L.on && S.awake) ? L.v : 0;
        L.vis += (tg - L.vis) * clampf(dt / 1.6f, 0, 1);
    }
    age(dt);
    const bool odd = U.frame & 1, send = S.want_frames && S.has_au && S.au.frame;
    if (send) S.out.rng = S.rng;
    paint(odd);
    const bool write = n - U.st_ms > 500;
    if (write) {
        U.st_ms = n;
        status();
    }
    if (send) {
        S.out.status = write;
        S.out.freeze = S.freeze;
        S.out.odd = odd;
        S.out.vt = S.vt;
        S.out.ms = (uint8_t)(dt * 1000.f + .5f);
        S.out.level = (uint8_t)(clampf(S.level, 0, 1) * 255.f + .5f);
        S.out.kick = (uint8_t)(clampf(S.kick_a, 0, 1) * 255.f + .5f);
        for (int k = 0; k < kLayers; k++) S.out.vis[k] = (uint8_t)(clampf(S.L[k].vis, 0, 1) * 255.f + .5f);
        S.au.frame(S.out, S.au.user);
    }
    S.out.n = 0;
}

/* ── input ───────────────────────────────────────────────────────────── */

void xy_ev(lv_event_t* e)
{
    LOCKED;
    const lv_event_code_t c = lv_event_get_code(e);
    if (c == LV_EVENT_RELEASED || c == LV_EVENT_PRESS_LOST) {
        if (S.touching) changed();
        S.touching = false;
        show(U.xy, false);
        show(U.cross_h, false);
        show(U.cross_v, false);
        show(U.cross_o, false);
        return;
    }
    if (c != LV_EVENT_PRESSED && c != LV_EVENT_PRESSING) return;
    if (!S.awake) return;
    lv_point_t p;
    lv_indev_get_point(lv_indev_active(), &p);
    if (c == LV_EVENT_PRESSED) {
        show(U.list, false);
        /* A press on the hidden soft keys only brings them back. */
        if (!S.chrome && p.y >= SK_Y) {
            poke();
            return;
        }
        S.touching = true;
    }
    if (!S.touching) return;
    S.bright = clampf(p.x / (float)W, 0, 1);
    S.space = clampf(1 - p.y / (float)H, 0, 1);
    send_space();
    char b[40];
    std::snprintf(b, sizeof b, "BRIGHT %d  \xC2\xB7  SPACE %d", (int)(S.bright * 100), (int)(S.space * 100));
    set_text(U.xy, b);
    show(U.xy, true);
    U.chp[0] = {0, (lv_value_precise_t)p.y};
    U.chp[1] = {W, (lv_value_precise_t)p.y};
    U.cvp[0] = {(lv_value_precise_t)p.x, 0};
    U.cvp[1] = {(lv_value_precise_t)p.x, H};
    lv_line_set_points(U.cross_h, U.chp, 2);
    lv_line_set_points(U.cross_v, U.cvp, 2);
    set_pos(U.cross_o, p.x - 13, p.y - 13);
    show(U.cross_h, true);
    show(U.cross_v, true);
    show(U.cross_o, true);
    poke();
}

void wake_ev(lv_event_t*)
{
    LOCKED;
    lv_label_set_text(U.wake_b, "DRIFT");
    wake_up();
}

void row_ev(lv_event_t* e)
{
    LOCKED;
    set_scene((int)(intptr_t)lv_event_get_user_data(e));
    show(U.list, false);
    poke();
}

void exit_ev(lv_event_t*)
{
    if (S.has_au && S.au.exit) S.au.exit(S.au.user);
}

void key_ev(lv_event_t* e)
{
    LOCKED;
    const int k = (int)(intptr_t)lv_event_get_user_data(e);
    poke();
    const uint32_t n = now();
    switch (k) {
    case 0:
        for (int i = 0; i < kScenes; i++) set_checked(U.row[i], i == S.scene);
        show(U.list, true);
        break;
    case 1:
        S.evolve = !S.evolve;
        S.next_evolve = n + EVOLVE_MS;
        send_morph();
        flash(S.evolve ? "Evolve on" : "Chord held", S.evolve ? "THE CHORD MORPHS" : "EVOLVE OFF");
        changed();
        break;
    case 2: {
        int i = 0;
        while (i < 4 && SLEEP_OPT[i] != S.sleep) i++;
        S.sleep = SLEEP_OPT[(i + 1) & 3];
        if (S.sleep) {
            S.sleep_end = n + S.sleep * 60000u;
            if (S.has_au && S.au.master) S.au.master(0, S.sleep * 60000u, S.au.user);
            char b[12];
            std::snprintf(b, sizeof b, "%d min", S.sleep);
            flash(b, "FADE TO SILENCE");
        } else {
            if (S.has_au && S.au.master) S.au.master(1, 2000, S.au.user);
            flash("Sleep off", "");
        }
        break;
    }
    case 3:
        flash("Listening", "3 SECONDS  \xC2\xB7  MIC SEED");
        if (S.has_au && S.au.seed_start) S.au.seed_start(S.au.user);
        else cp_drift_seed_done(false, false);
        break;
    case 4:
        /* STOP says nothing yet: "Saved" comes from cp_drift_rec_ended(),
         * once the writer has closed the file. */
        S.rec = !S.rec;
        S.rec_cut = false;
        if (S.rec) S.rec_start = n;
        if (S.has_au && S.au.rec) S.au.rec(S.rec, S.au.user);
        else if (!S.rec) cp_drift_rec_ended(true, 0);
        break;
    }
    status();
}

/* ── build ───────────────────────────────────────────────────────────── */

lv_obj_t* box(lv_obj_t* p, int x, int y, int w, int h, int radius)
{
    lv_obj_t* o = lv_obj_create(p);
    lv_obj_remove_style_all(o);
    lv_obj_set_pos(o, x, y);
    lv_obj_set_size(o, w, h);
    lv_obj_set_style_radius(o, radius, 0);
    lv_obj_set_style_bg_opa(o, LV_OPA_COVER, 0);
    lv_obj_remove_flag(o, (lv_obj_flag_t)(LV_OBJ_FLAG_CLICKABLE | LV_OBJ_FLAG_SCROLLABLE));
    return o;
}
lv_obj_t* label(lv_obj_t* p, const lv_font_t* f, uint32_t col, int ls)
{
    lv_obj_t* l = lv_label_create(p);
    lv_obj_set_style_text_font(l, f, 0);
    lv_obj_set_style_text_color(l, C(col), 0);
    lv_obj_set_style_text_letter_space(l, ls, 0);
    return l;
}
lv_obj_t* line(lv_obj_t* p, int w, uint32_t col)
{
    lv_obj_t* l = lv_line_create(p);
    lv_obj_set_style_line_width(l, w, 0);
    lv_obj_set_style_line_color(l, C(col), 0);
    lv_obj_set_style_line_rounded(l, true, 0);
    lv_obj_remove_flag(l, LV_OBJ_FLAG_CLICKABLE);
    return l;
}

/* The timers with it: the screen itself is deleted later, and another one may
 * be up by then. */
void forget_screen()
{
    if (U.mid_t) lv_timer_delete(U.mid_t);
    if (U.gen_t) lv_timer_delete(U.gen_t);
    if (U.viz_t) lv_timer_delete(U.viz_t);
    std::memset(&U, 0, sizeof U);
}
void root_gone(lv_event_t* e)
{
    LOCKED;
    if (lv_event_get_target(e) == U.root) forget_screen();
}

} // namespace

lv_obj_t* cp_drift_create(lv_obj_t* parent)
{
    LOCKED;
    std::memset(&U, 0, sizeof U);
    S.rng = 0x9E3779B9u ^ lv_tick_get();
    if (!S.saved) {
        S.drift = 1;
        S.bright = .55f;
        S.space = .6f;
        S.volume = .75f;
        S.evolve = true;
        S.mood = kSceneDefs[0].mood;
        for (int k = 0; k < kLayers; k++) {
            S.L[k].v = .75f;
            S.L[k].on = kSceneDefs[0].pads & (1u << k);
        }
    }
    S.awake = false;
    S.chrome = false;
    S.freeze = S.cap = S.cap_turned = S.touching = S.rec = S.rec_cut = false;
    S.sleep = 0;
    S.pending_pad = -1;
    for (auto& L : S.L) L.vis = 0;

    U.root = lv_obj_create(parent);
    lv_obj_remove_style_all(U.root);
    lv_obj_set_size(U.root, W, H);
    lv_obj_set_style_bg_opa(U.root, LV_OPA_COVER, 0);
    lv_obj_set_style_bg_grad_dir(U.root, LV_GRAD_DIR_VER, 0);
    lv_obj_remove_flag(U.root, LV_OBJ_FLAG_SCROLLABLE);

    U.viz = lv_obj_create(U.root);
    lv_obj_remove_style_all(U.viz);
    lv_obj_set_size(U.viz, W, H);
    lv_obj_add_flag(U.viz, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_remove_flag(U.viz, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_GESTURE_BUBBLE));
    /* A finger run sideways is the XY surface's, not the screen-wide back
     * swipe (the FX Pad's lesson). */
    lv_obj_add_flag(U.viz, crosspad_gui::kDragsHorizontal);
    lv_obj_add_event_cb(U.viz, xy_ev, LV_EVENT_ALL, nullptr);
    make_glow();
    for (auto*& o : U.blob) {
        o = lv_image_create(U.viz);
        if (s_glowPx) lv_image_set_src(o, &s_glow);
        lv_obj_set_style_image_recolor_opa(o, LV_OPA_COVER, 0);
        lv_obj_set_style_image_opa(o, 0, 0);
        lv_obj_remove_flag(o, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
    }
    S.rain = rnd();
    seed_rain(S.rain);
    for (int i = 0; i < N_RAIN; i++) {
        U.rain[i] = box(U.viz, 0, 0, 1, 9, 0);
        lv_obj_add_flag(U.rain[i], LV_OBJ_FLAG_HIDDEN);
    }
    for (auto*& o : U.speck) {
        o = box(U.viz, 0, 0, 1, 1, 0);
        lv_obj_set_style_bg_color(o, C(0xFFFFFF), 0);
        lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
    }
    U.horizon = line(U.viz, 1, 0xFFFFFF);
    for (auto*& w : U.wave) {
        w = line(U.viz, 1, 0xFFFFFF);
        lv_obj_add_flag(w, LV_OBJ_FLAG_HIDDEN);
    }
    for (auto*& r : U.ring) {
        r = lv_arc_create(U.viz);
        lv_obj_remove_style(r, nullptr, LV_PART_KNOB);
        lv_obj_remove_style(r, nullptr, LV_PART_INDICATOR);
        lv_arc_set_bg_angles(r, 180, 360);
        lv_obj_set_style_arc_width(r, 2, LV_PART_MAIN);
        lv_obj_set_style_pad_all(r, 0, 0);
        lv_obj_set_style_bg_opa(r, 0, 0);
        lv_obj_set_style_border_width(r, 0, 0);
        lv_obj_remove_flag(r, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_add_flag(r, LV_OBJ_FLAG_HIDDEN);
    }
    for (auto*& o : U.star) {
        o = box(U.viz, 0, 0, 2, 2, LV_RADIUS_CIRCLE);
        lv_obj_set_style_bg_opa(o, 0, 0);
        lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
    }
    for (auto*& o : U.grain) {
        o = box(U.viz, 0, 0, 2, 2, 0);
        lv_obj_add_flag(o, LV_OBJ_FLAG_HIDDEN);
    }
    U.tint = box(U.viz, 0, 0, W, H, 0);
    lv_obj_set_style_bg_color(U.tint, C(0x4EA6D3), 0);
    lv_obj_set_style_bg_opa(U.tint, 20, 0);
    lv_obj_add_flag(U.tint, LV_OBJ_FLAG_HIDDEN);
    U.cross_h = line(U.viz, 1, 0xFFFFFF);
    U.cross_v = line(U.viz, 1, 0xFFFFFF);
    for (auto* l : {U.cross_h, U.cross_v}) {
        lv_obj_set_style_line_opa(l, 46, 0);
        lv_obj_set_style_line_dash_width(l, 2, 0);
        lv_obj_set_style_line_dash_gap(l, 4, 0);
        lv_obj_add_flag(l, LV_OBJ_FLAG_HIDDEN);
    }
    U.cross_o = box(U.viz, 0, 0, 26, 26, LV_RADIUS_CIRCLE);
    lv_obj_set_style_bg_opa(U.cross_o, 0, 0);
    lv_obj_set_style_border_width(U.cross_o, 2, 0);
    lv_obj_set_style_border_color(U.cross_o, C(0xFFFFFF), 0);
    lv_obj_add_flag(U.cross_o, LV_OBJ_FLAG_HIDDEN);

    /* The chrome. */
    U.hd = lv_obj_create(U.root);
    lv_obj_remove_style_all(U.hd);
    lv_obj_set_pos(U.hd, 12, 8);
    lv_obj_set_size(U.hd, 296, 20);
    lv_obj_remove_flag(U.hd, LV_OBJ_FLAG_CLICKABLE);
    U.sn = label(U.hd, &lv_font_montserrat_14, 0xE8EAED, 0);
    lv_obj_align(U.sn, LV_ALIGN_LEFT_MID, 0, 0);
    U.md = label(U.hd, &lv_font_montserrat_14, 0xE8EAED, 1);
    lv_obj_align(U.md, LV_ALIGN_RIGHT_MID, 0, 0);
    U.st = label(U.root, &lv_font_montserrat_10, 0xE8EAED, 1);
    lv_label_set_text(U.st, "");
    lv_obj_set_pos(U.st, 12, 30);
    lv_obj_set_style_opa(U.st, 160, 0);
    U.rec = label(U.root, &lv_font_montserrat_10, 0xFF5C5C, 1);
    lv_label_set_text(U.rec, "");
    lv_obj_align(U.rec, LV_ALIGN_TOP_RIGHT, -12, 30);
    lv_obj_add_flag(U.rec, LV_OBJ_FLAG_HIDDEN);
    U.mid = lv_obj_create(U.root);
    lv_obj_remove_style_all(U.mid);
    lv_obj_set_size(U.mid, W, 50);
    lv_obj_set_pos(U.mid, 0, 88);
    lv_obj_set_flex_flow(U.mid, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(U.mid, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(U.mid, 4, 0);
    lv_obj_remove_flag(U.mid, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_style_opa(U.mid, 0, 0);
    U.mid_b = label(U.mid, &lv_font_montserrat_24, 0xFFFFFF, 0);
    U.mid_s = label(U.mid, &lv_font_montserrat_10, 0xE8EAED, 2);
    U.xy = label(U.root, &lv_font_montserrat_10, 0xFFFFFF, 2);
    lv_label_set_text(U.xy, "");
    lv_obj_align(U.xy, LV_ALIGN_TOP_MID, 0, 186);
    lv_obj_add_flag(U.xy, LV_OBJ_FLAG_HIDDEN);

    U.sk = lv_obj_create(U.root);
    lv_obj_remove_style_all(U.sk);
    lv_obj_set_pos(U.sk, 4, SK_Y);
    lv_obj_set_size(U.sk, 312, 30);
    lv_obj_set_flex_flow(U.sk, LV_FLEX_FLOW_ROW);
    lv_obj_set_style_pad_column(U.sk, 4, 0);
    lv_obj_remove_flag(U.sk, (lv_obj_flag_t)(LV_OBJ_FLAG_SCROLLABLE | LV_OBJ_FLAG_CLICKABLE));
    static const char* KN[5] = {"SCENE", "EVOLVE", "SLEEP", "SEED", "REC"};
    for (int i = 0; i < 5; i++) {
        lv_obj_t* b = lv_button_create(U.sk);
        lv_obj_remove_style_all(b);
        lv_obj_set_size(b, 59, 30);
        U.key[i] = b;
        lv_obj_set_style_radius(b, 15, 0);
        lv_obj_set_style_bg_color(b, C(0x000000), 0);
        lv_obj_set_style_bg_opa(b, 90, 0);
        lv_obj_set_style_border_width(b, 1, 0);
        lv_obj_set_style_border_color(b, C(0xFFFFFF), 0);
        lv_obj_set_style_border_opa(b, 40, 0);
        lv_obj_set_style_bg_opa(b, LV_OPA_COVER, LV_STATE_CHECKED);
        lv_obj_set_style_border_width(b, 0, LV_STATE_CHECKED);
        lv_obj_set_style_text_color(b, C(0xE8EAED), 0);
        lv_obj_set_style_text_color(b, C(0x06120C), LV_STATE_CHECKED);
        lv_obj_set_style_bg_opa(b, 160, LV_STATE_PRESSED);
        lv_obj_t* l = lv_label_create(b);
        lv_label_set_text(l, KN[i]);
        lv_obj_set_style_text_font(l, &lv_font_montserrat_10, 0);
        lv_obj_set_style_text_letter_space(l, 1, 0);
        lv_obj_center(l);
        lv_obj_add_event_cb(b, key_ev, LV_EVENT_CLICKED, (void*)(intptr_t)i);
    }

    U.list = box(U.root, 0, 0, W, H, 0);
    lv_obj_set_style_bg_color(U.list, C(0x05060A), 0);
    lv_obj_set_style_bg_opa(U.list, 220, 0);
    lv_obj_add_flag(U.list, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_t* lt = label(U.list, &lv_font_montserrat_10, 0xE8EAED, 2);
    lv_label_set_text(lt, "SCENES");
    lv_obj_set_pos(lt, 12, 12);
    lv_obj_set_style_opa(lt, 180, 0);
    /* Back to the full firmware in the other slot. */
    U.exit = lv_button_create(U.list);
    lv_obj_remove_style_all(U.exit);
    lv_obj_set_size(U.exit, 84, 22);
    lv_obj_align(U.exit, LV_ALIGN_TOP_RIGHT, -8, 6);
    lv_obj_set_style_radius(U.exit, 11, 0);
    lv_obj_set_style_border_width(U.exit, 1, 0);
    lv_obj_set_style_border_color(U.exit, C(0xFFFFFF), 0);
    lv_obj_set_style_border_opa(U.exit, 60, 0);
    lv_obj_set_style_bg_color(U.exit, C(0xFFFFFF), 0);
    lv_obj_set_style_bg_opa(U.exit, 0, 0);
    lv_obj_set_style_bg_opa(U.exit, 40, LV_STATE_PRESSED);
    lv_obj_t* el = label(U.exit, &lv_font_montserrat_10, 0xE8EAED, 1);
    lv_label_set_text(el, "MAIN FW " LV_SYMBOL_RIGHT);
    lv_obj_center(el);
    lv_obj_add_event_cb(U.exit, exit_ev, LV_EVENT_CLICKED, nullptr);
    for (int i = 0; i < kScenes; i++) {
        lv_obj_t* r = box(U.list, 8, 34 + i * 50, 304, 46, 10);
        U.row[i] = r;
        lv_obj_add_flag(r, LV_OBJ_FLAG_CLICKABLE);
        lv_obj_set_style_bg_color(r, C(0xFFFFFF), 0);
        lv_obj_set_style_bg_opa(r, 10, 0);
        lv_obj_set_style_bg_opa(r, 26, LV_STATE_CHECKED);
        lv_obj_set_style_bg_opa(r, 40, LV_STATE_PRESSED);
        lv_obj_t* dot = box(r, 12, 16, 14, 14, LV_RADIUS_CIRCLE);
        lv_obj_set_style_bg_color(dot, C(kSceneDefs[i].a), 0);
        lv_obj_set_style_shadow_width(dot, 10, 0);
        lv_obj_set_style_shadow_color(dot, C(kSceneDefs[i].a), 0);
        lv_obj_set_style_shadow_opa(dot, 160, 0);
        lv_obj_t* nm = label(r, &lv_font_montserrat_16, 0xE8EAED, 0);
        lv_label_set_text(nm, kSceneDefs[i].name);
        lv_obj_align(nm, LV_ALIGN_LEFT_MID, 36, 0);
        lv_obj_t* m = label(r, &lv_font_montserrat_10, 0xE8EAED, 1);
        lv_label_set_text_fmt(m, "%s %s", kMoodDefs[kSceneDefs[i].mood].key, kMoodDefs[kSceneDefs[i].mood].name);
        lv_obj_align(m, LV_ALIGN_RIGHT_MID, -12, 0);
        lv_obj_set_style_opa(m, 180, 0);
        lv_obj_add_event_cb(r, row_ev, LV_EVENT_CLICKED, (void*)(intptr_t)i);
    }
    lv_obj_add_flag(U.list, LV_OBJ_FLAG_HIDDEN);

    U.wake = box(U.root, 0, 0, W, H, 0);
    lv_obj_set_style_bg_color(U.wake, C(0x05060B), 0);
    lv_obj_add_flag(U.wake, LV_OBJ_FLAG_CLICKABLE);
    lv_obj_set_flex_flow(U.wake, LV_FLEX_FLOW_COLUMN);
    lv_obj_set_flex_align(U.wake, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER, LV_FLEX_ALIGN_CENTER);
    lv_obj_set_style_pad_row(U.wake, 8, 0);
    U.wake_b = label(U.wake, &lv_font_montserrat_24, 0xE8EAED, 7);
    lv_label_set_text(U.wake_b, "DRIFT");
    lv_obj_t* ws = label(U.wake, &lv_font_montserrat_10, 0xE8EAED, 2);
    lv_label_set_text(ws, "TAP TO WAKE");
    lv_obj_set_style_opa(ws, 150, 0);
    lv_obj_add_event_cb(U.wake, wake_ev, LV_EVENT_CLICKED, nullptr);

    header();
    status();
    U.viz_last = now();
    U.horizon_flat = false;
    U.gen_t = lv_timer_create(gen_tick, 50, nullptr);
    U.viz_t = lv_timer_create(viz_tick, VIZ_MS, nullptr);
    lv_obj_add_event_cb(U.root, root_gone, LV_EVENT_DELETE, nullptr);
    /* Switched on, it plays: no wake screen at boot. */
    wake_up();
    return U.root;
}

void cp_drift_forget(void)
{
    LOCKED;
    forget_screen();
    S.awake = false;
}

void cp_drift_set_audio(const cp_drift_audio_t* a)
{
    LOCKED;
    if (a) {
        S.au = *a;
        S.has_au = true;
    } else {
        S.has_au = false;
    }
}

void cp_drift_get_state(cp_drift_state_t* s)
{
    LOCKED;
    s->scene = S.scene;
    s->mood = S.mood;
    s->drift = S.drift;
    s->bright = S.bright;
    s->space = S.space;
    s->volume = S.volume;
    s->evolve = S.evolve;
    s->on = 0;
    for (int k = 0; k < kLayers; k++) {
        if (S.L[k].on) s->on |= (uint16_t)(1u << k);
        s->level[k] = (uint8_t)clampi((int)(S.L[k].v * 100 + .5f), 0, 100);
    }
    s->saved = true;
}

void cp_drift_set_state(const cp_drift_state_t* s)
{
    LOCKED;
    if (!s->saved) return;
    S.saved = true;
    S.scene = clampi(s->scene, 0, kScenes - 1);
    S.mood = clampi(s->mood, 0, kMoods - 1);
    S.drift = clampf(s->drift, .25f, 2);
    S.bright = clampf(s->bright, 0, 1);
    S.space = clampf(s->space, 0, 1);
    S.volume = clampf(s->volume, 0, 1);
    S.evolve = s->evolve;
    for (int k = 0; k < kLayers; k++) {
        S.L[k].on = s->on & (1u << k);
        S.L[k].v = clampf(s->level[k] / 100.f, .3f, 1);
    }
}

void cp_drift_tick(void)
{
    LOCKED;
    if (!U.root) return;
    if (S.pending_pad >= 0) {
        const int idx = S.pending_pad;
        S.pending_pad = -1;
        wake_up();
        set_layer(idx, !S.L[idx].on, clampf(S.pending_vel / 127.f, .3f, 1));
        S.pending_poke = S.pending_changed = true;
    }
    if (S.pending_poke) {
        S.pending_poke = false;
        poke();
    }
    if (S.pending_changed) {
        S.pending_changed = false;
        changed();
    }
}

void cp_drift_pad(int idx, uint8_t vel)
{
    if (idx < 0 || idx >= kLayers) return;
    LOCKED;
    if (!U.root) return;
    if (!S.awake) {                       // waking touches the screen: the LVGL thread does it
        S.pending_pad = idx;
        S.pending_vel = vel;
        return;
    }
    set_layer(idx, !S.L[idx].on, clampf(vel / 127.f, .3f, 1));
    S.pending_poke = S.pending_changed = true;
}

uint32_t cp_drift_pad_color(int idx)
{
    LOCKED;
    if (idx < 0 || idx >= kLayers || !S.L[idx].on || !S.awake) return 0;
    const int f = (int)kLayerDefs[idx].family;
    const uint32_t per = FAM_BREATH_MS[f];
    const float ph = (float)(now() % per) / (float)per;
    const float k = S.L[idx].v * (.4f + .6f * (.5f + .5f * cosf(ph * 6.2832f)));
    const uint32_t c = FAM_COL[f];
    return ((uint32_t)(((c >> 16) & 255) * k) << 16) | ((uint32_t)(((c >> 8) & 255) * k) << 8) |
           (uint32_t)((c & 255) * k);
}

void cp_drift_encoder(int d)
{
    LOCKED;
    if (!d || !U.root) return;
    wake_up();
    char b[24];
    if (S.cap) {
        S.cap_turned = true;
        if (S.freeze) {               // the turn, not the hold, is what was meant
            S.freeze = false;
            send_space();
        }
        S.drift = clampf(roundf((S.drift + (d > 0 ? .25f : -.25f)) * 4) / 4, .25f, 2);
        if (S.has_au && S.au.drift) S.au.drift(S.drift, S.au.user);
        std::snprintf(b, sizeof b, "%.2gx", S.drift);
        flash(b, "DRIFT SPEED");
    } else {
        S.volume = clampf(roundf((S.volume + (d > 0 ? .05f : -.05f)) * 20) / 20, 0, 1);
        send_volume();
        std::snprintf(b, sizeof b, "%d", (int)(S.volume * 100 + .5f));
        flash(b, "VOLUME");
    }
    changed();
    poke();
    status();
}

void cp_drift_cap_touch(bool down)
{
    LOCKED;
    if (!U.root) return;
    if (down) {
        wake_up();
        S.cap = true;
        S.cap_turned = false;
        S.cap_at = now();
    } else if (S.cap) {
        S.cap = false;
        if (S.freeze) {
            S.freeze = false;
            send_space();
        } else if (!S.cap_turned) {    // a click: the next mood
            set_mood(S.mood + 1);
            char b[24];
            std::snprintf(b, sizeof b, "%s %s", kMoodDefs[S.mood].key, kMoodDefs[S.mood].name);
            flash(b, "KEY  \xC2\xB7  MOOD");
            changed();
        }
    }
    poke();
    status();
}

bool cp_drift_back(void)
{
    LOCKED;
    if (U.list) show(U.list, false);       // the scene list closes; otherwise there is nothing to go back to
    return true;
}

void cp_drift_event(int type, int layer, uint8_t midi)
{
    LOCKED;
    if (!U.root) return;
    (void)layer;
    switch (type) {
    case 0: viz_star(midi); break;
    case 1: S.kick_a = 1; break;
    case 2: viz_ring(); break;
    case 3: viz_grain(); break;
    default: break;
    }
}

void cp_drift_set_level(float r)
{
    LOCKED;
    S.level += (clampf(r * 5, 0, 1) - S.level) * .1f;
}

void cp_drift_set_chord(int root, int stack)
{
    LOCKED;
    S.chord_root = root;
    S.chord_stack = stack;
}

void cp_drift_seed_done(bool ok, bool from_mic)
{
    LOCKED;
    if (!U.root) return;
    /* A refused take changes nothing: say which seed the grains still read. */
    if (ok) flash("Seed planted", "PAD 8  \xC2\xB7  GRAINS");
    else flash("Too quiet", from_mic ? "PAD 8  \xC2\xB7  LAST TAKE KEPT" : "PAD 8  \xC2\xB7  BUILT-IN SEED");
    set_layer(Seed, true, .8f);
    changed();
}

bool cp_drift_recording(void)
{
    LOCKED;
    return S.rec;
}

void cp_drift_rec_failed(void)
{
    LOCKED;
    if (!U.root) return;
    S.rec = false;
    flash("No card", "REC NEEDS THE SD CARD");
    status();
}

void cp_drift_rec_ended(bool saved, uint32_t seconds)
{
    LOCKED;
    if (!U.root) return;
    if (saved) {
        S.rec = false;         // already, unless the take was closed for MAIN FW
        flash("Saved", "WAV  \xC2\xB7  CARD");
    } else {
        S.rec = false;
        S.rec_cut = true;
        S.rec_cut_ms = seconds * 1000u;
        flash("REC stopped", "CARD FULL OR REMOVED");
    }
    status();
}

/* ── for a computer that shows this CrossPad, and on that computer ────── */

void cp_drift_want_frames(bool on)
{
    LOCKED;
    S.want_frames = on;
}

void cp_drift_get_screen(ScreenState& s)
{
    using T = ScreenState;
    LOCKED;
    s = T();
    if (!U.root) return;
    const uint32_t n = now();
    const bool list = !lv_obj_has_flag(U.list, LV_OBJ_FLAG_HIDDEN);
    s.flags = (S.freeze ? T::kFreeze : 0) | (S.evolve ? T::kEvolve : 0) | (S.rec ? T::kRec : 0) | (S.rec_cut ? T::kRecCut : 0) |
              (S.awake ? T::kAwake : 0) | (S.chrome ? T::kChrome : 0) | (list ? T::kList : 0);
    s.scene = (uint8_t)S.scene;
    s.mood = (uint8_t)S.mood;
    s.root = (uint8_t)clampi(S.chord_root, 0, 6);
    s.stack = S.chord_stack ? 1 : 0;
    s.drift = (uint8_t)clampi((int)(S.drift * 4 + .5f), 1, 8);
    s.bright = (uint8_t)(S.bright * 100 + .5f);
    s.space = (uint8_t)(S.space * 100 + .5f);
    s.volume = (uint8_t)(S.volume * 100 + .5f);
    for (int k = 0; k < kLayers; k++) {
        if (S.L[k].on) s.on |= (uint16_t)(1u << k);
        s.level[k] = (uint8_t)clampi((int)(S.L[k].v * 100 + .5f), 0, 100);
    }
    s.sleep = S.sleep;
    s.rain = S.rain;
    s.flashes = S.flashes;
    std::snprintf(s.flash, sizeof s.flash, "%s", lv_label_get_text(U.mid_b));
    std::snprintf(s.sub, sizeof s.sub, "%s", lv_label_get_text(U.mid_s));
    s.flashAge = S.flashes ? (uint8_t)clampi((int)((n - S.flash_at) / 10), 0, 255) : 255;
    s.sleepLeft = S.sleep && S.sleep_end > n ? S.sleep_end - n : 0;
    s.evolveLeft = S.next_evolve > n ? S.next_evolve - n : 0;
    s.recMs = S.rec ? n - S.rec_start : 0;
    s.recCutMs = S.rec_cut ? S.rec_cut_ms : 0;
}

void cp_drift_set_shown(bool on)
{
    LOCKED;
    S.shown = on;
}

void cp_drift_show(const ScreenState& s, uint32_t tick)
{
    using T = ScreenState;
    LOCKED;
    if (!U.root) return;
    S.shown = true;
    const bool scene = s.scene != S.scene || s.mood != S.mood;
    /* What a hand changed is written on the status line at once, as there; the chord with the next frame's. */
    const bool hand = (bool)(s.flags & T::kFreeze) != S.freeze || (bool)(s.flags & T::kEvolve) != S.evolve ||
                      (bool)(s.flags & T::kRec) != S.rec || (bool)(s.flags & T::kRecCut) != S.rec_cut || s.sleep != S.sleep ||
                      s.drift != (uint8_t)(S.drift * 4 + .5f) || !U.st_ms;
    S.scene = s.scene;
    S.mood = s.mood;
    S.chord_root = s.root;
    S.chord_stack = s.stack;
    S.drift = s.drift / 4.f;
    S.bright = s.bright / 100.f;
    S.space = s.space / 100.f;
    S.volume = s.volume / 100.f;
    for (int k = 0; k < kLayers; k++) {
        S.L[k].on = s.on & (1u << k);
        S.L[k].v = s.level[k] / 100.f;
    }
    S.freeze = s.flags & T::kFreeze;
    S.evolve = s.flags & T::kEvolve;
    S.rec = s.flags & T::kRec;
    S.rec_cut = s.flags & T::kRecCut;
    S.sleep = s.sleep;
    S.sleep_end = tick + s.sleepLeft;
    S.next_evolve = tick + s.evolveLeft;
    S.rec_start = tick - s.recMs;
    S.rec_cut_ms = s.recCutMs;
    if (S.rain != s.rain) {
        S.rain = s.rain;
        seed_rain(S.rain);
    }
    S.awake = s.flags & T::kAwake;
    if (!S.awake) set_text(U.wake_b, "GOOD NIGHT");
    show(U.wake, !S.awake);
    if (s.flags & T::kChrome) poke();
    else if (S.chrome) fade_chrome();
    const bool list = s.flags & T::kList;
    if (list)
        for (int i = 0; i < kScenes; i++) set_checked(U.row[i], i == S.scene);
    show(U.list, list);
    if (scene) header();
    /* A message this screen showed by itself a moment ago, from the same touch, is not started again. */
    if (s.flashes != S.flashes && s.flashAge < 150 &&
        (std::strcmp(lv_label_get_text(U.mid_b), s.flash) || std::strcmp(lv_label_get_text(U.mid_s), s.sub) || now() - S.flash_at > 600))
        flash(s.flash, s.sub);
    S.flashes = s.flashes;
    if (hand) status();
    U.st_ms = 1;
}

void cp_drift_show_frame(const ScreenFrame& f)
{
    LOCKED;
    if (!U.root) return;
    S.shown = true;
    S.freeze = f.freeze;
    for (int i = 0; i < f.n; i++) spark(f.spark[i].type, f.spark[i].x, f.spark[i].y);
    age(f.ms / 1000.f);
    S.vt = f.vt;
    S.level = f.level / 255.f;
    S.kick_a = f.kick / 255.f;
    for (int k = 0; k < kLayers; k++) S.L[k].vis = f.vis[k] / 255.f;
    S.rng = f.rng;
    paint(f.odd);
    if (f.status) status();   // when the CrossPad does: its clock's digits and chord turn over together
}
