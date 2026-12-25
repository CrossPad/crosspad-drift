// SPDX-License-Identifier: GPL-3.0-or-later
//
// Drift's screen: 320 x 240 whole (no top bar). A slow visual over the whole
// screen that is also the XY surface (X = brightness, Y = space), the scene
// and mood on top, a status line, five soft keys (SCENE, EVOLVE, SLEEP,
// SEED, REC) that fade after 5 s untouched. The screen decides what plays
// (scenes, moods, the progression EVOLVE walks, the sleep timer) and says
// so through cp_drift_audio_t; the engine's generator plays it and sends
// back what it played for the visual (cp_drift_event()).
//
// Threads: everything here runs on the LVGL thread except cp_drift_pad()
// (the pads' task) and cp_drift_pad_color(); those touch the state only,
// under a lock, and leave the screen work to cp_drift_tick().
#pragma once

#include "lvgl.h"

#include "DriftFeed.hpp"

#include <cstdint>

struct cp_drift_audio_t {
    /// Layer on at level 0..1 (fades in 3 s) or off (out 4.5 s).
    void (*layer)(int layer, bool on, float level, void* user);
    /// Key/scale; the chord glides into it over glide_ms.
    void (*mood)(int mood, uint32_t glide_ms, void* user);
    /// EVOLVE: the chord morphs on its own (on) or holds (off).
    void (*morph)(bool on, void* user);
    /// The volume 0..1.
    void (*volume)(float v, void* user);
    void (*drift)(float x, void* user);
    void (*space)(float bright, float space, bool freeze, void* user);
    void (*master)(float gain, uint32_t ms, void* user);
    void (*seed_start)(void* user);
    void (*rec)(bool on, void* user);
    void (*power_off)(void* user);
    /// MAIN FW: back to the full firmware.
    void (*exit)(void* user);
    /// Something worth keeping changed (scene, mood, layers, X/Y, ...).
    void (*changed)(void* user);
    /// A frame of the visual was drawn; only while cp_drift_want_frames().
    void (*frame)(const drift::ScreenFrame& f, void* user);
    void* user;
};

/// What is kept across boots.
struct cp_drift_state_t {
    int scene;
    int mood;
    float drift;
    float bright;
    float space;
    float volume;
    bool evolve;
    uint16_t on;           ///< a bit per layer
    uint8_t level[16];     ///< 0..100
    bool saved;            ///< false: never saved, start on scene 1
};

lv_obj_t* cp_drift_create(lv_obj_t* parent);
/// The screen is gone (destroy): drop every object pointer.
void cp_drift_forget(void);
void cp_drift_set_audio(const cp_drift_audio_t* a);
void cp_drift_get_state(cp_drift_state_t* s);
/// Before cp_drift_create().
void cp_drift_set_state(const cp_drift_state_t* s);

/// LVGL thread, every app tick: pad presses that waited for the screen.
void cp_drift_tick(void);
/// A pad pressed (the pads' task): toggles its layer, velocity = level.
void cp_drift_pad(int idx, uint8_t velocity);
/// 0xRRGGBB, the breathing applied; 0 = off. Any thread.
uint32_t cp_drift_pad_color(int idx);

/// A turn: the volume; turned while the switch is held: the drift speed.
void cp_drift_encoder(int delta);
/// The encoder's switch: a click = the next mood, held = FREEZE.
void cp_drift_cap_touch(bool down);
/// The power button's click; true = consumed.
bool cp_drift_back(void);

/// What the engine played: 0 note, 1 kick, 2 heart, 3 grain (drift::Event).
void cp_drift_event(int type, int layer, uint8_t midi);
/// The output's level 0..1 for the visual.
void cp_drift_set_level(float rms);
/// The chord playing: its root's scale degree 0..6 and voicing (kStack).
void cp_drift_set_chord(int root, int stack);
/// MIC SEED finished: @p ok = the take was planted; @p from_mic = the Seed
/// layer reads a mic take (a refused retake keeps the one before).
void cp_drift_seed_done(bool ok, bool from_mic);
bool cp_drift_recording(void);
/// The REC key's state after a failed start (no card).
void cp_drift_rec_failed(void);
/// The take's file is closed. @p saved: it was stopped and is whole (the
/// screen says Saved only now); false: a write was refused mid-take (card
/// full or pulled) and it ends there, @p seconds long -- REC goes off and
/// the screen keeps saying so until REC is pressed again.
void cp_drift_rec_ended(bool saved, uint32_t seconds);

/* For a computer that shows this CrossPad. */
/// A computer follows: hand each frame of the visual to cp_drift_audio_t::frame.
void cp_drift_want_frames(bool on);
void cp_drift_get_screen(drift::ScreenState& s);
/// This screen shows another CrossPad: it decides nothing and moves by that one's frames.
void cp_drift_set_shown(bool on);
/// That CrossPad's state, received at @p tick.
void cp_drift_show(const drift::ScreenState& s, uint32_t tick);
void cp_drift_show_frame(const drift::ScreenFrame& f);
