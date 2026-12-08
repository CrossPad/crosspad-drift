// SPDX-License-Identifier: GPL-3.0-or-later
//
// Drift: an ambient machine that plays itself; you only steer it. The one
// app of the drift firmware kit (no sampler, no song, no radio): the render
// is Drift's engine on the FX bus, out to the speakers and phones, the line
// out and USB.
//
// The pads toggle a layer from their own task, straight into the engine's
// atomics. The screen, the pad LEDs and the visual follow from timers; REC
// writes to the card from a thread of its own, never the LVGL thread.

#include <pthread.h>
#include <unistd.h>

#include <atomic>
#include <cstdio>
#include <memory>

#include <crosspad/app/AppRegistrar.hpp>
#include <crosspad/audio/IFxBus.hpp>
#include <crosspad/audio/WavWriter.hpp>
#include <crosspad/led/RgbColor.hpp>
#include <crosspad/pad/IPadLogicHandler.hpp>
#include <crosspad/pad/PadManager.hpp>
#include <crosspad/platform/IFileSystem.hpp>
#include <crosspad/platform/PlatformServices.hpp>
#include <crosspad/settings/IKeyValueStore.hpp>

#include "crosspad-gui/components/app_icon.h"
#include "crosspad-gui/components/power_gesture.h"
#include "crosspad-gui/fw/IFwViewService.h"
#include "crosspad-gui/platform/IGuiPlatform.h"
#include "crosspad-gui/widgets/gui_helpers.h"

#include "lvgl.h"

#include "DriftEngine.hpp"
#include "DriftUi.hpp"

namespace {

constexpr const char* kPadLogicName = "Drift";
constexpr const char* kNs = "drift";
constexpr uint32_t kTickMs = 30;
constexpr uint32_t kSaveAfterMs = 2000;        // settle before an NVS write
constexpr const char* kRecDir = "/sdcard/crosspad/drift";

drift::DriftEngine s_engine;     // lives as long as the firmware: the render may hold it a block after detach

crosspad::IFxBus* bus() { return crosspad::getPlatformServices().fxBus; }
crosspad::IKeyValueStore* store() { return crosspad::getPlatformServices().kvStore; }

/* ── The pads (their own task) ───────────────────────────────────────── */

class DriftPadLogic : public crosspad::IPadLogicHandler {
public:
    void onActivate(crosspad::PadManager&) override {}
    void onDeactivate(crosspad::PadManager& pm) override
    {
        for (uint8_t i = 0; i < 16; ++i) pm.setPadColor(i, crosspad::RgbColor(0, 0, 0));
    }
    void onPadPress(crosspad::PadManager&, uint8_t pad, uint8_t velocity) override { cp_drift_pad(pad, velocity); }
    void onPadRelease(crosspad::PadManager&, uint8_t) override {}
    void onPadPressure(crosspad::PadManager&, uint8_t, uint8_t) override {}
};
std::shared_ptr<DriftPadLogic> s_padLogic;

/* ── Kept in NVS ─────────────────────────────────────────────────────── */

uint32_t s_dirtyAt = 0;
bool s_dirty = false;

void save()
{
    crosspad::IKeyValueStore* kv = store();
    if (!kv) return;
    cp_drift_state_t st;
    cp_drift_get_state(&st);
    kv->saveU8(kNs, "scene", (uint8_t)st.scene);
    kv->saveU8(kNs, "mood", (uint8_t)st.mood);
    kv->saveU8(kNs, "drift", (uint8_t)(st.drift * 4.0f + 0.5f));
    kv->saveU8(kNs, "bright", (uint8_t)(st.bright * 100.0f + 0.5f));
    kv->saveU8(kNs, "space", (uint8_t)(st.space * 100.0f + 0.5f));
    kv->saveU8(kNs, "vol", (uint8_t)(st.volume * 100.0f + 0.5f));
    kv->saveBool(kNs, "evolve", st.evolve);
    kv->saveU8(kNs, "on_lo", (uint8_t)(st.on & 0xFF));
    kv->saveU8(kNs, "on_hi", (uint8_t)(st.on >> 8));
    char key[8];
    for (int k = 0; k < 16; ++k) {
        std::snprintf(key, sizeof key, "v%d", k);
        kv->saveU8(kNs, key, st.level[k]);
    }
    kv->saveBool(kNs, "saved", true);
}

void restore()
{
    crosspad::IKeyValueStore* kv = store();
    if (!kv || !kv->readBool(kNs, "saved", false)) return;
    cp_drift_state_t st{};
    st.saved = true;
    st.scene = kv->readU8(kNs, "scene", 0);
    st.mood = kv->readU8(kNs, "mood", 3);
    st.drift = kv->readU8(kNs, "drift", 4) / 4.0f;
    st.bright = kv->readU8(kNs, "bright", 55) / 100.0f;
    st.space = kv->readU8(kNs, "space", 60) / 100.0f;
    st.volume = kv->readU8(kNs, "vol", 75) / 100.0f;
    st.evolve = kv->readBool(kNs, "evolve", true);
    st.on = (uint16_t)(kv->readU8(kNs, "on_lo", 0) | (kv->readU8(kNs, "on_hi", 0) << 8));
    char key[8];
    for (int k = 0; k < 16; ++k) {
        std::snprintf(key, sizeof key, "v%d", k);
        st.level[k] = kv->readU8(kNs, key, 75);
    }
    cp_drift_set_state(&st);
}

/* ── REC: a thread drains the engine's ring into a WAV on the card ───── */

enum class RecState : uint8_t { Idle, Running, Stopping, Failed };
std::atomic<RecState> s_rec{RecState::Idle};
uint32_t s_recRate = 44100;

void* recThread(void*)
{
    crosspad::IFileSystem* fs = crosspad::getPlatformServices().fileSystem;
    if (fs) {
        fs->makeDir("/sdcard/crosspad");
        fs->makeDir(kRecDir);
    }
    char path[64] = "";
    for (int i = 1; i < 1000; ++i) {
        std::snprintf(path, sizeof path, "%s/drift_%03d.wav", kRecDir, i);
        if (!fs || fs->stat(path, nullptr) == crosspad::FsStat::Missing) break;
    }
    crosspad::WavWriter wav;
    constexpr uint32_t kChunk = 2048;
    std::unique_ptr<int16_t[]> buf(new (std::nothrow) int16_t[kChunk * 2]);
    if (!buf || !wav.open(path, s_recRate, 2)) {
        s_engine.setRecording(false);
        s_rec.store(RecState::Failed);
        return nullptr;
    }
    for (;;) {
        const uint32_t got = s_engine.readRecording(buf.get(), kChunk);
        if (got) {
            if (!wav.write(buf.get(), got)) break;
            continue;
        }
        if (s_rec.load() == RecState::Stopping) break;
        usleep(20000);
    }
    wav.close();
    s_rec.store(RecState::Idle);
    return nullptr;
}

void recStart()
{
    if (s_rec.load() != RecState::Idle) {
        cp_drift_rec_failed();
        return;
    }
    s_recRate = s_engine.sampleRate() ? s_engine.sampleRate() : 44100;
    s_rec.store(RecState::Running);
    s_engine.setRecording(true);
    pthread_attr_t attr;
    pthread_attr_init(&attr);
    pthread_attr_setstacksize(&attr, 6144);           // stdio + FATFS
    pthread_attr_setdetachstate(&attr, PTHREAD_CREATE_DETACHED);
    pthread_t t;
    if (pthread_create(&t, &attr, recThread, nullptr) != 0) {
        s_engine.setRecording(false);
        s_rec.store(RecState::Idle);
        cp_drift_rec_failed();
    }
    pthread_attr_destroy(&attr);
}

void recStop()
{
    s_engine.setRecording(false);
    RecState r = RecState::Running;
    s_rec.compare_exchange_strong(r, RecState::Stopping);
}

/* ── The screen's wishes, to the engine ──────────────────────────────── */

bool s_seedListening = false;

void auLayer(int l, bool on, float v, void*) { s_engine.setLayer(l, on, v); }
void auMood(int mood, uint32_t glide, void*) { s_engine.setMood(mood, glide); }
void auMorph(bool on, void*) { s_engine.setMorph(on); }
void auVolume(float v, void*) { s_engine.setVolume(v); }
void auDrift(float x, void*) { s_engine.setDrift(x); }
void auSpace(float b, float s, bool freeze, void*)
{
    s_engine.setSpace(b, s);
    s_engine.setFreeze(freeze);
}
void auMaster(float g, uint32_t ms, void*) { s_engine.setMaster(g, ms); }
void auSeed(void*)
{
    /* The microphones go to the bus only while the seed listens. */
    if (crosspad::IFxBus* b = bus()) b->setSend(crosspad::FxSource::Mic, 1.0f);
    s_engine.clearSeedState();
    s_engine.startSeed();
    s_seedListening = true;
}
void auRec(bool on, void*) { on ? recStart() : recStop(); }
void auPowerOff(void*) { crosspad_gui::getGuiPlatform().sendPowerOff(); }
void auExit(void*)
{
    s_engine.setMaster(0.0f, 300);
    crosspad_gui::fwViewService().flowSwitchAndRestart(false);
}
void auChanged(void*)
{
    s_dirty = true;
    s_dirtyAt = lv_tick_get();
}

/* ── LVGL thread ─────────────────────────────────────────────────────── */

lv_timer_t* s_timer = nullptr;
lv_group_t* s_group = nullptr;
lv_group_t* s_prevGroup = nullptr;
lv_obj_t* s_input = nullptr;
uint32_t s_backToken = 0;
uint32_t s_padColor[16];

lv_indev_t* navEncoder() { return crosspad_gui::getGuiPlatform().getNavigationEncoder(); }

void paintPads()
{
    crosspad::PadManager& pm = crosspad::getPadManager();
    for (uint8_t i = 0; i < 16; ++i) {
        const uint32_t c = cp_drift_pad_color(i);
        if (c == s_padColor[i]) continue;
        s_padColor[i] = c;
        pm.setPadColor(i, crosspad::RgbColor((uint8_t)(c >> 16), (uint8_t)(c >> 8), (uint8_t)c));
    }
}

void tick(lv_timer_t*)
{
    drift::Event ev;
    while (s_engine.popEvent(ev)) cp_drift_event(ev.type, ev.layer, ev.midi);
    cp_drift_set_level(s_engine.level());
    cp_drift_set_chord(s_engine.chordRoot(), s_engine.chordStack());
    cp_drift_tick();

    if (s_seedListening) {
        const auto st = s_engine.seedState();
        if (st == drift::DriftEngine::SeedState::Planted || st == drift::DriftEngine::SeedState::TooQuiet) {
            s_seedListening = false;
            if (crosspad::IFxBus* b = bus()) b->setSend(crosspad::FxSource::Mic, 0.0f);
            s_engine.clearSeedState();
            cp_drift_seed_done(st == drift::DriftEngine::SeedState::Planted, s_engine.seedFromMic());
        }
    }
    if (s_rec.load() == RecState::Failed) {
        s_rec.store(RecState::Idle);
        cp_drift_rec_failed();
    }
    if (s_dirty && lv_tick_get() - s_dirtyAt > kSaveAfterMs) {
        s_dirty = false;
        save();
    }
    paintPads();
}

/* The encoder: a turn changes the mood; held, it freezes the moment and a
 * turn changes the drift speed. One object in edit mode, so a turn is a key
 * here rather than a move of focus. */
void onEncoder(lv_event_t* e)
{
    const lv_event_code_t c = lv_event_get_code(e);
    if (c == LV_EVENT_PRESSED) {
        cp_drift_cap_touch(true);
        return;
    }
    if (c == LV_EVENT_RELEASED || c == LV_EVENT_PRESS_LOST) {
        cp_drift_cap_touch(false);
        if (s_group) lv_group_set_editing(s_group, true);
        return;
    }
    if (c != LV_EVENT_KEY) return;
    const uint32_t k = lv_event_get_key(e);
    if (k != LV_KEY_LEFT && k != LV_KEY_RIGHT && k != LV_KEY_ENTER) return;
    lv_event_stop_processing(e);
    if (k != LV_KEY_ENTER) cp_drift_encoder(k == LV_KEY_RIGHT ? 1 : -1);
}

bool onPowerBack(void*) { return cp_drift_back(); }

lv_obj_t* lv_CreateDrift(lv_obj_t* parent, App* app)
{
    (void)app;
    restore();
    static const cp_drift_audio_t au = {auLayer, auMood,     auMorph, auVolume,  auDrift, auSpace, auMaster,
                                        auSeed,  auRec,      auPowerOff, auExit, auChanged, nullptr};
    cp_drift_set_audio(&au);

    if (crosspad::IFxBus* b = bus()) {
        for (int s = 0; s < (int)crosspad::FxSource::Count; ++s) b->setSend((crosspad::FxSource)s, 0.0f);
        for (int o = 0; o < (int)crosspad::FxOutput::Count; ++o) b->setReturn((crosspad::FxOutput)o, true);
        b->attach(&s_engine);
    }
    lv_obj_t* root = cp_drift_create(parent);

    s_input = lv_obj_create(root);
    lv_obj_remove_style_all(s_input);
    lv_obj_set_size(s_input, 1, 1);
    s_group = lv_group_create();
    lv_group_add_obj(s_group, s_input);
    lv_obj_add_event_cb(s_input, onEncoder, static_cast<lv_event_code_t>(LV_EVENT_KEY | LV_EVENT_PREPROCESS), nullptr);
    lv_obj_add_event_cb(s_input, onEncoder, LV_EVENT_PRESSED, nullptr);
    lv_obj_add_event_cb(s_input, onEncoder, LV_EVENT_RELEASED, nullptr);
    lv_obj_add_event_cb(s_input, onEncoder, LV_EVENT_PRESS_LOST, nullptr);
    if (lv_indev_t* nav = navEncoder()) {
        s_prevGroup = lv_indev_get_group(nav);
        lv_indev_set_group(nav, s_group);
    }
    lv_group_focus_obj(s_input);
    lv_group_set_editing(s_group, true);
    s_backToken = crosspad_gui::ui_back_push(onPowerBack, nullptr);

    if (!s_padLogic) {
        s_padLogic = std::make_shared<DriftPadLogic>();
        crosspad::getPadManager().registerPadLogic(kPadLogicName, s_padLogic);
    }
    for (auto& c : s_padColor) c = 0xFFFFFFFFu;
    s_timer = lv_timer_create(tick, kTickMs, nullptr);
    return root;
}

void lv_DestroyDrift(lv_obj_t* root)
{
    if (s_timer) {
        lv_timer_delete(s_timer);
        s_timer = nullptr;
    }
    if (cp_drift_recording()) recStop();
    if (s_dirty) {
        s_dirty = false;
        save();
    }
    if (crosspad::IFxBus* b = bus()) {
        b->setSend(crosspad::FxSource::Mic, 0.0f);
        b->detach();
    }
    s_seedListening = false;
    crosspad_gui::ui_back_remove(s_backToken);
    s_backToken = 0;
    if (lv_indev_t* nav = navEncoder()) lv_indev_restore_group(nav, s_prevGroup);
    if (s_group) {
        lv_group_delete(s_group);
        s_group = nullptr;
    }
    s_input = nullptr;
    cp_drift_forget();
    if (root) lv_obj_delete_async(root);
}

} // namespace

REGISTER_APP_PL(Drift, nullptr, crosspad_gui::resolveAppIcon("drift.png"), lv_CreateDrift, lv_DestroyDrift, nullptr,
                nullptr, nullptr, 0, kPadLogicName)
