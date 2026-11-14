// SPDX-License-Identifier: GPL-3.0-or-later
//
// What Drift plays, shared by the engine (which plays it) and the screen
// (which names it): the sixteen layers, the moods (a key and a scale), the
// scenes and the chords the drones morph through.
#pragma once

#include <cstdint>

namespace drift {

constexpr int kLayers = 16;
constexpr int kMoods = 5;
constexpr int kScenes = 4;

enum class Family : uint8_t { Drone, Melody, Texture, Pulse };

/// Layer index = pad number - 1 (pad 1 bottom left): the bottom row pulses,
/// then textures, melodies, and the drones on top.
enum Layer : uint8_t {
    Kick, Shaker, Clicks, Heart,
    Vinyl, Rain, Sea, Seed,
    Bells, Rhodes, Pluck, Kalimba,
    Warm, Strings, Noise, Sub,
};

struct LayerDef { const char* name; Family family; };
constexpr LayerDef kLayerDefs[kLayers] = {
    {"Soft kick", Family::Pulse}, {"Shaker", Family::Pulse}, {"Clicks", Family::Pulse}, {"Heart", Family::Pulse},
    {"Vinyl", Family::Texture}, {"Rain", Family::Texture}, {"Sea", Family::Texture}, {"Seed", Family::Texture},
    {"Bells", Family::Melody}, {"Rhodes", Family::Melody}, {"Pluck", Family::Melody}, {"Kalimba", Family::Melody},
    {"Warm", Family::Drone}, {"Strings", Family::Drone}, {"Noise", Family::Drone}, {"Sub", Family::Drone},
};

struct Mood { const char* name; const char* key; uint8_t root; uint8_t n; uint8_t steps[7]; };
constexpr Mood kMoodDefs[kMoods] = {
    {"Minor", "A", 45, 7, {0, 2, 3, 5, 7, 8, 10}},
    {"Lydian", "F", 41, 7, {0, 2, 4, 6, 7, 9, 11}},
    {"Pentatonic", "D", 50, 5, {0, 2, 4, 7, 9}},
    {"Japan", "E", 52, 5, {0, 1, 5, 7, 8}},
    {"Cosmos", "C", 48, 6, {0, 2, 4, 6, 8, 10}},
};

constexpr uint16_t pads(int a, int b = 0, int c = 0, int d = 0, int e = 0)
{
    return (uint16_t)((a ? 1u << (a - 1) : 0) | (b ? 1u << (b - 1) : 0) | (c ? 1u << (c - 1) : 0) |
                      (d ? 1u << (d - 1) : 0) | (e ? 1u << (e - 1) : 0));
}

struct Scene { const char* name; uint8_t mood; uint32_t bg, bg2, a, b; uint16_t pads; };
constexpr Scene kSceneDefs[kScenes] = {
    {"Rain in Tokyo", 3, 0x0A0F18, 0x1A1A2E, 0xFF6FA8, 0x4EA6D3, pads(13, 10, 6, 5, 3)},
    {"Deep Space", 4, 0x04050A, 0x120D24, 0xA77BF0, 0xE8EAED, pads(16, 15, 9, 4)},
    {"Forest Morning", 2, 0x0B130D, 0x1C2A1C, 0xC6FF47, 0xFFC857, pads(14, 12, 7, 2)},
    {"Late Night Lo-Fi", 0, 0x120D0B, 0x261A14, 0xFFC857, 0xFF8A5C, pads(13, 10, 5, 1, 2)},
};

/// The chords the drones morph through: a root on a scale degree, stacked
/// in thirds of the scale. Each new chord is picked from the roots below
/// (never the one playing) and every voice glides to the nearest tone of it.
constexpr int kChordRoots = 6;
constexpr int8_t kChordRoot[kChordRoots] = {0, 5, 3, 4, 1, 2};
constexpr const char* kChordRootName[7] = {"I", "II", "III", "IV", "V", "VI", "VII"};
/// The voicings: scale degrees above the root (a seventh and a ninth, or
/// an add9 with the octave).
constexpr int8_t kStack[2][5] = {{0, 2, 4, 6, 8}, {0, 2, 4, 7, 8}};
constexpr int kChordVoices = 5;

/// The chance a melody layer plays on a sixteenth.
constexpr float kMelodyChance[4] = {0.05f, 0.07f, 0.11f, 0.09f};

/// The pulse's tempo at DRIFT 1x.
constexpr float kPulseBpm = 62.0f;

/// Scale degree @p d (any integer, octaves wrap) in @p mood at octave @p oct
/// above the mood's root, as a MIDI note.
inline uint8_t degreeNote(int mood, int d, int oct)
{
    const Mood& m = kMoodDefs[mood];
    const int l = m.n;
    const int o = d >= 0 ? d / l : -((l - 1 - d) / l);
    int v = m.root + 12 * (oct + o) + m.steps[((d % l) + l) % l];
    return (uint8_t)(v < 0 ? 0 : v > 127 ? 127 : v);
}

} // namespace drift
