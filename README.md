# Drift

An ambient machine for the CrossPad that plays itself; you only steer it.
The one app of the **drift** firmware kit.

- **Pads 13-16 — the chord:** a five-voice chord that morphs every few seconds,
  each voice gliding to the nearest tone of the next chord. Warm pad, strings,
  noise through resonators tuned to the chord, sub.
- **Pads 9-12 — melodies:** bells, Rhodes, pluck, kalimba, sparse notes in key.
- **Pads 5-8 — textures:** vinyl, rain, sea, and Seed (grains of 3 s of the mics).
- **Pads 1-4 — pulse:** soft kick, shaker, clicks, a slow heartbeat.

A pad toggles its layer with a slow fade; the velocity sets its level. Drag on
the screen: X = brightness, Y = space. Encoder: turn = volume, click = next mood
(A minor, F lydian, D pentatonic, E "Japan", C "Cosmos"), hold = freeze, turn
while holding = drift speed. Soft keys: SCENE, EVOLVE, SLEEP (15/30/60 min, then
power off), SEED, REC (WAV to `/sdcard/crosspad/drift/`; a take the card cuts
short shows REC CUT and its length, a take past 4 GB goes on in the next file).
MAIN FW in the scene list goes back to the full firmware.

Everything is synthesised; no samples are needed.

```
idf.py -B build_v2 -DSDKCONFIG=sdkconfig.v2 -DCROSSPAD_FW_KIT=drift build
```

Host tests: `cmake -S tests -B tests/build && cmake --build tests/build && ctest --test-dir tests/build`

GPL-3.0-or-later.

## Changelog

- **0.1.2**: fix: REC reports a take the card cut short
- **0.1.1**: fix: a too-quiet MIC SEED take keeps the seed that was playing
- **0.1.0**: first version: an ambient machine that plays itself
