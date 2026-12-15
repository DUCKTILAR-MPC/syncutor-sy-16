# Syncutor SY-16

A synthetic percussion instrument plugin for the MPC Live (probed on Gen1): **16 independent voices, one per pad**, with a skin designed for the touchscreen and the Q-Links.

![Voice page](docs/1_voice.png)
![Mixer page](docs/2_mixer.png)
![FX page](docs/3_fx.png)
![Presets page](docs/4_presets.png)

## Features

- **16 independent voices**, one per pad (base note 36 by default), each with:
  - **12 oscillator modes (A-L)**: six classic percussion modes, FM with feedback, ring modulation to AM, hard sync, wavefolder, 6-oscillator metal and Karplus-Strong string.
  - Pitch sweep (speed, range and direction), tune, fine tune, decay and a final low-pass "width" filter.
  - LFO (Off, Tri, Square, Sine, SawUp, SawDn, Noise) with **tempo sync from 8/1 to 1/32** including triplets and dotted values.
  - Sample & hold with an adjustable delay (0-1400 ms) and fade-in.
  - Random button, level, pan, mute, solo, and sends to delay and reverb.
- **Mixer page** with 16 channels, meters, mute/solo and large touch bars for pan, delay and reverb.
- **Master effects**:
  - Ping-pong delay with tempo sync, feedback and bipolar damp (low-pass / high-pass in the feedback loop).
  - Reverb with time, size, damp and early/tail balance.
  - Filter with six types (LP24, LP12, Notch, HP12, HP24, Comb), resonance and saturation.
  - Glitch: **TStretch** (time-stretch with stutter), **Shuffler** (with reverse) and **SRReduce** (sample-rate reducer with rhythmic gate).
  - Compressor and output limiter.
- **Presets**: 30 factory kits and 16 user slots. User kits are also written to files (`UserPresets/user_01.syk` ... `user_16.syk`) so they are shared between projects.

## Documentation

- [User manual (English)](docs/Syncutor_SY-16_Manual_v2.0_EN.pdf)
- [Manual de usuario (Español)](docs/Syncutor_SY-16_Manual_v2.0.pdf)
- [Release notes and layout notes (Spanish)](docs/NOTES_ES.txt)

## Build

This plugin uses the MPC plugin SDK.

1. Copy this folder to `plugins/SyncutorSY-16` inside the SDK.
2. Build it: `python tools/build.py plugins/SyncutorSY-16`
3. Copy the resulting plugin folder to the MPC. Remove any previous version of the plugin first, and test in a new project.

If the interface shows cut-off image strips, copy the PNG files from `alt_horizontal/` over those in `skins/`.
`check_qlinks.py` checks that `skins/Q-Links.json` matches the plugin's parameter layout (it must print `OK`).

## Status

Version 2.0.0. The audio engine was verified with an offline test harness. TTested on an MPC Live gen. 1, MPC OS 3.10.1 (13 Dec 2026): loads and plays; CPU about 40% at full polyphony and 18% idle, single plugin in the project, and has not been optimised. 

User kits are also written as files inside the plugin's own folder (UserPresets/user_01.syk ... user_16.syk), so they are shared between projects. The plugin does not write anywhere outside its own folder.

## Compatibility note

Version 2.0 uses a different parameter layout from earlier internal builds. Projects saved with those builds are not compatible.

## License

MIT. See [LICENSE](LICENSE). Copyright (c) 2026 DUCKTILAR.
