# Syncutor SY-16

A synthetic percussion instrument plugin for the MPC Live (first generation): **16 independent voices, one per pad**, with a skin designed for the touchscreen, the Q-Links and the Novation Launch Control XL 3.

![Selector](docs/screenshots/0_selector.png)

![Voice](docs/screenshots/1_voice.png)

![Macros](docs/screenshots/2_macros.png)

![Chromatic Layering](docs/screenshots/3_chromatic.png)

![Mixer](docs/screenshots/4_mixer.png)

![FX](docs/screenshots/5_effects.png)

![Presets](docs/screenshots/6_presets.png)

## Features (version 2.4.0)

- **16 independent voices**, one per pad (base note 36 by default), each with:
  - **12 oscillator modes (A-L)**: sine, FM, two sines, two oscillators, pulse FM, noise, phase modulation with feedback, ring modulation to AM, hard sync, wavefolder, 6-oscillator metal and Karplus-Strong string (block diagrams in `docs/oscillators`).
  - Pitch sweep, tune, fine tune, decay and a final low-pass "width" filter.
  - LFO with **tempo sync from 1/1. to 1/128T**, sample & hold with delay and fade-in, two choke groups.
  - Random button, level, pan, mute, solo, and sends to delay and reverb.
  - **Polyphony**: 5 overlapping hits per voice (80 slots, at most 40 sounding at once).
- **Tabs**: SELECTOR - VOICE - MACROS - CHROMATIC LAYERING - MIX - FX - PRESETS.
- **Dynamic range** (new in 2.4): the voice faders are clean up to about 90 % and only the top of the travel saturates; factory kits were recalibrated with extra headroom.
- **PRESETS**: **20 factory kits** (10 genres: Hip-Hop, Electro, Lo-Fi, DnB, Dub, House, Tech, Minimal, Industrial, Glitch; 10 categories: Bass, Leads, Bells, Stabs, Bleeps, Zaps, Laser, Strings, Boings, Plucks; every genre with three toms and unique sounds; the category kits come with one scale per chromatic bank and layers at 15-50 % velocity) and **96 user presets in 4 banks (A-D)** shared between projects, with **morphing**, **PREV / NEXT** buttons and Program Change (0-19 factory, 20-115 user). The host preset list shows all 116.
- **Preset control**: PREV / NEXT, the `prog_in` parameter, configurable CCs (`cc_prev`, `cc_next`, `cc_prog`, default 116 / 117 / 118) and Program Change events in List Edit. Note that the MPC consumes Program Changes from controllers itself; use the CCs on the track's channel.
- **MACROS**: 4 per voice, defaults ready to use (M1 = sweep range + LFO depth, M2 = sweep speed, M3 = LFO speed, M4 = decay). After loading a preset each macro starts from the voice's own values.
- **CHROMATIC LAYERING**: banks B-F above the 16 pads turn the voices into a layered keyboard instrument, with STACK, ROOT NOTE, VELOCITY (0-130 %), SUSTAIN and glide per bank and voice. New in 2.4: a **SCALE** fader (10 modes: chromatic, major, minor, blues, pentatonic, locrian, mixolydian, lydian, phrygian, dorian) makes the pads walk through the degrees of the scale, so every pad plays an in-key note and none repeats.
- **MIX**: 16 channels with meters, mute/solo and touch bars for pan, delay and reverb.
- **FX**: horizontal faders for the ping-pong delay with tempo sync, reverb, six-type filter (including comb) and glitch: **TStretch** (time-stretch, tempo-synced granular, rhythmic gater), **Shuffler** (buffer-break with long reverses and grid-locked mangler), **SRReduce** (with mid/side widening) and the compressor / limiter.
- **Launch Control** (`extras/`): five custom-mode memories (`SYNCUTOR_MIX_1-8`, `SYNCUTOR_MIX_9-16`, `SYNCUTOR_MACROS_1-8`, `SYNCUTOR_MACROS_9-16`, `SYNCUTOR_FX`) (the first four for the Launch Control XL 3, `SYNCUTOR_FX` for the Launch Control 3, not XL) and `DUCKTILAR_MODE_-_SYNCUTOR_LCXL3_LC3.xpj`, an MPC project with the MIDI-learn assignments and the default macros. Send each `.syx` file to its controller with Novation Components.

## Documentation

- [User manual 2.4.0 (English)](docs/Syncutor_SY-16_Manual_v2.4.0_EN.pdf)
- [Manual de usuario 2.4.0 (Español)](docs/Syncutor_SY-16_Manual_v2.4.0.pdf)

## Install

From the open-mpc catalog: use the Plugin Manager on the MPC and install *Syncutor SY-16*. Or build it yourself:

1. Copy this folder to `plugins/SyncutorSY-16` inside the MPC plugin SDK.
2. Build it: `python tools/build.py plugins/SyncutorSY-16`
3. Copy the resulting plugin folder to the MPC (on OS 3.10.1 it must be named `DUCKTILAR - VST - Syncutor SY-16`). Remove any previous version first, and test in a new project.

## Compatibility

Every release only appends parameters at the end of the list, so projects saved with 2.0 and later still load (projects from 2.3 get the new default macros). User presets from earlier versions still load, but may sound up to about 5 dB quieter because of the new fader curve. Builds before 2.0 are not compatible.

## Status

Version 2.4.0. Bug reports are welcome as issues.

## License

MIT. See [LICENSE](LICENSE). Copyright (c) 2026 DUCKTILAR.
