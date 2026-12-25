# Syncutor SY-16

A synthetic percussion instrument plugin for the MPC Live.

**16 independent voices, one per pad**, with a skin designed for the touchscreen, the Q-Links and the Novation Launch Control 3 controllers.

![Selector](docs/screenshots/0_selector.png)

![Voice](docs/screenshots/1_voice.png)

![Macros](docs/screenshots/2_macros.png)

![Chromatic layering](docs/screenshots/3_chromatic.png)

![Mixer](docs/screenshots/4_mixer.png)

![FX](docs/screenshots/5_effects.png)

![Presets](docs/screenshots/6_presets.png)

*All images in `docs/screenshots` are real screenshots from an MPC Live running version 2.3.x.*

## Features (version 2.3.2)

Tested on first generation, consuming about 40% of CPU with near full poliphony & plenty of macro and internal modulations, chromatic layering and FX, everything automatized. working flawless.

- **16 independent voices**, one per pad (base note 36 by default), each with:
  - **12 oscillator modes (A-L)**: sine, FM, two sines, two oscillators, pulse FM, noise, phase modulation with feedback, ring modulation to AM, hard sync, wavefolder, 6-oscillator metal and Karplus-Strong string (block diagrams in `docs/oscillators`).
  - Pitch sweep, tune, fine tune, decay and a final low-pass "width" filter.
  - LFO with **tempo sync from 8/1 to 1/32**, sample & hold with delay and fade-in, two choke groups.
  - Random button, level, pan, mute, solo, and sends to delay and reverb.
  - **Polyphony**: 5 overlapping hits per voice (80 slots, at most 40 sounding at once).
- **Tabs**: SELECTOR - VOICE - MACROS - CHROMATIC LAYERING - MIX - EFFECTS - PRESETS.
- **SELECTOR**: 16 square pads with note names and level meters, **AUTOSELECT**, copy/paste of voices, eight **SOUNDSTARTER** buttons (kick, snare, clap, open hat, closed hat, tom, ride, laser) and a RANDOM button.
- **MACROS**: 4 macros per voice; each moves every parameter whose MIN / MAX / OFFSET range is active. Q-Links and MIDI learn can drive them.
- **CHROMATIC LAYERING**: banks B-F above the 16 pads turn the voices into a layered keyboard instrument. Per bank and voice: **STACK** on/off, **ROOT NOTE**, **VELOCITY** (0-130 %, magnet at 100 %) and **SUSTAIN** (the note holds while the key is down, DECAY becomes the release). Per-pad flashes show where notes arrive.
- **MIX**: 16 channels with meters, mute/solo and touch bars for pan, delay and reverb.
- **EFFECTS**: ping-pong delay with tempo sync, reverb, a six-type filter (including comb), compressor and limiter, and a glitch section: **TStretch** (time-stretch, granular, rhythmic gater), **Shuffler** (buffer-break and grid-locked mangler) and **SRReduce** (with mid/side widening). DAMP knobs are resonant low-pass / high-pass filters.
- **PRESETS**: 20 General MIDI factory kits, 24 user slots (shared between projects; they also store macros and chromatic settings), **morphing** between kits and MIDI Program Change.
- **Launch Control XL 3** (`extras/`): four custom-mode memories (`SYNCUTOR_MIX_1-8`, `SYNCUTOR_MIX_9-16`, `SYNCUTOR_MACROS_1-8`, `SYNCUTOR_MACROS_9-16`, ; MIDI channels 16, 15, 13 and 14),  **Launch Control 3** (`extras/`) (`SYNCUTOR_FX`,; MIDI channel 12) and `DUCKTILAR MODE - SYNCUTOR LCXL3 LC3.xpj`, an MPC project with the 210 matching MIDI-learn assignments. Send the `.syx` files to the controllers with Novation Components.

## Documentation

- [User manual 2.3.2 (English)](docs/Syncutor_SY-16_Manual_v2.3.2_EN.pdf)
- [Manual de usuario 2.3.2 (Español)](docs/Syncutor_SY-16_Manual_v2.3.2.pdf)
- [Release notes (Spanish)](docs/NOTES_ES.txt)

## Install

From the open-mpc catalog: use the Plugin Manager on the MPC and install *Syncutor SY-16*. Or build it yourself:

1. Copy this folder to `plugins/SyncutorSY-16` inside the MPC plugin SDK.
2. Build it: `python tools/build.py plugins/SyncutorSY-16`
3. Copy the resulting plugin folder to the MPC (on OS 3.10.1 it must be named `DUCKTILAR - VST - Syncutor SY-16`). Remove any previous version first, and test in a new project.

If the interface shows cut-off image strips, copy the PNG files from `alt_horizontal/` over those in `skins/`.
`check_qlinks.py` checks that `skins/Q-Links.json` matches the plugin's parameter layout (it must print `OK`).

## Status

Version 2.3.2, tested on an MPC Live gen. 1 (OS 3.10.1). Bug reports are welcome as issues.

## Compatibility

Every release only appends parameters at the end of the list, so projects saved with 2.0 and later still load. User presets saved with 2.1 / 2.1.2 still load (without macros or chromatic data). Builds before 2.0 are not compatible.

## License

MIT. See [LICENSE](LICENSE). Copyright (c) 2026 DUCKTILAR.
