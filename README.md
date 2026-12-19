# Syncutor SY-16

A synthetic percussion instrument plugin for the MPC Live (first generation): **16 independent voices, one per pad**, with a skin designed for the touchscreen, the Q-Links and the Novation Launch Control XL 3.

![Voice page](docs/screenshots/1_voice.png)
![Selector page](docs/screenshots/6_selector.png)
![Mixer page](docs/screenshots/2_mixer.png)
![FX page](docs/screenshots/3_fx.png)
![Macros page](docs/screenshots/5_macros.png)
![Presets page](docs/screenshots/4_presets.png)


*The images in `docs/screenshots` are renders made from the skin files, not photos of a device.*

## Features (version 2.1)

- **16 independent voices**, one per pad (base note 36 by default), each with:
  - **12 oscillator modes (A-L)**: sine, FM, two sines, two oscillators, pulse FM, noise, phase modulation with feedback, ring modulation to AM, hard sync, wavefolder, 6-oscillator metal and Karplus-Strong string. Every mode has a block diagram, waveform and spectrum in the manual (`docs/oscillators`).
  - Pitch sweep, tune, fine tune, decay and a final low-pass "width" filter.
  - LFO (Off, Tri, Square, Sine, SawUp, SawDn, Noise) with **tempo sync from 8/1 to 1/32**, sample & hold with delay and fade-in, and two choke groups.
  - Random button, level, pan, mute, solo, and sends to delay and reverb.
- **SELECTOR page**: 16 square pads laid out like the MPC, each with its note and a level meter; **AUTOSELECT** selects the voice of the pad you play. A single **VOICE page** edits the selected voice.
- **MACROS page**: 4 macros for each voice and for the FX. Every macro moves all the parameters whose MIN / MAX / OFFSET range is active; the Q-Links drive the 4 macros of the selected destination.
- **Mixer page** with 16 channels, meters, mute/solo and large touch bars for pan, delay and reverb. The whole mixer and the macros can be MIDI-learned.
- **Master effects**: ping-pong delay with tempo sync, reverb, a six-type filter (including comb), glitch (**TStretch**, **Shuffler**, **SRReduce**), compressor and limiter.
- **Presets**: 20 General MIDI factory kits (hip-hop, trip-hop, lo-fi, dub, techno, minimal, trance, glitch, experimental), 24 user slots stored in `UserPresets/user_01.syk` ... `user_24.syk` inside the plugin folder (shared between projects), **morphing** between kits and MIDI Program Change.
- **Launch Control XL 3** (`extras/`): four custom-mode templates for Novation Components (`SYNCUTOR_MIX_1-8.syx`, `SYNCUTOR_MIX_9-16.syx`, `SYNCUTOR_MACROS_1-8.syx`, `SYNCUTOR_MACROS_9-16.syx`; MIDI channels 16, 15, 13 and 14) and `DUCKTILAR_MODE_-_SYNCUTOR_LCXL3.xpj`, an MPC project holding the matching MIDI-learn assignments. Send the `.syx` files to the controller with Novation Components; the `.xpj` needs the [LCXL3 script](https://github.com/fuzboxz/mpc-launchcontrolxl-mk3/) installed on the MPC.

## Documentation

- [User manual (English)](docs/Syncutor_SY-16_Manual_v2.1_EN.pdf)
- [Manual de usuario (Español)](docs/Syncutor_SY-16_Manual_v2.1.pdf)
- [Release notes (Spanish)](docs/NOTES_ES.txt)

## Install

From the open-mpc catalog: use the Plugin Manager on the MPC and install *Syncutor SY-16*. Or build it yourself:

1. Copy this folder to `plugins/SyncutorSY-16` inside the MPC plugin SDK.
2. Build it: `python tools/build.py plugins/SyncutorSY-16`
3. Copy the resulting plugin folder to the MPC (on OS 3.10.1 it must be named `DUCKTILAR - VST - Syncutor SY-16`). Remove any previous version first, and test in a new project.

If the interface shows cut-off image strips, copy the PNG files from `alt_horizontal/` over those in `skins/`.
`check_qlinks.py` checks that `skins/Q-Links.json` matches the plugin's parameter layout (it must print `OK`).

## Status

Version 2.1.0, tested on an MPC Live gen. 1 (OS 3.10.1). CPU use is roughly 8-14 %. Bug reports are welcome as issues.

## Compatibility

2.1 only appends parameters at the end of the list, so projects saved with 2.0 still load. Builds before 2.0 are not compatible.

## License

MIT. See [LICENSE](LICENSE). Copyright (c) 2026 DUCKTILAR.
