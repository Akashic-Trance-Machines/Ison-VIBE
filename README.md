# Ison for VIBE FM

**A drone choir to sing or play over, as a native Vibe:** voice A is a slow swarm of detuned wavetable oscillators,
voice B a choir sung through a vowel filter, its singers breathing each on their own. Sing or play the flute
through IN 1 / IN 2: it gets a shimmer reverb of its own, beside the drone.

![Ison on the VIBE's display](docs/img/vibe-play.png)

It is [Ison](https://github.com/Akashic-Trance-Machines/Ison) (also a Mac app, AU / VST3 / CLAP plugins and an
M-VAVE FM-1 firmware) built with the [VIBE FM SDK](https://github.com/Vibe-FM-SDK/vibe-fm-sdk): one `.wasm` that runs
in the [VIBE FM Playground](https://play.thefirmwarehub.com/), in the VIBE FM plugin in your DAW, and on the VIBE FM
hardware. The engine is the same C as everywhere else (`core/`, copied from the Ison repository); `ison/main.c` is
the VIBE around it.

## What the VIBE adds

| | |
|---|---|
| **The 480 × 320 screen** | the choir as you hear it: every singer a dot – across, where it stands in the stereo field; up, the note it sings; it fades as it runs out of breath and is a ring while it breathes in. The vowel bank's spectrum, the stereo field seen from above, the breaths over time, the LFOs and the chord sequence. |
| **The stage** | a 960 × 540 picture for the plugin and the Playground: the choir, the vowels and the field, big. |
| **IN 1 / IN 2** | a voice or a flute through a shimmer reverb of its own (GAIN, WET / DRY, DECAY, SHIMMER), beside the drone – not through it, and not switched off with it. Mono or as a stereo pair, LINE, MIC or HI-Z. |
| **The song position** | the chord sequencer follows the DAW (or a MIDI clock on the VIBE and in the browser): tempo, bar and loop. |
| **More memory** | up to 24 singers a chord tone – the FM-1 has room for 6. |
| **The pads** | pads 1–8 play the chord sequence from that step, pads 9–16 are eight sounds. |
| **The DAW** | 96 automatable parameters, an Editor in six tabs (GLOBAL, SWARM, CHOIR, LFO, SEQ, INPUT). |

![The stage](docs/img/vibe-stage.png)

## Playing it

It plays at once: a key (or a MIDI note) sets the key of the drone, PLAY / STOP switch it on and off. HOME shows what
every control does on the page you are on.

| Control | What it does |
|---|---|
| Keys, MIDI notes | the key of the drone (C … B); CC 1 the vowel mix |
| PLAY / STOP | the drone on / off · REC: the sequencer on / off |
| K1 – K6 | SOUND · VOWEL · LFO · IN · FX · SEQ (the same key again: the next tab) |
| Encoders 1 – 4 | the four values on the display (SHIFT: fine steps) |
| A | voice A or B (on SEQ: the step) |
| B | the sound – it moves there over the glide time (on SEQ: the step's chord) |
| DATA | walks to any control on the display (FOCUS), ENTER presses or edits it |
| F1 – F6 | as captioned; ◀ ▶ the tabs |
| OCT − / + | both voices an octave down / up |
| Pads 1 – 8 / 9 – 16 | play the sequence from that step / eight sounds |
| Touch, mouse | the tabs, the A / B letters, the steps; a tap on an ON / OFF value switches it |

The pages:

- **ISON** (the playing page, RETURN): CHORD A, CHORD B, VOWEL MIX, REVERB over the choir, the vowels or the field.
- **SOUND**: PITCH, OSC, FILTER, SPACE of voice A or B.
- **VOWEL**: the choir's two vowels and the mix between them, its size and air, its breathing, and SINGERS (up to 24).
- **LFO**: three LFOs and ROUTES – any LFO moves any of 41 destinations.
- **IN**: F1 switches the input on (the browser asks for the microphone); GAIN, WET / DRY, DECAY, SHIMMER.

The input's way: IN 1 (+ IN 2) → GAIN → its own reverb (the same shimmer reverb as the drone's, a second one) →
wet / dry → beside the drone → the shared limiter → OUT. With the input on and WET / DRY below 100 you hear yourself
dry too: mind the microphone and the speakers.
- **FX**: REVERB (decay, shimmer, width), FIELD, TUNE (key, scale, A4, just intonation), GLOBAL (glide, motion, volume).
- **SEQ**: eight steps through the key's degrees (A the step, B its chord), TIME (tempo, beats a step, which voices
  follow); SYNC follows the song.

Sounds you store (SAVE, eight slots) live with the firmware: on the VIBE on its card, in the plugin inside the DAW
project, in the browser in its storage.

## Building it

```sh
sh tools/build.sh                  # -> dist/ison.wasm (the Playground) and dist/ison.zip (the VIBE FM plugin), then vibe-check
node tools/pictures.mjs            # the pictures in docs/img and the icon, made by the firmware itself
sh tools/sync-core.sh ../Ison      # the engine again from a checkout of the Ison repository
```

`tools/build.sh` fetches the VIBE FM SDK at a fixed commit into `.sdk/` and Zig 0.13.0 into `.zig/` (checksum checked)
if Zig is not on your PATH. It needs git, curl and Node.js (for `vibe-check`).

## Files

- `ison/main.c` – the VIBE layer: pages, controls, pads, the input, the song position, the pictures, the stage
- `ison/engine.c` – the engine, built without libm, libc or malloc
- `core/` – Ison's engine (`dronedsp.c`, `drone_presets.c`) and `fastmath.h` (from
  [fm1-base](https://github.com/charlesvestal/fm1-base) by Charles Vestal, MPL-2.0)
- `ison/firmware.json`, `ison/icon.png` – the Vibe's card and its tile

## Licence

[MPL-2.0](LICENSE), © 2026 Akashic Trance Machines. Built with the VIBE FM SDK (Apache-2.0); "VIBE FM" is a trademark
of its owner. `core/fastmath.h` © 2026 Charles Vestal, MPL-2.0.
