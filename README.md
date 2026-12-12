# TONEX ONE → NAM

Custom NAM operating system and desktop manager (macOS + Windows) for the
IK Multimedia TONEX ONE, with TONEX ONE+ support once its hardware is
identified.

> Independent project, not affiliated with IK Multimedia. Custom firmware voids
> your warranty and can brick a pedal. Read `docs/03-firmware-safety.md`.

## Current status (Phase 0 / 1)

| | Status |
|---|---|
| TONEX ONE hardware | Identified from public open-source firmware: NXP i.MX RT1061 @ 600 MHz, 16 MB QSPI flash, SDRAM, AK4619VN codec, mask-ROM USB recovery. **Not yet confirmed on our own unit.** |
| TONEX ONE+ hardware | **Unknown.** Read-only until identified. |
| NAM on the pedal | A2-Lite fits (~32 % CPU, estimate from published M7 benchmarks). A2-Full and classic NAM do not. |
| NAM feasibility prototype | **Run: 7/7 A2-Lite captures pass** in the desktop and Cortex-M7 (C path) engines, ESR ≤ 2e-11 vs the reference model (`docs/02`). Cycle count on the real RT1061 still to measure. |
| Firmware backup / install / restore | Not started. No flash writes exist in this repo. |
| Desktop app, TONE3000 browser, installers | Not started. |

Nothing in this repo claims a pedal has been flashed, backed up or restored.

## Layout

```
docs/                research, DSP feasibility, safety rules, roadmap
hardware/            per-pedal hardware configurations (ONE, ONE+)
prototype/           NAM DSP feasibility harness
third_party/         TONE3000 embedded NAM A2 engines (MIT)
```

## Run the feasibility prototype

```sh
sh prototype/nam-feasibility/build_and_run.sh
```

Needs a C11 compiler. Prints a PASS/FAIL table per capture and writes
`di.wav`, `reference.wav` and engine outputs to `prototype/nam-feasibility/build/audio`.

## Credits

- Neural Amp Modeler — Steven Atkinson (MIT)
- TONE3000 embedded NAM A2 engines — TONE3000 (MIT), `third_party/t3k-embedded`
- Hardware facts — OpenRig for ToneX One (MIT), askit.fun
