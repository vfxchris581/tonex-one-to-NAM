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
| TONEX ONE+ hardware | **Identified on the owner's unit:** NXP i.MX RT106x, HAB open, mask-ROM USB recovery (footswitch at power-up), Winbond W25Q128JV 16 MB QSPI on the secondary FlexSPI pins. Stock firmware unsigned, plaintext. |
| NAM on the pedal | A2-Lite fits (~32 % CPU, estimate from published M7 benchmarks). A2-Full and classic NAM do not. |
| NAM feasibility prototype | **Run: 7/7 A2-Lite captures pass** in the desktop and Cortex-M7 (C path) engines, ESR ≤ 2e-11 vs the reference model (`docs/02`). Cycle count on the real RT1061 still to measure. |
| Firmware backup | `tools/tonex_flash.py backup` / `verify` - read-only, resumable, chip-ID bound, SHA-256. **Full 16 MB backup taken and independently verified on the owner's ONE+.** |
| Firmware restore | `restore` / `write-test` with a separate writer (read, WREN, 4 KB erase, page program only; armed by the host; sector-verified; boot header last). **Proven on the owner's ONE+**: window restore and write-test passed (2026-12-12). |
| Custom firmware install | Not started. |
| Desktop app, TONE3000 browser, installers | Not started. |

Nothing in this repo claims a pedal has been flashed, backed up or restored.

## Layout

```
docs/                research, DSP feasibility, safety rules, roadmap
hardware/            per-pedal hardware configurations (ONE, ONE+)
prototype/           NAM DSP feasibility harness
third_party/         TONE3000 embedded NAM A2 engines (MIT)
```

## Pedal tools (read-only)

Pedal in recovery mode (hold the footswitch while plugging in USB), NXP spsdk installed in `~/nxp-tools`:

```sh
~/nxp-tools/bin/python tools/tonex_flash.py identify
~/nxp-tools/bin/python tools/tonex_flash.py backup      # 16 MB, resumable, ~10-20 min
~/nxp-tools/bin/python tools/tonex_flash.py verify      # re-reads the flash, compares with the backup
~/nxp-tools/bin/python tools/tonex_flash.py write-test  # writer dry run, then write + restore one blank sector
~/nxp-tools/bin/python tools/tonex_flash.py restore --dry-run   # full compare + unarmed writer; writes nothing
~/nxp-tools/bin/python tools/tonex_flash.py restore     # write a verified backup of THIS pedal back
```

Tests (simulator, no pedal needed): `python3 tools/test_tonex_flash.py`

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
