# 02 — NAM DSP feasibility

## CPU budget on the TONEX ONE

- 600 MHz ÷ 48,000 Hz = **12,500 CPU cycles per sample**.
- Everything (NAM, cab IR, effects, USB audio, UI) must fit in that.

## Measured cost of NAM on a Cortex-M7

From TONE3000 embedded's published benchmark (STM32H750, the same Cortex-M7
core, code in ITCM, weights in DTCM — the same placement the RT1061 allows):

| Model | Cycles / sample | Share of TONEX ONE budget | Fits? |
|---|---:|---:|---|
| NAM **A2-Lite**, 48-frame blocks | 4,059 | **~32 %** | **Yes** |
| NAM **A2-Lite**, 16-frame blocks | 4,403 | ~35 % | Yes |
| NAM **A2-Full** | 18,972 | ~152 % | **No** |
| NAM A1 "standard" WaveNet | not measured here | — | Not expected to fit |

OpenRig independently reports ~30 % CPU per A2-Lite block on the pedal itself,
which agrees with this estimate.

**Conclusion:** the TONEX ONE can run one A2-Lite capture with plenty of room
for a cab IR and effects, or two A2-Lite captures (amp + drive) with less room.
It cannot run A2-Full or classic standard NAM captures in real time.

Memory per A2-Lite instance: ~9 KB instance+weights (DTCM), ~100 KB state,
~12 KB code (ITCM), ~8 KB `.namb` file. Two instances fit in 384 KB DTCM.

## What "compatibility checking and conversion" has to mean

Most captures on TONE3000 are not A2-Lite. A neural network's weights cannot be
reshaped into a smaller architecture. Honest conversion is **re-training**:

1. On the desktop, play a standard NAM training signal through the *original*
   capture (full model, desktop engine).
2. Train an A2-Lite model on that input/output pair (distillation).
3. Measure ESR of the A2-Lite model against the original; show it to the user
   and refuse to transfer if it exceeds a threshold.
4. Package as `.namb` with CRC; the pedal checks CRC and shape before loading.

TONE3000 already offers A2-Lite versions for many tones through its API; those
are preferred over local conversion.

## Prototype in this repo

`prototype/nam-feasibility/` renders a synthetic guitar DI (velocity ladder,
palm-mute chugs, ringing chord, silence) through every bundled A2-Lite capture
with:

- the double-precision reference model (ground truth),
- the desktop SIMD engine (what the app will use for auditioning),
- the Cortex-M7 engine's portable C path (same math the pedal runs),

and reports error-to-signal ratio, peak error, per-note level deviation
(dynamics), attack-envelope deviation (transients) and block-size
independence. It writes WAVs for listening.

**Status: written, not yet run.** See README "Current status".

## Next DSP step (needs hardware or an emulator)

Cycle-accurate measurement on the RT1061 itself: build the M7 engine with
`-mcpu=cortex-m7 -mfpu=fpv5-d16 -O2`, run from ITCM, count `DWT_CYCCNT` per
block, and confirm < 40 % at 48 frames including the AK4619 I/O path.
