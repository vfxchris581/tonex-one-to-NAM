#!/bin/sh
# Builds the feasibility harness twice (desktop SIMD engine, Cortex-M7 engine
# with its portable C kernels) and runs both over the bundled A2-Lite captures.
set -e
HERE=$(cd "$(dirname "$0")" && pwd)
T3K="$HERE/../../third_party/t3k-embedded"
OUT="$HERE/build"
mkdir -p "$OUT/audio"
CC=${CC:-cc}
COMMON="-O2 -ffast-math -std=c11 -D_POSIX_C_SOURCE=200809L -I$T3K/namb -I$T3K/reference"
REF_SRC="$T3K/namb/namb_reader.c $T3K/reference/a2_reference.c"

# Reference model must stay exact: build it without -ffast-math.
$CC -O2 -std=c11 -c "$T3K/reference/a2_reference.c" -I"$T3K/reference" -o "$OUT/a2_reference.o"
$CC -O2 -std=c11 -c "$T3K/namb/namb_reader.c" -I"$T3K/namb" -o "$OUT/namb_reader.o"

$CC $COMMON -DENGINE_NAME='"desktop-simd"' -I"$T3K/engines/simd/a2lite" \
    "$HERE/nam_feasibility.c" "$T3K/engines/simd/a2lite/nam_a2lite.c" \
    "$OUT/a2_reference.o" "$OUT/namb_reader.o" -lm -o "$OUT/feas_simd"

$CC $COMMON -DNAM_M7_ASM=0 -DENGINE_NAME='"cortex-m7-c"' -I"$T3K/engines/cortex-m7/a2lite" \
    "$HERE/nam_feasibility.c" "$T3K/engines/cortex-m7/a2lite/nam_a2lite.c" \
    "$OUT/a2_reference.o" "$OUT/namb_reader.o" -lm -o "$OUT/feas_m7"

"$OUT/feas_simd" --wav "$OUT/audio" "$T3K"/captures/*-a2lite.namb
echo
"$OUT/feas_m7" --wav "$OUT/audio" "$T3K"/captures/*-a2lite.namb
