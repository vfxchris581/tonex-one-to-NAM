/*
 * NAM A2-Lite engine: NEON on ARM, SSE2/AVX/AVX2 on x86-64 (chosen at run
 * time), simd128 on WebAssembly, plain C elsewhere. See ../README.md.
 */
#ifndef NAM_A2LITE_H
#define NAM_A2LITE_H

/* 2: caller-owned instances (nam_a2lite_t, nam_a2lite_state_t, nam_a2lite_weights_t). */
#define NAM_A2LITE_API_VERSION 2

/* The largest num_frames nam_a2lite_process accepts. It sizes the structs: use
 * the same value in every file that includes this header. */
#ifndef NAM_A2LITE_MAX_BUFFER_SIZE
#define NAM_A2LITE_MAX_BUFFER_SIZE 64
#endif

#define NAM_A2LITE_IN_CHANNELS 1
#define NAM_A2LITE_OUT_CHANNELS 1
#define NAM_A2LITE_SAMPLE_RATE 48000.0f
/* The receptive field plus one: the samples that fill every history. */
#define NAM_A2LITE_PREWARM_SAMPLES 6347
/* This engine has nam_a2lite_prewarm_constant. */
#define NAM_A2LITE_HAS_PREWARM_CONSTANT 1

#define A2_SIMD_CHANNELS 3
#define A2_SIMD_MAX NAM_A2LITE_MAX_BUFFER_SIZE
#define A2_SIMD_NAME(x) nam_a2lite##x
#include "../src/a2_simd_api.h"

#endif
