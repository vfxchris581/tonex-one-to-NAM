/*
 * The SIMD engine for one model: everything except the kernel.
 *
 * Included by nam_a2lite.c and nam_a2full.c after their own header, with
 * A2_SIMD_CHANNELS, A2_SIMD_MAX and A2_SIMD_NAME set as for a2_simd_api.h.
 *
 * It picks the instruction sets to build from the compiler's target and
 * includes a2_simd_kernel.h once for each:
 *
 *   AArch64, ARMv7 with NEON   neon
 *   x86-64                     sse2, avx and avx2+fma, chosen when an
 *                              instance is initialised from what the
 *                              processor and the operating system support
 *   WebAssembly with simd128   wasm simd128
 *   anything else              scalar
 *
 * Build settings:
 *   NAM_A2_SIMD_SCALAR         build the scalar kernel on any target
 *   NAM_A2_SIMD_X86_LEVEL=n    on x86-64, use nothing above sse2 (0) or avx (1)
 */
#include <string.h>

/* ---------------------------------------------------------------------------
 * The architecture, and where each layer's history lives
 * ------------------------------------------------------------------------- */
static const int a2_simd_kernel_sizes[A2_SIMD_LAYERS] = {6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6,
                                                         6, 6, 15, 15, 6, 6, 6, 6, 6, 6, 6};
static const int a2_simd_dilations[A2_SIMD_LAYERS] = {1,   3,   7, 17, 41, 101, 239, 1,  3,  7,   17, 41,
                                                      101, 239, 1, 13, 1,  3,   7,   17, 41, 101, 239};

/* How far back layer l's furthest tap reaches. */
static inline int a2_simd_lookback(int l)
{
    return (a2_simd_kernel_sizes[l] - 1) * a2_simd_dilations[l];
}

/* Frames per channel in layer l's history. */
static inline int a2_simd_ring_columns(int l, int max_frames)
{
    return 2 * a2_simd_lookback(l) + max_frames + A2_SIMD_PAD;
}

/* A history is written forwards. Make room for n more frames and the pad:
 * when they would not fit, move the newest `lookback` frames of each plane
 * to the front and carry on from there. Returns where the block goes. */
static inline int a2_simd_make_room(float* ring, int channels, int columns, int lookback, int32_t* write_pos, int n)
{
    if (*write_pos + n + A2_SIMD_PAD > columns) {
        for (int c = 0; c < channels; c++) {
            float* plane = ring + (size_t)c * (size_t)columns;
            memmove(plane, plane + *write_pos - lookback, (size_t)lookback * sizeof(float));
        }
        *write_pos = lookback;
    }
    return *write_pos;
}

/* ---------------------------------------------------------------------------
 * Kernels. A layer has channels * NV_LAYER accumulators, which must fit the
 * instruction set's registers: 32 on AArch64, 16 elsewhere.
 * ------------------------------------------------------------------------- */
#if defined(NAM_A2_SIMD_SCALAR)
#define A2_SIMD_SET_SCALAR
#elif defined(__aarch64__) || defined(_M_ARM64) || (defined(__arm__) && defined(__ARM_NEON))
#define A2_SIMD_SET_NEON
#elif defined(__x86_64__) || defined(_M_X64)
#define A2_SIMD_SET_X86
#elif defined(__wasm_simd128__)
#define A2_SIMD_SET_WASM
#else
#define A2_SIMD_SET_SCALAR
#endif

#if defined(A2_SIMD_SET_NEON)

#include <arm_neon.h>
#define K_NAME(x) a2_simd_neon_##x
#define K_TARGET
#define VF float32x4_t
#define VL 4
#define V_LOAD(p) vld1q_f32(p)
#define V_STORE(p, v) vst1q_f32(p, v)
#define V_SPLAT(x) vdupq_n_f32(x)
#define V_ADD(a, b) vaddq_f32(a, b)
#define V_MUL(a, b) vmulq_f32(a, b)
#define V_MAX(a, b) vmaxq_f32(a, b)
#if defined(__aarch64__) || defined(_M_ARM64) || defined(__ARM_FEATURE_FMA)
#define V_MADD(c, a, b) vfmaq_f32(c, a, b)
#else
#define V_MADD(c, a, b) vmlaq_f32(c, a, b)
#endif
#if defined(__aarch64__) || defined(_M_ARM64)
#define NV_LAYER (A2_SIMD_CHANNELS == 3 ? 4 : 2)
#define NV_HEAD 4
#else
#define NV_LAYER (A2_SIMD_CHANNELS == 3 ? 2 : 1)
#define NV_HEAD 2
#endif
#include "a2_simd_kernel.h"
#define A2_SIMD_RUN a2_simd_neon_run
#define A2_SIMD_INSTRUCTION_SET() "neon"

#elif defined(A2_SIMD_SET_X86)

#include <immintrin.h>
#if defined(_MSC_VER) && !defined(__clang__)
#include <intrin.h>
#define A2_SIMD_TARGET(x)
#else
#define A2_SIMD_TARGET(x) __attribute__((target(x)))
#endif

#define K_NAME(x) a2_simd_sse2_##x
#define K_TARGET
#define VF __m128
#define VL 4
#define V_LOAD(p) _mm_loadu_ps(p)
#define V_STORE(p, v) _mm_storeu_ps(p, v)
#define V_SPLAT(x) _mm_set1_ps(x)
#define V_ADD(a, b) _mm_add_ps(a, b)
#define V_MUL(a, b) _mm_mul_ps(a, b)
#define V_MAX(a, b) _mm_max_ps(a, b)
#define V_MADD(c, a, b) _mm_add_ps(c, _mm_mul_ps(a, b))
#define NV_LAYER (A2_SIMD_CHANNELS == 3 ? 2 : 1)
#define NV_HEAD 4
#include "a2_simd_kernel.h"

#define K_NAME(x) a2_simd_avx_##x
#define K_TARGET A2_SIMD_TARGET("avx")
#define VF __m256
#define VL 8
#define V_LOAD(p) _mm256_loadu_ps(p)
#define V_STORE(p, v) _mm256_storeu_ps(p, v)
#define V_SPLAT(x) _mm256_set1_ps(x)
#define V_ADD(a, b) _mm256_add_ps(a, b)
#define V_MUL(a, b) _mm256_mul_ps(a, b)
#define V_MAX(a, b) _mm256_max_ps(a, b)
#define V_MADD(c, a, b) _mm256_add_ps(c, _mm256_mul_ps(a, b))
#define NV_LAYER (A2_SIMD_CHANNELS == 3 ? 2 : 1)
#define NV_HEAD 4
#include "a2_simd_kernel.h"

#define K_NAME(x) a2_simd_avx2_##x
#define K_TARGET A2_SIMD_TARGET("avx2,fma")
#define VF __m256
#define VL 8
#define V_LOAD(p) _mm256_loadu_ps(p)
#define V_STORE(p, v) _mm256_storeu_ps(p, v)
#define V_SPLAT(x) _mm256_set1_ps(x)
#define V_ADD(a, b) _mm256_add_ps(a, b)
#define V_MUL(a, b) _mm256_mul_ps(a, b)
#define V_MAX(a, b) _mm256_max_ps(a, b)
#define V_MADD(c, a, b) _mm256_fmadd_ps(a, b, c)
#define NV_LAYER (A2_SIMD_CHANNELS == 3 ? 2 : 1)
#define NV_HEAD 4
#include "a2_simd_kernel.h"

/* CPUID leaf `leaf`, subleaf 0, as eax, ebx, ecx, edx; and XCR0. */
static void a2_simd_cpuid(unsigned leaf, unsigned r[4])
{
#if defined(_MSC_VER) && !defined(__clang__)
    __cpuidex((int*)r, (int)leaf, 0);
#else
    __asm__("cpuid" : "=a"(r[0]), "=b"(r[1]), "=c"(r[2]), "=d"(r[3]) : "a"(leaf), "c"(0));
#endif
}

static unsigned a2_simd_xcr0(void)
{
#if defined(_MSC_VER) && !defined(__clang__)
    return (unsigned)_xgetbv(0);
#else
    unsigned lo, hi;
    __asm__("xgetbv" : "=a"(lo), "=d"(hi) : "c"(0));
    return lo;
#endif
}

/* 0: sse2, 1: avx, 2: avx2 and fma. AVX needs the operating system to save
 * the YMM registers (OSXSAVE, and XCR0 bits 1 and 2) as well as a processor
 * that has them. */
static int a2_simd_x86_level(void)
{
    static int level = -1;
    if (level < 0) {
        unsigned r[4];
        a2_simd_cpuid(0, r);
        const unsigned leaves = r[0];
        a2_simd_cpuid(1, r);
        const unsigned ecx = r[2];
        int found = 0;
        if ((ecx & (1u << 27)) && (a2_simd_xcr0() & 6) == 6 && (ecx & (1u << 28))) {
            found = 1;
            if (leaves >= 7 && (ecx & (1u << 12))) {
                a2_simd_cpuid(7, r);
                if (r[1] & (1u << 5))
                    found = 2;
            }
        }
#if defined(NAM_A2_SIMD_X86_LEVEL)
        if (found > NAM_A2_SIMD_X86_LEVEL)
            found = NAM_A2_SIMD_X86_LEVEL;
#endif
        level = found;
    }
    return level;
}
#define A2_SIMD_RUN                                                                                                 \
    (a2_simd_x86_level() == 2 ? a2_simd_avx2_run : a2_simd_x86_level() == 1 ? a2_simd_avx_run : a2_simd_sse2_run)
#define A2_SIMD_INSTRUCTION_SET() (a2_simd_x86_level() == 2 ? "avx2+fma" : a2_simd_x86_level() == 1 ? "avx" : "sse2")

#elif defined(A2_SIMD_SET_WASM)

#include <wasm_simd128.h>
#define K_NAME(x) a2_simd_wasm_##x
#define K_TARGET
#define VF v128_t
#define VL 4
#define V_LOAD(p) wasm_v128_load(p)
#define V_STORE(p, v) wasm_v128_store(p, v)
#define V_SPLAT(x) wasm_f32x4_splat(x)
#define V_ADD(a, b) wasm_f32x4_add(a, b)
#define V_MUL(a, b) wasm_f32x4_mul(a, b)
#define V_MAX(a, b) wasm_f32x4_pmax(a, b)
#define V_MADD(c, a, b) wasm_f32x4_add(c, wasm_f32x4_mul(a, b))
#define NV_LAYER (A2_SIMD_CHANNELS == 3 ? 2 : 1)
#define NV_HEAD 2
#include "a2_simd_kernel.h"
#define A2_SIMD_RUN a2_simd_wasm_run
#define A2_SIMD_INSTRUCTION_SET() "wasm simd128"

#else

/* One frame per "vector": plain C, which the compiler may vectorise. */
#define K_NAME(x) a2_simd_scalar_##x
#define K_TARGET
#define VF float
#define VL 1
#define V_LOAD(p) (*(p))
#define V_STORE(p, v) (*(p) = (v))
#define V_SPLAT(x) (x)
#define V_ADD(a, b) ((a) + (b))
#define V_MUL(a, b) ((a) * (b))
#define V_MAX(a, b) ((a) > (b) ? (a) : (b))
#define V_MADD(c, a, b) ((c) + (a) * (b))
#define NV_LAYER (A2_SIMD_CHANNELS == 3 ? 4 : 2)
#define NV_HEAD 8
#include "a2_simd_kernel.h"
#define A2_SIMD_RUN a2_simd_scalar_run
#define A2_SIMD_INSTRUCTION_SET() "scalar"

#endif

/* ---------------------------------------------------------------------------
 * The API
 * ------------------------------------------------------------------------- */
const char* A2_SIMD_NAME(_instruction_set)(void)
{
    return A2_SIMD_INSTRUCTION_SET();
}

void A2_SIMD_NAME(_reset)(A2_SIMD_NAME(_t) * inst)
{
    A2_SIMD_NAME(_state_t)* s = inst->state;
    memset(s->rings, 0, sizeof(s->rings));
    memset(s->head_ring, 0, sizeof(s->head_ring));
    for (int l = 0; l < A2_SIMD_LAYERS; l++)
        s->write_pos[l] = a2_simd_lookback(l);
    s->head_write_pos = A2_SIMD_HEAD_KERNEL - 1;
    memset(inst->input, 0, sizeof(inst->input));
    memset(inst->output, 0, sizeof(inst->output));
}

void A2_SIMD_NAME(_init)(A2_SIMD_NAME(_t) * inst, const A2_SIMD_NAME(_weights_t) * weights,
                         A2_SIMD_NAME(_state_t) * state)
{
    inst->weights = weights;
    inst->state = state;
    inst->run = A2_SIMD_RUN;
    A2_SIMD_NAME(_reset)(inst);
}

void A2_SIMD_NAME(_set_weights)(A2_SIMD_NAME(_t) * inst, const A2_SIMD_NAME(_weights_t) * weights)
{
    inst->weights = weights;
}

void A2_SIMD_NAME(_process)(A2_SIMD_NAME(_t) * inst, const float* const* input, float* const* output, int num_frames)
{
    inst->run(inst, input[0], output[0], num_frames);
}

/* A constant input leaves every history constant in time, one value per
 * channel, so the state it settles to is found by taking one frame through
 * the layers and writing each layer's input across its history. */
float A2_SIMD_NAME(_prewarm_constant)(A2_SIMD_NAME(_t) * inst, float x)
{
    enum { C = A2_SIMD_CHANNELS };
    const A2_SIMD_NAME(_weights_t)* w = inst->weights;
    A2_SIMD_NAME(_state_t)* s = inst->state;
    float h[C], head[C];
    for (int c = 0; c < C; c++) {
        h[c] = w->rechannel[c] * x;
        head[c] = 0.0f;
    }

    float* ring = s->rings;
    const float* conv = w->conv;
    for (int l = 0; l < A2_SIMD_LAYERS; l++) {
        const int K = a2_simd_kernel_sizes[l];
        const int lookback = a2_simd_lookback(l);
        const int stride = a2_simd_ring_columns(l, A2_SIMD_MAX);
        for (int c = 0; c < C; c++)
            for (int f = 0; f < lookback; f++)
                ring[(size_t)c * (size_t)stride + f] = h[c];
        s->write_pos[l] = lookback;

        float a[C];
        for (int i = 0; i < C; i++)
            a[i] = w->conv_bias[l * C + i];
        for (int k = 0; k < K; k++)
            for (int j = 0; j < C; j++)
                for (int i = 0; i < C; i++)
                    a[i] += h[j] * conv[(k * C + j) * C + i];
        for (int i = 0; i < C; i++) {
            a[i] += x * w->mixin[l * C + i];
            a[i] = a[i] > 0.01f * a[i] ? a[i] : 0.01f * a[i];
            head[i] += a[i];
        }
        for (int i = 0; i < C; i++) {
            float r = w->layer1x1_bias[l * C + i];
            for (int j = 0; j < C; j++)
                r += a[j] * w->layer1x1[(l * C + j) * C + i];
            h[i] += r;
        }
        conv += (size_t)K * C * C;
        ring += (size_t)C * (size_t)stride;
    }

    for (int c = 0; c < C; c++)
        for (int f = 0; f < A2_SIMD_HEAD_KERNEL - 1; f++)
            s->head_ring[(size_t)c * A2_SIMD_NAME(_head_columns) + f] = head[c];
    s->head_write_pos = A2_SIMD_HEAD_KERNEL - 1;

    float y = w->head_bias;
    for (int k = 0; k < A2_SIMD_HEAD_KERNEL; k++)
        for (int j = 0; j < C; j++)
            y += head[j] * w->head[k * C + j];
    return y * w->head_scale;
}

void A2_SIMD_NAME(_prewarm)(A2_SIMD_NAME(_t) * inst)
{
    (void)A2_SIMD_NAME(_prewarm_constant)(inst, 0.0f);
}

/* The stream is NeuralAmpModelerCore's: convolutions are stored out channel,
 * then in channel, then tap. */
int A2_SIMD_NAME(_load_weights)(A2_SIMD_NAME(_weights_t) * dst, const float* weights, int num_weights)
{
    enum {
        C = A2_SIMD_CHANNELS,
        COUNT = C + A2_SIMD_CONV_TAPS * C * C + A2_SIMD_LAYERS * (C + C + C * C + C) + A2_SIMD_HEAD_KERNEL * C + 2
    };
    if (num_weights != COUNT)
        return -1;
    const float* w = weights;
    for (int i = 0; i < C; i++)
        dst->rechannel[i] = *w++;
    float* conv = dst->conv;
    for (int l = 0; l < A2_SIMD_LAYERS; l++) {
        const int K = a2_simd_kernel_sizes[l];
        for (int i = 0; i < C; i++)
            for (int j = 0; j < C; j++)
                for (int k = 0; k < K; k++)
                    conv[(k * C + j) * C + i] = *w++;
        conv += K * C * C;
        for (int i = 0; i < C; i++)
            dst->conv_bias[l * C + i] = *w++;
        for (int i = 0; i < C; i++)
            dst->mixin[l * C + i] = *w++;
        for (int i = 0; i < C; i++)
            for (int j = 0; j < C; j++)
                dst->layer1x1[(l * C + j) * C + i] = *w++;
        for (int i = 0; i < C; i++)
            dst->layer1x1_bias[l * C + i] = *w++;
    }
    for (int j = 0; j < C; j++)
        for (int k = 0; k < A2_SIMD_HEAD_KERNEL; k++)
            dst->head[k * C + j] = *w++;
    dst->head_bias = *w++;
    dst->head_scale = *w++;
    return 0;
}
