/*
 * The types and functions of one SIMD engine, for one model.
 *
 * Included by nam_a2lite.h and nam_a2full.h, which set:
 *
 *   A2_SIMD_CHANNELS   3 (A2-Lite) or 8 (A2-Full)
 *   A2_SIMD_MAX        the largest num_frames process accepts
 *   A2_SIMD_NAME(x)    the model's prefix pasted onto x: nam_a2lite##x
 *
 * It has no include guard: one translation unit can include both models.
 */
#include <stdint.h>

#ifndef A2_SIMD_GEOMETRY
#define A2_SIMD_GEOMETRY
/* The A2 architecture, the same for both models. */
#define A2_SIMD_LAYERS 23
#define A2_SIMD_HEAD_KERNEL 16
#define A2_SIMD_CONV_TAPS 156     /* kernel sizes, summed over the layers */
#define A2_SIMD_LOOKBACK 6331     /* (kernel size - 1) * dilation, summed over the layers */
/* The kernels work in whole vectors of up to 8 frames, so a block may be
 * read and written up to 7 frames past its end. Every buffer has this much
 * room after the largest block. */
#define A2_SIMD_PAD 8
#endif

enum {
    /* A layer's history holds twice its lookback, the largest block and the
     * pad; summed over the layers, per channel. */
    A2_SIMD_NAME(_ring_columns) = 2 * A2_SIMD_LOOKBACK + A2_SIMD_LAYERS * (A2_SIMD_MAX + A2_SIMD_PAD),
    A2_SIMD_NAME(_head_columns) = 2 * (A2_SIMD_HEAD_KERNEL - 1) + A2_SIMD_MAX + A2_SIMD_PAD
};

/* A capture, laid out for the kernels. Read-only while processing, so any
 * number of instances can share one. */
typedef struct A2_SIMD_NAME(_weights_t)
{
    float rechannel[A2_SIMD_CHANNELS];
    float conv[A2_SIMD_CONV_TAPS * A2_SIMD_CHANNELS * A2_SIMD_CHANNELS]; /* per layer: [tap][in][out] */
    float conv_bias[A2_SIMD_LAYERS * A2_SIMD_CHANNELS];
    float mixin[A2_SIMD_LAYERS * A2_SIMD_CHANNELS];
    float layer1x1[A2_SIMD_LAYERS * A2_SIMD_CHANNELS * A2_SIMD_CHANNELS]; /* per layer: [in][out] */
    float layer1x1_bias[A2_SIMD_LAYERS * A2_SIMD_CHANNELS];
    float head[A2_SIMD_HEAD_KERNEL * A2_SIMD_CHANNELS]; /* [tap][in] */
    float head_bias;
    float head_scale;
} A2_SIMD_NAME(_weights_t);

/* The signal state of one running engine: each layer's input history and
 * the head's, one plane per channel. */
typedef struct A2_SIMD_NAME(_state_t)
{
    float rings[A2_SIMD_CHANNELS * A2_SIMD_NAME(_ring_columns)];
    float head_ring[A2_SIMD_CHANNELS * A2_SIMD_NAME(_head_columns)];
    int32_t write_pos[A2_SIMD_LAYERS];
    int32_t head_write_pos;
} A2_SIMD_NAME(_state_t);

/* One running engine. Fields are private. */
typedef struct A2_SIMD_NAME(_t)
{
    float input[A2_SIMD_MAX + A2_SIMD_PAD];
    float output[A2_SIMD_MAX + A2_SIMD_PAD];
    const A2_SIMD_NAME(_weights_t) * weights;
    A2_SIMD_NAME(_state_t) * state;
    void (*run)(struct A2_SIMD_NAME(_t) * inst, const float* in, float* out, int num_frames);
} A2_SIMD_NAME(_t);

#ifdef __cplusplus
extern "C" {
#endif

/* Bind an instance to a capture and a state, and reset it. */
void A2_SIMD_NAME(_init)(A2_SIMD_NAME(_t) * inst, const A2_SIMD_NAME(_weights_t) * weights,
                         A2_SIMD_NAME(_state_t) * state);

/* Switch the capture an instance uses; call reset and prewarm afterwards. */
void A2_SIMD_NAME(_set_weights)(A2_SIMD_NAME(_t) * inst, const A2_SIMD_NAME(_weights_t) * weights);

/* Clear the instance's signal state. */
void A2_SIMD_NAME(_reset)(A2_SIMD_NAME(_t) * inst);

/* Put the instance in the state that silence settles it to, so that output
 * starts without a transient. Call after init and after set_weights. It
 * replaces the whole signal state, in about the time of one frame, and must
 * not run at the same time as process. */
void A2_SIMD_NAME(_prewarm)(A2_SIMD_NAME(_t) * inst);

/* The same for an input held at x. Returns the output the model settles to
 * for that input. */
float A2_SIMD_NAME(_prewarm_constant)(A2_SIMD_NAME(_t) * inst, float x);

/* Process num_frames of audio, 1 <= num_frames <= the model's
 * MAX_BUFFER_SIZE. Real-time safe. input[0] and output[0] may be the same
 * buffer. */
void A2_SIMD_NAME(_process)(A2_SIMD_NAME(_t) * inst, const float* const* input, float* const* output,
                            int num_frames);

/* Lay a capture's weight stream (NeuralAmpModelerCore order, as a .nam or
 * .namb file holds it) out for the kernels. Returns 0, or -1 on a wrong
 * weight count, with dst untouched. */
int A2_SIMD_NAME(_load_weights)(A2_SIMD_NAME(_weights_t) * dst, const float* weights, int num_weights);

/* The instruction set this build runs on this machine: "neon", "avx2+fma",
 * "avx", "sse2", "wasm simd128" or "scalar". */
const char* A2_SIMD_NAME(_instruction_set)(void);

#ifdef __cplusplus
}
#endif

#ifndef A2_SIMD_KEEP_PARAMETERS
#undef A2_SIMD_CHANNELS
#undef A2_SIMD_MAX
#undef A2_SIMD_NAME
#endif
