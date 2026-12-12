/*
 * The kernel: one block of audio through the 23 layers and the head, for one
 * instruction set.
 *
 * a2_simd_engine.h includes this file once per instruction set, with these
 * defined:
 *
 *   K_NAME(x)        x with the instruction set's suffix
 *   K_TARGET         function attribute that enables the instruction set, or empty
 *   VF               a vector of VL floats
 *   VL               frames per vector
 *   V_LOAD(p)        VL floats from p, unaligned
 *   V_STORE(p, v)
 *   V_SPLAT(x)       x in every lane
 *   V_ADD(a, b)
 *   V_MUL(a, b)
 *   V_MAX(a, b)
 *   V_MADD(c, a, b)  c + a * b
 *   NV_LAYER         vectors per tile in a layer
 *   NV_HEAD          vectors per tile in the head
 *
 * Every buffer is planar: one contiguous run of frames per channel. A vector
 * holds VL consecutive frames of one channel, and each lane computes one
 * frame in the order the reference model does. A tile is NV vectors of
 * frames taken through a whole layer with every channel's accumulator in a
 * register; channels * NV_LAYER is at most 16.
 *
 * A block that is not a whole number of vectors is rounded up. The frames
 * past its end are written to the pad, where the next block overwrites them
 * before anything reads them.
 */

#define A2C A2_SIMD_CHANNELS

#if defined(_MSC_VER) && !defined(__clang__)
#define K_INLINE static __forceinline
#else
#define K_INLINE static inline __attribute__((always_inline)) K_TARGET
#endif

/* STATEMENT(n) for n = 0 .. count - 1, count <= 16, written out instead of
 * looped. A tile's accumulators must stay in registers, which needs every
 * index into their array to be a constant: MSVC keeps a short loop as a
 * loop, and the array in memory. */
#define A2_EACH(count, STATEMENT)                                                                                  \
    do {                                                                                                           \
        A2_EACH_4(count, STATEMENT, 0)                                                                             \
        A2_EACH_4(count, STATEMENT, 4)                                                                             \
        A2_EACH_4(count, STATEMENT, 8)                                                                             \
        A2_EACH_4(count, STATEMENT, 12)                                                                            \
    } while (0)
#define A2_EACH_4(count, STATEMENT, n)                                                                             \
    if ((n) < (count)) {                                                                                           \
        STATEMENT((n));                                                                                            \
    }                                                                                                              \
    if ((n) + 1 < (count)) {                                                                                       \
        STATEMENT((n) + 1);                                                                                        \
    }                                                                                                              \
    if ((n) + 2 < (count)) {                                                                                       \
        STATEMENT((n) + 2);                                                                                        \
    }                                                                                                              \
    if ((n) + 3 < (count)) {                                                                                       \
        STATEMENT((n) + 3);                                                                                        \
    }

/* NV vectors of frames, starting at frame f, through one layer.
 *
 *   h, stride       the layer's input history: channel c's plane is h + c * stride
 *   tap[k]          where the block starts in a plane, for tap k
 *   hs, hs_stride   the head's history, which every layer's activation is summed into
 *   d, d_stride     the next layer's input history, where the residual goes
 *   first           the first layer stores into hs: there is nothing to add to
 *   last            the last layer has no next layer, so no residual
 *
 * K, NV, first and last are constants at every call. There is one
 * accumulator per channel and vector of frames: a[n] is channel n / NV,
 * vector n % NV.
 */
K_INLINE void K_NAME(layer_tile)(const float* conv, const float* bias, const float* mixin, const float* layer1x1,
                                 const float* layer1x1_bias, const float* h, int stride, const int* tap, int K,
                                 const float* input, float* hs, int hs_stride, float* d, int d_stride, int f, int NV,
                                 int first, int last)
{
    VF a[16];
#define SEED(n) a[n] = V_SPLAT(bias[(n) / NV])
    A2_EACH(A2C * NV, SEED);
#undef SEED

    /* The dilated convolution: for each tap and input channel, one load per
     * vector of frames, then one multiply-add per accumulator. */
    const float* w = conv; /* [tap][in][out]: read straight through */
    for (int k = 0; k < K; k++) {
        const float* past = h + tap[k] + f;
        for (int j = 0; j < A2C; j++, past += stride, w += A2C) {
            VF s[16], wi[16];
#define LOAD(v) s[v] = V_LOAD(past + (v) * VL)
#define WEIGHT(i) wi[i] = V_SPLAT(w[i])
#define STEP(n) a[n] = V_MADD(a[n], s[(n) % NV], wi[(n) / NV])
            A2_EACH(NV, LOAD);
            A2_EACH(A2C, WEIGHT);
            A2_EACH(A2C * NV, STEP);
#undef LOAD
#undef WEIGHT
#undef STEP
        }
    }

    /* Input mixin, then LeakyReLU as max(z, 0.01 z); then sum the activation
     * into the head's history. */
    {
        const VF slope = V_SPLAT(0.01f);
        VF x[16];
#define LOAD(v) x[v] = V_LOAD(input + f + (v) * VL)
#define ACTIVATE(n)                                                                                                \
    a[n] = V_MADD(a[n], x[(n) % NV], V_SPLAT(mixin[(n) / NV]));                                                    \
    a[n] = V_MAX(a[n], V_MUL(a[n], slope))
#define TO_HEAD(n)                                                                                                 \
    {                                                                                                              \
        float* p = hs + (size_t)((n) / NV) * (size_t)hs_stride + f + ((n) % NV) * VL;                              \
        V_STORE(p, first ? a[n] : V_ADD(V_LOAD(p), a[n]));                                                         \
    }
        A2_EACH(NV, LOAD);
        A2_EACH(A2C * NV, ACTIVATE);
        A2_EACH(A2C * NV, TO_HEAD);
#undef LOAD
#undef ACTIVATE
#undef TO_HEAD
    }

    /* Residual: the next layer's input is this layer's input plus layer1x1
     * of the activation. tap[K - 1] is this block's own input. */
    if (!last) {
        for (int i = 0; i < A2C; i++) {
            const float* own = h + (size_t)i * (size_t)stride + tap[K - 1] + f;
            const float* w = layer1x1 + i; /* [in][out]: this output's weights are A2C apart */
            float* p = d + (size_t)i * (size_t)d_stride + f;
            VF r[16];
#define SEED(v) r[v] = V_SPLAT(layer1x1_bias[i])
#define STEP(n) r[(n) % NV] = V_MADD(r[(n) % NV], a[n], V_SPLAT(w[((n) / NV) * A2C]))
#define STORE(v) V_STORE(p + (v) * VL, V_ADD(V_LOAD(own + (v) * VL), r[v]))
            A2_EACH(NV, SEED);
            A2_EACH(A2C * NV, STEP);
            A2_EACH(NV, STORE);
#undef SEED
#undef STEP
#undef STORE
        }
    }
}

/* A whole block through one layer: tiles of NV_LAYER vectors while they fit,
 * then of half as many, and so on down to one vector. */
K_INLINE void K_NAME(layer)(const float* conv, const float* bias, const float* mixin, const float* layer1x1,
                            const float* layer1x1_bias, const float* h, int stride, const int* tap, int K,
                            const float* input, float* hs, int hs_stride, float* d, int d_stride, int n, int first,
                            int last)
{
#define A2_SIMD_TILES(NV)                                                                                          \
    for (; NV <= NV_LAYER && f + NV * VL <= n; f += NV * VL)                                                        \
        K_NAME(layer_tile)(conv, bias, mixin, layer1x1, layer1x1_bias, h, stride, tap, K, input, hs, hs_stride, d, \
                           d_stride, f, NV, first, last)
    int f = 0;
    A2_SIMD_TILES(8);
    A2_SIMD_TILES(4);
    A2_SIMD_TILES(2);
    for (; f < n; f += VL)
        K_NAME(layer_tile)(conv, bias, mixin, layer1x1, layer1x1_bias, h, stride, tap, K, input, hs, hs_stride, d,
                           d_stride, f, 1, first, last);
#undef A2_SIMD_TILES
}

/* NV vectors of output frames from the head's history: a 16-tap convolution
 * from every channel down to one, plus bias, times head_scale. */
K_INLINE void K_NAME(head_tile)(const float* head, float bias, float scale, const float* hs, int hs_stride, int at,
                                float* out, int f, int NV)
{
    VF y[16];
#define SEED(v) y[v] = V_SPLAT(bias)
    A2_EACH(NV, SEED);
#undef SEED
    for (int k = 0; k < A2_SIMD_HEAD_KERNEL; k++) {
        for (int j = 0; j < A2C; j++) {
            const float* past = hs + (size_t)j * (size_t)hs_stride + at - (A2_SIMD_HEAD_KERNEL - 1 - k) + f;
            const VF w = V_SPLAT(head[k * A2C + j]);
#define STEP(v) y[v] = V_MADD(y[v], V_LOAD(past + (v) * VL), w)
            A2_EACH(NV, STEP);
#undef STEP
        }
    }
    const VF s = V_SPLAT(scale);
#define STORE(v) V_STORE(out + f + (v) * VL, V_MUL(y[v], s))
    A2_EACH(NV, STORE);
#undef STORE
}

/* One block. num_frames is 1 to A2_SIMD_MAX; in and out may be the same. */
K_TARGET static void K_NAME(run)(A2_SIMD_NAME(_t) * inst, const float* in, float* out, int num_frames)
{
    const A2_SIMD_NAME(_weights_t)* w = inst->weights;
    A2_SIMD_NAME(_state_t)* s = inst->state;
    const int n = num_frames;

    /* The input, kept for the layers' mixin, and rechannelled into the first
     * layer's history. */
    memcpy(inst->input, in, (size_t)n * sizeof(float));
    float* h = s->rings;
    int stride = a2_simd_ring_columns(0, A2_SIMD_MAX);
    int at = a2_simd_make_room(h, A2C, stride, a2_simd_lookback(0), &s->write_pos[0], n);
    for (int c = 0; c < A2C; c++) {
        float* p = h + (size_t)c * (size_t)stride + at;
        const float r = w->rechannel[c];
        for (int f = 0; f < n; f++)
            p[f] = r * inst->input[f];
    }
    s->write_pos[0] += n;

    float* hs = s->head_ring;
    const int hs_stride = A2_SIMD_NAME(_head_columns);
    const int hs_at = a2_simd_make_room(hs, A2C, hs_stride, A2_SIMD_HEAD_KERNEL - 1, &s->head_write_pos, n);
    hs += hs_at;

    const float* conv = w->conv;
    for (int l = 0; l < A2_SIMD_LAYERS; l++) {
        const int K = a2_simd_kernel_sizes[l];
        int tap[15];
        for (int k = 0; k < K; k++)
            tap[k] = at - (K - 1 - k) * a2_simd_dilations[l];

        /* The residual is written straight into the next layer's history. */
        float* d = h + (size_t)A2C * (size_t)stride;
        int d_stride = 0, d_at = 0;
        if (l + 1 < A2_SIMD_LAYERS) {
            d_stride = a2_simd_ring_columns(l + 1, A2_SIMD_MAX);
            d_at = a2_simd_make_room(d, A2C, d_stride, a2_simd_lookback(l + 1), &s->write_pos[l + 1], n);
        }

        const float* bias = w->conv_bias + l * A2C;
        const float* mixin = w->mixin + l * A2C;
        const float* l1 = w->layer1x1 + l * A2C * A2C;
        const float* l1b = w->layer1x1_bias + l * A2C;
        /* One call per kernel size and place in the stack, each compiled
         * for its constants. */
        if (l == 0)
            K_NAME(layer)(conv, bias, mixin, l1, l1b, h, stride, tap, 6, inst->input, hs, hs_stride, d + d_at,
                          d_stride, n, 1, 0);
        else if (l == A2_SIMD_LAYERS - 1)
            K_NAME(layer)(conv, bias, mixin, l1, l1b, h, stride, tap, 6, inst->input, hs, hs_stride, d + d_at,
                          d_stride, n, 0, 1);
        else if (K == 6)
            K_NAME(layer)(conv, bias, mixin, l1, l1b, h, stride, tap, 6, inst->input, hs, hs_stride, d + d_at,
                          d_stride, n, 0, 0);
        else
            K_NAME(layer)(conv, bias, mixin, l1, l1b, h, stride, tap, 15, inst->input, hs, hs_stride, d + d_at,
                          d_stride, n, 0, 0);

        if (l + 1 < A2_SIMD_LAYERS)
            s->write_pos[l + 1] += n;
        conv += (size_t)K * A2C * A2C;
        h = d;
        stride = d_stride;
        at = d_at;
    }
    s->head_write_pos += n;

    int f = 0;
    for (; f + NV_HEAD * VL <= n; f += NV_HEAD * VL)
        K_NAME(head_tile)(w->head, w->head_bias, w->head_scale, s->head_ring, hs_stride, hs_at, inst->output, f,
                          NV_HEAD);
    for (; f < n; f += VL)
        K_NAME(head_tile)(w->head, w->head_bias, w->head_scale, s->head_ring, hs_stride, hs_at, inst->output, f, 1);
    memcpy(out, inst->output, (size_t)n * sizeof(float));
}

#undef A2C
#undef A2_EACH
#undef A2_EACH_4
#undef K_INLINE
#undef K_NAME
#undef K_TARGET
#undef VF
#undef VL
#undef V_LOAD
#undef V_STORE
#undef V_SPLAT
#undef V_ADD
#undef V_MUL
#undef V_MAX
#undef V_MADD
#undef NV_LAYER
#undef NV_HEAD
