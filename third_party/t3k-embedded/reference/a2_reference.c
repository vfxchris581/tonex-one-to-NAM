/*
 * a2_reference: see a2_reference.h.
 *
 * The model, for one input sample x:
 *
 *   h = rechannel * x                              C values
 *   head_sum = 0
 *   for each of the 23 layers, in order:
 *     push h into the layer's history
 *     z = conv_bias + mixin * x
 *       + sum over taps k of conv[k] * history[(K - 1 - k) * dilation samples ago]
 *     a = z if z >= 0, else 0.01 * z               LeakyReLU
 *     head_sum += a
 *     h += layer1x1 * a + layer1x1_bias            residual
 *   push head_sum into the head's history
 *   y = head_bias + sum over taps k of head[k] . head_history[15 - k samples ago]
 *   output = y * head_scale
 *
 * conv[k] and layer1x1 are C x C matrices; head[k] is a row of C values.
 */
#include "a2_reference.h"

#include <stdlib.h>
#include <string.h>

enum { NUM_LAYERS = 23, HEAD_KERNEL = 16, MAX_CHANNELS = 8, MAX_KERNEL = 15 };

static const int kernel_sizes[NUM_LAYERS] = {6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 6, 15, 15, 6, 6, 6, 6, 6, 6, 6};
static const int dilations[NUM_LAYERS] = {1,   3,  7, 17, 41, 101, 239, 1, 3,  7,  17, 41,
                                          101, 239, 1, 13, 1,  3,   7,   17, 41, 101, 239};

/* The arithmetic type. double is the reference; test/accuracy also builds
 * this file with float to measure what float32 rounding alone costs. */
#ifndef A2_REF_REAL
#define A2_REF_REAL double
#endif
typedef A2_REF_REAL real;

/* float32, as the trained model has it. */
static const float leaky_slope = 0.01f;

typedef struct
{
    int kernel_size;
    int dilation;
    int history_len; /* samples kept: the furthest tap's distance, plus one */
    int pos;         /* where the next sample goes */
    real* history; /* [history_len][C] */
    real conv[MAX_KERNEL][MAX_CHANNELS][MAX_CHANNELS]; /* [tap][out][in] */
    real conv_bias[MAX_CHANNELS];
    real mixin[MAX_CHANNELS];
    real layer1x1[MAX_CHANNELS][MAX_CHANNELS]; /* [out][in] */
    real layer1x1_bias[MAX_CHANNELS];
} layer_t;

struct a2_ref
{
    int channels;
    real rechannel[MAX_CHANNELS];
    layer_t layers[NUM_LAYERS];
    real head[HEAD_KERNEL][MAX_CHANNELS];
    real head_bias;
    real head_scale;
    real head_history[HEAD_KERNEL][MAX_CHANNELS];
    int head_pos;
};

int a2_ref_weight_count(int channels)
{
    if (channels != A2_REF_LITE_CHANNELS && channels != A2_REF_FULL_CHANNELS)
        return 0;
    int n = channels; /* rechannel */
    for (int l = 0; l < NUM_LAYERS; l++) {
        n += kernel_sizes[l] * channels * channels + channels; /* conv + bias */
        n += channels;                                         /* mixin */
        n += channels * channels + channels;                   /* layer1x1 + bias */
    }
    n += HEAD_KERNEL * channels + 1; /* head + bias */
    n += 1;                          /* head_scale */
    return n;
}

/* The weight stream, in NeuralAmpModelerCore's order. Convolutions are stored
 * out channel, then in channel, then tap. */
static void read_weights(a2_ref_t* m, const float* w)
{
    const int C = m->channels;
    for (int i = 0; i < C; i++)
        m->rechannel[i] = *w++;
    for (int l = 0; l < NUM_LAYERS; l++) {
        layer_t* L = &m->layers[l];
        for (int i = 0; i < C; i++)
            for (int j = 0; j < C; j++)
                for (int k = 0; k < L->kernel_size; k++)
                    L->conv[k][i][j] = *w++;
        for (int i = 0; i < C; i++)
            L->conv_bias[i] = *w++;
        for (int i = 0; i < C; i++)
            L->mixin[i] = *w++;
        for (int i = 0; i < C; i++)
            for (int j = 0; j < C; j++)
                L->layer1x1[i][j] = *w++;
        for (int i = 0; i < C; i++)
            L->layer1x1_bias[i] = *w++;
    }
    for (int j = 0; j < C; j++)
        for (int k = 0; k < HEAD_KERNEL; k++)
            m->head[k][j] = *w++;
    m->head_bias = *w++;
    m->head_scale = *w++;
}

a2_ref_t* a2_ref_create(int channels, const float* weights, int num_weights)
{
    if (a2_ref_weight_count(channels) == 0 || num_weights != a2_ref_weight_count(channels))
        return NULL;
    a2_ref_t* m = calloc(1, sizeof(*m));
    if (!m)
        return NULL;
    m->channels = channels;
    for (int l = 0; l < NUM_LAYERS; l++) {
        layer_t* L = &m->layers[l];
        L->kernel_size = kernel_sizes[l];
        L->dilation = dilations[l];
        L->history_len = (L->kernel_size - 1) * L->dilation + 1;
        L->history = calloc((size_t)L->history_len * (size_t)channels, sizeof(real));
        if (!L->history) {
            a2_ref_destroy(m);
            return NULL;
        }
    }
    read_weights(m, weights);
    return m;
}

void a2_ref_destroy(a2_ref_t* m)
{
    if (!m)
        return;
    for (int l = 0; l < NUM_LAYERS; l++)
        free(m->layers[l].history);
    free(m);
}

void a2_ref_reset(a2_ref_t* m)
{
    for (int l = 0; l < NUM_LAYERS; l++) {
        layer_t* L = &m->layers[l];
        memset(L->history, 0, (size_t)L->history_len * (size_t)m->channels * sizeof(real));
        L->pos = 0;
    }
    memset(m->head_history, 0, sizeof(m->head_history));
    m->head_pos = 0;
}

static real process_sample(a2_ref_t* m, float input)
{
    const int C = m->channels;
    const real x = input;
    real h[MAX_CHANNELS];
    real head_sum[MAX_CHANNELS] = {0};

    for (int i = 0; i < C; i++)
        h[i] = m->rechannel[i] * x;

    for (int l = 0; l < NUM_LAYERS; l++) {
        layer_t* L = &m->layers[l];
        memcpy(&L->history[(size_t)L->pos * (size_t)C], h, (size_t)C * sizeof(real));

        real a[MAX_CHANNELS];
        for (int i = 0; i < C; i++) {
            real z = L->conv_bias[i] + L->mixin[i] * x;
            for (int k = 0; k < L->kernel_size; k++) {
                const int ago = (L->kernel_size - 1 - k) * L->dilation;
                const int at = (L->pos - ago + L->history_len) % L->history_len;
                const real* past = &L->history[(size_t)at * (size_t)C];
                for (int j = 0; j < C; j++)
                    z += L->conv[k][i][j] * past[j];
            }
            a[i] = z >= 0 ? z : (real)leaky_slope * z;
        }

        for (int i = 0; i < C; i++) {
            head_sum[i] += a[i];
            real r = L->layer1x1_bias[i];
            for (int j = 0; j < C; j++)
                r += L->layer1x1[i][j] * a[j];
            h[i] += r;
        }
        L->pos = (L->pos + 1) % L->history_len;
    }

    memcpy(m->head_history[m->head_pos], head_sum, sizeof(head_sum));
    real y = m->head_bias;
    for (int k = 0; k < HEAD_KERNEL; k++) {
        const int ago = HEAD_KERNEL - 1 - k;
        const real* past = m->head_history[(m->head_pos - ago + HEAD_KERNEL) % HEAD_KERNEL];
        for (int j = 0; j < C; j++)
            y += m->head[k][j] * past[j];
    }
    m->head_pos = (m->head_pos + 1) % HEAD_KERNEL;
    return y * m->head_scale;
}

void a2_ref_process(a2_ref_t* m, const float* input, double* output, int num_frames)
{
    for (int f = 0; f < num_frames; f++)
        output[f] = process_sample(m, input[f]);
}

void a2_ref_prewarm(a2_ref_t* m)
{
    for (int f = 0; f < A2_REF_PREWARM_SAMPLES; f++)
        (void)process_sample(m, 0.0f);
}
