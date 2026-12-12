/*
 * a2_reference: the NAM A2 model in scalar C99, in double precision, one
 * sample at a time. It defines what the engines are tested against
 * (test/accuracy) and is written to be read, not to be fast.
 *
 * A2-Lite has 3 channels and A2-Full has 8; nothing else differs.
 *
 * Weights are a capture's float32 weight stream in NeuralAmpModelerCore's
 * order, as a .nam file's "weights" array and a .namb file hold it.
 */
#ifndef A2_REFERENCE_H
#define A2_REFERENCE_H

#ifdef __cplusplus
extern "C" {
#endif

#define A2_REF_LITE_CHANNELS 3
#define A2_REF_FULL_CHANNELS 8

/* Samples of silence a2_ref_prewarm runs: the receptive field plus one. */
#define A2_REF_PREWARM_SAMPLES 6347

typedef struct a2_ref a2_ref_t;

/* Length of the weight stream for a channel count: 1,871 for 3 channels,
 * 12,146 for 8. Returns 0 for any other channel count. */
int a2_ref_weight_count(int channels);

/* Create a model. Returns NULL if channels is not 3 or 8, if num_weights is
 * not a2_ref_weight_count(channels), or if memory runs out. The state starts
 * cleared, as after a2_ref_reset. */
a2_ref_t* a2_ref_create(int channels, const float* weights, int num_weights);
void a2_ref_destroy(a2_ref_t* m);

/* Clear the signal state. */
void a2_ref_reset(a2_ref_t* m);

/* Run A2_REF_PREWARM_SAMPLES of silence through the model. */
void a2_ref_prewarm(a2_ref_t* m);

/* Process num_frames mono samples. Any num_frames gives the same output. */
void a2_ref_process(a2_ref_t* m, const float* input, double* output, int num_frames);

#ifdef __cplusplus
}
#endif

#endif
