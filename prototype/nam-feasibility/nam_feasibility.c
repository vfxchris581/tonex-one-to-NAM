/*
 * NAM DSP feasibility prototype for the TONEX ONE custom OS project.
 *
 * For every A2-Lite capture given on the command line:
 *   1. parse + CRC-check + shape-check the .namb file (refuse anything else),
 *   2. render a synthetic guitar DI (plucks at several velocities, palm-mute
 *      chugs, a decaying chord and silence) through
 *        - the double-precision A2 reference model (ground truth), and
 *        - the engine this binary was built with (ENGINE_NAME),
 *   3. report fidelity: error-to-signal ratio (ESR), peak error, and how well
 *      dynamics (level-in vs level-out) and transients (attack envelope) match,
 *   4. check block-size independence (16 vs 48 vs 64 frames),
 *   5. time the engine on this host.
 *
 * Optionally writes di.wav / ref.wav / engine.wav for listening.
 *
 * Usage: nam_feasibility [--wav outdir] capture.namb [...]
 * Exit code 0 only if every capture passes the thresholds below.
 */
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#include "nam_a2lite.h"
#include "namb_reader.h"
#include "a2_reference.h"

#ifndef ENGINE_NAME
#define ENGINE_NAME "unknown"
#endif

#define SR 48000
#define SECONDS 6
#define N (SR * SECONDS)

/* Pass thresholds. ESR is relative to the double-precision reference, so these
 * measure numerical faithfulness of the engine, not capture quality. */
#define MAX_ESR 1e-6
#define MAX_DYN_DEV_DB 0.05
#define MAX_BLOCK_DIFF 1e-5

static nam_a2lite_weights_t g_weights;
static nam_a2lite_t g_inst;
static nam_a2lite_state_t g_state;

/* ---------- synthetic DI ---------- */

static uint32_t rng = 0x12345678u;
static float frand(void) { rng = rng * 1664525u + 1013904223u; return (float)((rng >> 8) & 0xFFFF) / 32768.0f - 1.0f; }

/* Karplus-Strong pluck added into buf starting at t0. */
static void pluck(float* buf, int t0, double freq, float vel, int len, float damp)
{
    int period = (int)(SR / freq);
    float* line = calloc((size_t)period, sizeof(float));
    for (int i = 0; i < period; i++) line[i] = frand() * vel;
    int idx = 0;
    for (int i = 0; i < len && t0 + i < N; i++) {
        int nxt = (idx + 1) % period;
        float s = line[idx];
        line[idx] = damp * 0.5f * (line[idx] + line[nxt]);
        idx = nxt;
        buf[t0 + i] += s;
    }
    free(line);
}

static void make_di(float* di)
{
    memset(di, 0, sizeof(float) * N);
    /* 0-2 s: single notes, velocity ladder (dynamics) */
    const float vels[8] = {0.02f, 0.05f, 0.1f, 0.2f, 0.3f, 0.4f, 0.55f, 0.7f};
    for (int k = 0; k < 8; k++) pluck(di, k * SR / 4, 110.0, vels[k], SR / 4, 0.996f);
    /* 2-3.5 s: palm-mute chugs, fast attacks (transients) */
    for (int k = 0; k < 12; k++) pluck(di, 2 * SR + k * SR / 8, 82.41, 0.45f, SR / 16, 0.97f);
    /* 3.5-5 s: E5 power chord ringing out */
    pluck(di, 3 * SR + SR / 2, 82.41, 0.3f, SR * 3 / 2, 0.9995f);
    pluck(di, 3 * SR + SR / 2 + 40, 123.47, 0.3f, SR * 3 / 2, 0.9995f);
    pluck(di, 3 * SR + SR / 2 + 80, 164.81, 0.25f, SR * 3 / 2, 0.9995f);
    /* 5-6 s: silence (noise floor / denormal path) */
}

/* ---------- helpers ---------- */

static int read_file(const char* path, unsigned char** out, size_t* size)
{
    FILE* f = fopen(path, "rb");
    if (!f) return -1;
    fseek(f, 0, SEEK_END);
    long n = ftell(f);
    fseek(f, 0, SEEK_SET);
    /* 16-byte aligned so weights are 4-byte aligned as the reader requires */
    unsigned char* b = aligned_alloc(16, ((size_t)n + 15) & ~(size_t)15);
    if (!b || fread(b, 1, (size_t)n, f) != (size_t)n) { fclose(f); free(b); return -1; }
    fclose(f);
    *out = b; *size = (size_t)n;
    return 0;
}

static void write_wav(const char* path, const float* x, int n)
{
    FILE* f = fopen(path, "wb");
    if (!f) return;
    uint32_t data = (uint32_t)n * 4, riff = 36 + data, sr = SR, br = SR * 4, fmt = 16;
    uint16_t pcm = 3, ch = 1, ba = 4, bits = 32;
    fwrite("RIFF", 1, 4, f); fwrite(&riff, 4, 1, f); fwrite("WAVEfmt ", 1, 8, f);
    fwrite(&fmt, 4, 1, f); fwrite(&pcm, 2, 1, f); fwrite(&ch, 2, 1, f); fwrite(&sr, 4, 1, f);
    fwrite(&br, 4, 1, f); fwrite(&ba, 2, 1, f); fwrite(&bits, 2, 1, f);
    fwrite("data", 1, 4, f); fwrite(&data, 4, 1, f); fwrite(x, 4, (size_t)n, f);
    fclose(f);
}

static void run_engine(const float* in, float* out, int block)
{
    nam_a2lite_reset(&g_inst);
    nam_a2lite_prewarm(&g_inst);
    for (int i = 0; i < N; i += block) {
        int n = (N - i < block) ? N - i : block;
        const float* ip[1] = {in + i};
        float* op[1] = {out + i};
        nam_a2lite_process(&g_inst, ip, op, n);
    }
}

static double now_s(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return ts.tv_sec + ts.tv_nsec * 1e-9;
}

static double rms(const float* x, int a, int b)
{
    double s = 0;
    for (int i = a; i < b; i++) s += (double)x[i] * x[i];
    return sqrt(s / (b - a) + 1e-30);
}

/* ---------- main ---------- */

int main(int argc, char** argv)
{
    const char* wavdir = NULL;
    int first = 1;
    if (argc > 2 && strcmp(argv[1], "--wav") == 0) { wavdir = argv[2]; first = 3; }
    if (first >= argc) { fprintf(stderr, "usage: %s [--wav dir] capture.namb...\n", argv[0]); return 2; }

    float* di = malloc(sizeof(float) * N);
    float* y = malloc(sizeof(float) * N);
    float* y16 = malloc(sizeof(float) * N);
    float* y64 = malloc(sizeof(float) * N);
    double* refd = malloc(sizeof(double) * N);
    float* reff = malloc(sizeof(float) * N);
    make_di(di);

    printf("engine: %s   signal: %d s synthetic DI @ %d Hz\n\n", ENGINE_NAME, SECONDS, SR);
    printf("%-22s %10s %10s %9s %9s %10s %10s  %s\n",
           "capture", "ESR", "peak err", "dyn dB", "atk dB", "blk diff", "ns/sample", "result");

    int failures = 0;
    for (int a = first; a < argc; a++) {
        const char* path = argv[a];
        const char* name = strrchr(path, '/') ? strrchr(path, '/') + 1 : path;
        unsigned char* buf; size_t size;
        namb_model_t m;
        if (read_file(path, &buf, &size)) { printf("%-22s cannot read\n", name); failures++; continue; }
        namb_status_t st = namb_parse(buf, size, &m);
        if (st == NAMB_OK) st = namb_verify_crc(buf, size);
        if (st == NAMB_OK) st = namb_check_a2lite(&m);
        if (st != NAMB_OK) { printf("%-22s REJECTED: %s\n", name, namb_status_str(st)); failures++; free(buf); continue; }
        if (nam_a2lite_load_weights(&g_weights, m.weights, (int)m.weight_count) != 0) {
            printf("%-22s REJECTED: weight count\n", name); failures++; free(buf); continue;
        }
        nam_a2lite_init(&g_inst, &g_weights, &g_state);

        /* ground truth */
        a2_ref_t* ref = a2_ref_create(A2_REF_LITE_CHANNELS, m.weights, (int)m.weight_count);
        a2_ref_reset(ref);
        a2_ref_prewarm(ref);
        a2_ref_process(ref, di, refd, N);
        a2_ref_destroy(ref);
        for (int i = 0; i < N; i++) reff[i] = (float)refd[i];

        /* engine at 48-frame blocks (TONEX ONE codec callback size in OpenRig) */
        double t0 = now_s();
        run_engine(di, y, 48);
        double t1 = now_s();
        run_engine(di, y16, 16);
        run_engine(di, y64, 64);

        double num = 0, den = 0, peak = 0, blk = 0;
        for (int i = 0; i < N; i++) {
            double e = y[i] - refd[i];
            num += e * e; den += refd[i] * refd[i];
            if (fabs(e) > peak) peak = fabs(e);
            double d1 = fabs((double)y[i] - y16[i]), d2 = fabs((double)y[i] - y64[i]);
            if (d1 > blk) blk = d1;
            if (d2 > blk) blk = d2;
        }
        double esr = num / (den + 1e-30);

        /* dynamics: per-note output level in dB, engine vs reference (velocity ladder) */
        double dyn = 0;
        for (int k = 0; k < 8; k++) {
            int s0 = k * SR / 4, s1 = s0 + SR / 4;
            double d = fabs(20 * log10(rms(y, s0, s1) / rms(reff, s0, s1)));
            if (d > dyn) dyn = d;
        }
        /* transients: first 5 ms of each chug, engine vs reference */
        double atk = 0;
        for (int k = 0; k < 12; k++) {
            int s0 = 2 * SR + k * SR / 8, s1 = s0 + SR / 200;
            double d = fabs(20 * log10(rms(y, s0, s1) / rms(reff, s0, s1)));
            if (d > atk) atk = d;
        }
        double ns = (t1 - t0) * 1e9 / N;
        int ok = esr <= MAX_ESR && dyn <= MAX_DYN_DEV_DB && atk <= MAX_DYN_DEV_DB && blk <= MAX_BLOCK_DIFF;
        if (!ok) failures++;
        printf("%-22s %10.2e %10.2e %9.4f %9.4f %10.2e %10.1f  %s\n",
               name, esr, peak, dyn, atk, blk, ns, ok ? "PASS" : "FAIL");

        if (wavdir && a == first) {
            char p[1024];
            snprintf(p, sizeof p, "%s/di.wav", wavdir); write_wav(p, di, N);
            snprintf(p, sizeof p, "%s/reference.wav", wavdir); write_wav(p, reff, N);
            snprintf(p, sizeof p, "%s/%s.wav", wavdir, ENGINE_NAME); write_wav(p, y, N);
        }
        free(buf);
    }
    printf("\n%s: %d failure(s)\n", ENGINE_NAME, failures);
    return failures ? 1 : 0;
}
