/*
 * 44,1 kHz -> 48 kHz -> NAM A2-Lite -> 44,1 kHz, com FIR polifásico 160/147.
 * 44.1 kHz -> 48 kHz -> NAM A2-Lite -> 44.1 kHz with a 160/147 polyphase FIR.
 */
#include <string.h>

#include "amp_nam.h"
#include "nam_a2lite.h"
#include "namb_reader.h"
#include "resample_coefs.h" /* RS_TAPS_UP, RS_TAPS_DN, rs_up[160][..], rs_dn[147][..] */

#define L 160 /* 48000 / 300 */
#define M 147 /* 44100 / 300 */
#define UP_MAX ((AMP_NAM_BLOCK * L) / M + 2)
/* Two samples of extra latency keep the FIFO from running dry (checked by the test). */
#define FIFO_PRIME 2
#define FIFO_SIZE (2 * AMP_NAM_BLOCK)

/* Placement on the Ampero (empty for the emulator test): SLOW = cached SDRAM, for what does not fit the 6 KB AMP DTCM. */
#ifndef AMP_NAM_SLOW
#define AMP_NAM_SLOW
#endif

static nam_a2lite_t inst;
static nam_a2lite_weights_t weights AMP_NAM_SLOW;
static nam_a2lite_state_t state AMP_NAM_SLOW;

static float up_hist[RS_TAPS_UP - 1 + AMP_NAM_BLOCK];
static float dn_hist[RS_TAPS_DN - 1 + UP_MAX];
static uint32_t up_pos, dn_pos; /* next output time, in 1/L or 1/M input samples */
static float fifo[FIFO_SIZE];
static int fifo_n;
static float up_out[UP_MAX], nam_out[UP_MAX]; /* static: the DSP stack is only 2 KB */
int amp_nam_fifo_min, amp_nam_fifo_max; /* no initialised data: the Ampero loader only zeroes RAM */

int amp_nam_load(const void* namb, uint32_t size)
{
    namb_model_t m;
    if (namb_parse(namb, size, &m) != NAMB_OK || namb_check_a2lite(&m) != NAMB_OK)
        return -1;
    nam_a2lite_load_weights(&weights, m.weights, (int)m.weight_count);
    nam_a2lite_init(&inst, &weights, &state);
    nam_a2lite_reset(&inst);
    nam_a2lite_prewarm(&inst);
    memset(up_hist, 0, sizeof up_hist);
    memset(dn_hist, 0, sizeof dn_hist);
    up_pos = dn_pos = 0;
    memset(fifo, 0, sizeof fifo);
    fifo_n = FIFO_PRIME;
    amp_nam_fifo_min = 1 << 30;
    amp_nam_fifo_max = 0;
    return 0;
}

static int upsample(const float* in, float* out)
{
    float* x = up_hist + RS_TAPS_UP - 1;
    int n = 0;
    memcpy(x, in, AMP_NAM_BLOCK * sizeof(float));
    for (; up_pos < AMP_NAM_BLOCK * L; up_pos += M) {
        const float* c = rs_up[up_pos % L];
        const float* xs = x + up_pos / L;
        float acc = 0.f;
        for (int j = 0; j < RS_TAPS_UP; j++)
            acc += xs[-j] * c[j];
        out[n++] = acc;
    }
    up_pos -= AMP_NAM_BLOCK * L;
    memmove(up_hist, up_hist + AMP_NAM_BLOCK, (RS_TAPS_UP - 1) * sizeof(float));
    return n;
}

static int downsample(const float* in, int n48, float* out)
{
    float* x = dn_hist + RS_TAPS_DN - 1;
    int n = 0;
    memcpy(x, in, (size_t)n48 * sizeof(float));
    for (; dn_pos < (uint32_t)n48 * M; dn_pos += L) {
        const float* c = rs_dn[dn_pos % M];
        const float* xs = x + dn_pos / M;
        float acc = 0.f;
        for (int j = 0; j < RS_TAPS_DN; j++)
            acc += xs[-j] * c[j];
        out[n++] = acc;
    }
    dn_pos -= (uint32_t)n48 * M;
    memmove(dn_hist, dn_hist + n48, (RS_TAPS_DN - 1) * sizeof(float));
    return n;
}

void amp_nam_engine_only(const float* in, float* out, int n)
{
    const float* ip[1] = { in };
    float* op[1] = { out };
    nam_a2lite_process(&inst, ip, op, n);
}

void amp_nam_process(const float* in, float* out)
{
    float* a = up_out;
    float* b = nam_out;
    int n48 = upsample(in, a);
    for (int s = 0; s < n48; s += NAM_A2LITE_MAX_BUFFER_SIZE) {
        int k = n48 - s < NAM_A2LITE_MAX_BUFFER_SIZE ? n48 - s : NAM_A2LITE_MAX_BUFFER_SIZE;
        amp_nam_engine_only(a + s, b + s, k);
    }
    fifo_n += downsample(b, n48, fifo + fifo_n);
    if (fifo_n < amp_nam_fifo_min) amp_nam_fifo_min = fifo_n;
    if (fifo_n > amp_nam_fifo_max) amp_nam_fifo_max = fifo_n;
    /* ponytail: an underrun plays stale samples instead of crashing; the test checks fifo_min >= 64. */
    if (fifo_n < AMP_NAM_BLOCK)
        fifo_n = AMP_NAM_BLOCK;
    memcpy(out, fifo, AMP_NAM_BLOCK * sizeof(float));
    fifo_n -= AMP_NAM_BLOCK;
    memmove(fifo, fifo + AMP_NAM_BLOCK, (size_t)fifo_n * sizeof(float));
}
