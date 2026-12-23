// SPDX-License-Identifier: GPL-3.0-or-later
#include "elrs_lora.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <stdint.h>
#include "ddc_taps.h"
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#include "esp_heap_caps.h"
#define HOT IRAM_ATTR
#else
#define HOT
#endif

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

typedef struct { float r, i; } cf;

uint32_t (*elrs_lora_now_us)(void) = 0;
bool elrs_mirror;
int elrs_prof_mode;          /* profiling (float DDC): 1 = stop after stage 1, 2 = read+mix only */
volatile int32_t elrs_prof_sink;
// Optional split input: samples [split, n) are read from iq_hi[0..] instead of iq[2*split..]
static const int8_t *iq_hi; static int iq_split = 1 << 30;
void elrs_lora_set_split(const int8_t *hi, int split) { iq_hi = hi; iq_split = hi ? split : (1 << 30); }
static uint32_t now_us(void) { return elrs_lora_now_us ? elrs_lora_now_us() : 0; }

// ---------------------------------------------------------------------------
// Static working memory
// ---------------------------------------------------------------------------
#ifndef ELRS_FIXED
static cf *ch_buf;          // channelised signal at 1.625 MS/s (heap)
#else
#define ch_buf ((const void *)0)
#endif
static cf *fft_bufs[2];  /* per-core FFT scratch, 128 entries each (two cores may decode at once) */
int (*elrs_lora_core_id)(void) = 0;
#define fft_buf (fft_bufs[elrs_lora_core_id ? (elrs_lora_core_id() & 1) : 0])
static cf *ref_up, *ref_dn;   /* 128 each */
/* Large working arrays live on the heap: the C3 and S3 reserve SRAM right after .bss for RF dumps. */
static void mem_init(void) {
    if (fft_bufs[0]) return;
    fft_bufs[0] = (cf *)aligned_alloc(16, sizeof(cf) * 128);   /* S3 esp-dsp SIMD FFT needs 16-byte alignment */
    fft_bufs[1] = (cf *)aligned_alloc(16, sizeof(cf) * 128);
    ref_up = (cf *)malloc(sizeof(cf) * 128);
    ref_dn = (cf *)malloc(sizeof(cf) * 128);
#ifndef ELRS_FIXED
#if defined(ELRS_CHBUF_PSRAM) && defined(ESP_PLATFORM)
    ch_buf = (cf *)heap_caps_malloc(sizeof(cf) * ELRS_MAX_CH_SAMP, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
#elif defined(ELRS_CHBUF_ADDR)
    ch_buf = (cf *)ELRS_CHBUF_ADDR;   /* platform-reserved SRAM (S3: unused ring bank in burst mode) */
#else
    ch_buf = (cf *)malloc(sizeof(cf) * ELRS_MAX_CH_SAMP);
#endif
#endif
}
static float grid_pu[ELRS_MAX_CH_SAMP / 8 + 8], grid_pd[ELRS_MAX_CH_SAMP / 8 + 8];
static int ref_sf = -1;

// 1024-entry sine table, phase as uint32 turns (2^32 = 2*pi)
#define LUT_BITS 10
#ifdef ELRS_FIXED
#define ELRS_CH_BYTES (ELRS_MAX_CH_SAMP * 4)
#else
#define ELRS_CH_BYTES (ELRS_MAX_CH_SAMP * 8)
#endif
static float *sin_lut;   /* heap: keeps .bss small (C3 reserves SRAM for RF dumps) */
static bool lut_ready;
static void lut_init(void) {
    if (!sin_lut) sin_lut = (float *)malloc(sizeof(float) << LUT_BITS);
    for (int i = 0; i < (1 << LUT_BITS); i++) sin_lut[i] = (float)sin(2.0 * M_PI * i / (1 << LUT_BITS));
    lut_ready = true;
}
static inline void cis(uint32_t ph, float *c, float *s) {
    uint32_t i = ph >> (32 - LUT_BITS);
    *s = sin_lut[i];
    *c = sin_lut[(i + (1u << (LUT_BITS - 2))) & ((1u << LUT_BITS) - 1)];
}

int elrs_lora_static_bytes(void) {
    return (int)((1 << LUT_BITS) * 2 + (int)(sizeof(float) << LUT_BITS) + (int)(ELRS_MAX_CH_SAMP * (sizeof(float) * 2)) * 0 + ELRS_CH_BYTES + (int)(3 * 128 * sizeof(cf)) +
                 sizeof grid_pu + sizeof grid_pd + sizeof s2_taps + sizeof s3_taps);
}

// ---------------------------------------------------------------------------
// FFT (radix-2, in place, n <= 128)
// ---------------------------------------------------------------------------
#if defined(ESP_PLATFORM) && !defined(ELRS_NO_DSP)
#include "dsps_fft2r.h"
static bool dsp_ready;
static void fft(cf *a, int n) {
    if (!dsp_ready) { dsps_fft2r_init_fc32(NULL, 128); dsp_ready = true; }
    dsps_fft2r_fc32((float *)a, n);
    dsps_bit_rev_fc32((float *)a, n);
}
#else
static cf tw[64];   // n/2 for n <= 128
static int tw_n;
static void fft(cf *a, int n) {
    if (tw_n != n) {
        for (int k = 0; k < n / 2; k++) { tw[k].r = (float)cos(-2.0 * M_PI * k / n); tw[k].i = (float)sin(-2.0 * M_PI * k / n); }
        tw_n = n;
    }
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { cf t = a[i]; a[i] = a[j]; a[j] = t; }
    }
    for (int len = 2; len <= n; len <<= 1) {
        int tstep = n / len;
        for (int i = 0; i < n; i += len) {
            for (int k = 0; k < len / 2; k++) {
                cf w = tw[k * tstep];
                cf u = a[i + k], v = a[i + k + len / 2];
                cf t = {v.r * w.r - v.i * w.i, v.r * w.i + v.i * w.r};
                a[i + k].r = u.r + t.r; a[i + k].i = u.i + t.i;
                a[i + k + len / 2].r = u.r - t.r; a[i + k + len / 2].i = u.i - t.i;
            }
        }
    }
}

#endif

static void make_refs(int sf) {
    if (ref_sf == sf) return;
    int M = 1 << sf, N = 2 * M;
    for (int n = 0; n < N; n++) {
        double u = n / 2.0;
        double ph = 2.0 * M_PI * (u * u / (2.0 * M) - u / 2.0);
        ref_up[n].r = (float)cos(ph); ref_up[n].i = (float)sin(ph);
        ref_dn[n].r = ref_up[n].r;    ref_dn[n].i = -ref_up[n].i;
    }
    ref_sf = sf;
}

#ifndef ELRS_FIXED
// Dechirp the symbol window at y[start] with ref, fold the 2x-oversampled spectrum into pw[0..M-1].
// Returns peak bin; *ratio = peak / mean.
volatile unsigned elrs_fft_calls;
#if defined(ESP_PLATFORM) && !defined(ELRS_NO_DSP)
#define FFT_BITREV_IN_READ 1   /* esp-dsp leaves bins bit-reversed: read them through an index table */
#endif
static uint8_t brev_p[64], brev_q[64]; static int brev_sf = -1;
static void brev_init(int sf) {
    int M = 1 << sf, N = 2 * M, bits = sf + 1;
    for (int k = 0; k < M; k++) {
        int a = k, b = N - M + k, ra = 0, rb = 0;
        for (int i = 0; i < bits; i++) { ra |= ((a >> i) & 1) << (bits - 1 - i); rb |= ((b >> i) & 1) << (bits - 1 - i); }
#ifdef FFT_BITREV_IN_READ
        brev_p[k] = (uint8_t)ra; brev_q[k] = (uint8_t)rb;
#else
        brev_p[k] = (uint8_t)a; brev_q[k] = (uint8_t)b;
#endif
    }
    brev_sf = sf;
}
static int sc_k2; static float sc_r2;   /* runner-up bin and its power relative to the best */
static HOT int sym_fft(const cf *y, int ny, int start, int sf, const cf *ref, float *ratio) {
    elrs_fft_calls++;
    int M = 1 << sf, N = 2 * M;
    if (start < 0 || start + N > ny) { *ratio = 0; return -1; }
    if (brev_sf != sf) brev_init(sf);
    cf *restrict fb = fft_buf;                 /* per-core scratch, looked up once */
    const cf *restrict ys = y + start;
    for (int n = 0; n < N; n++) {
        float ar = ys[n].r, ai = ys[n].i, br = ref[n].r, bi = ref[n].i;
        fb[n].r = ar * br - ai * bi;
        fb[n].i = ar * bi + ai * br;
    }
#ifdef FFT_BITREV_IN_READ
    if (!dsp_ready) { dsps_fft2r_init_fc32(NULL, 128); dsp_ready = true; }
    dsps_fft2r_fc32((float *)fb, N);           /* no bit-reverse pass: brev_* tables map the bins */
#else
    fft(fb, N);
#endif
    float sum = 0, best = -1, sec = -1; int bk = 0, sk = 0;
    for (int k = 0; k < M; k++) {
        cf p = fb[brev_p[k]], q = fb[brev_q[k]];
        float v = p.r * p.r + p.i * p.i + q.r * q.r + q.i * q.i;
        sum += v;
        if (v > best) { sec = best; sk = bk; best = v; bk = k; }
        else if (v > sec) { sec = v; sk = k; }
    }
    *ratio = best / (sum / M + 1e-12f);
    sc_k2 = sk; sc_r2 = sec / (best + 1e-12f);
    return bk;
}
/* One sample per chip: dechirp every second 1.625 MS/s sample with every second reference sample, M-point FFT.
   Bin k equals the 2x fold index k, so callers are unchanged. ~Half the work of sym_fft(ref_dn). */
static cf ref1_dn[64]; static int ref1_sf = -1; static uint8_t brev1[64];
__attribute__((unused)) static HOT int symx(const cf *y, int ny, int start, int sf, float *ratio) {
    int M = 1 << sf, N = 2 * M;
    if (start < 0 || start + N > ny) { *ratio = 0; return -1; }
    if (ref1_sf != sf) {
        for (int n = 0; n < M; n++) ref1_dn[n] = ref_dn[2 * n];
        for (int k = 0; k < M; k++) {
            int r = 0;
            for (int b = 0; b < sf; b++) r |= ((k >> b) & 1) << (sf - 1 - b);
#ifdef FFT_BITREV_IN_READ
            brev1[k] = (uint8_t)r;
#else
            brev1[k] = (uint8_t)k; (void)r;
#endif
        }
        ref1_sf = sf;
    }
    cf *restrict fb = fft_buf;
    const cf *restrict ys = y + start;
    for (int n = 0; n < M; n++) {
        float ar = ys[2 * n].r, ai = ys[2 * n].i, br = ref1_dn[n].r, bi = ref1_dn[n].i;
        fb[n].r = ar * br - ai * bi;
        fb[n].i = ar * bi + ai * br;
    }
#ifdef FFT_BITREV_IN_READ
    if (!dsp_ready) { dsps_fft2r_init_fc32(NULL, 128); dsp_ready = true; }
    dsps_fft2r_fc32((float *)fb, M);
#else
    fft(fb, M);
#endif
    float sum = 0, best = -1; int bk = 0;
    for (int k = 0; k < M; k++) {
        cf p = fb[brev1[k]];
        float v = p.r * p.r + p.i * p.i;
        sum += v;
        if (v > best) { best = v; bk = k; }
    }
    *ratio = best / (sum / M + 1e-12f);
    return bk;
}

// ---------------------------------------------------------------------------
// Channelisation: mix by -offset and resample 16 MS/s -> 1.625 MS/s
// ---------------------------------------------------------------------------
// Three stages: mix + triangular (2x boxcar-4) decimate 16->4 MS/s, 16-tap FIR 4->2 MS/s,
// 13/16 polyphase 2->1.625 MS/s (2 samples per chip at BW 812.5 kHz). Streaming, small rings.
static int16_t *isin_lut;   // Q14 (heap)
static bool ilut_ready;
/* Stage-1 output for block k (inputs 4k..4k+3) equals W'_k + 4*B_{k-1} - W'_{k-1} with B = block sum and
   W' = 4x0+3x1+2x2+x3: the same 7-tap triangle (1,2,3,4,3,2,1) without a ring buffer. ELRS channel offsets lie on a
   200 kHz grid, so the mixer repeats every 80 samples at 16 MS/s and comes from a per-call table. */
#ifdef ELRS_DDC_REFTEST
static int channelise(const int8_t *iq, int n, float off_hz, bool inv);
static int channelise_ref(const int8_t *iq, int n, float off_hz, bool inv) {
    if (!lut_ready) lut_init();
    if (!ilut_ready) {
        if (!isin_lut) isin_lut = (int16_t *)malloc(sizeof(int16_t) << LUT_BITS);
        for (int i = 0; i < (1 << LUT_BITS); i++) isin_lut[i] = (int16_t)lrintf(16384.0f * sin_lut[i]);
        ilut_ready = true;
    }
    uint32_t dph = (uint32_t)(int32_t)lrintf(-off_hz / ELRS_FS_IN * 4294967296.0f);
    int qs = inv ? 1 : -1;  // CAP16 stores -Q; inverted IQ = conjugate
    // stage 1 in integers: mixer (int8 x Q14) and triangular 7-tap decimate-by-4
    int32_t r1r[8], r1i[8];
    cf r2[16], r3[16];
    uint32_t ph = 0;
    int c4 = 0; long n2 = 0, m = 0; int out = 0;
    const float s1 = 1.0f / (16384.0f * 16.0f);
    const uint32_t qmask = (1u << LUT_BITS) - 1, qoff = 1u << (LUT_BITS - 2);
    const int8_t *src = iq;
    for (int i = 0; i < n; i++) {
        uint32_t li = ph >> (32 - LUT_BITS); ph += dph;
        int32_t sn = isin_lut[li], c = isin_lut[(li + qoff) & qmask];
        if (i == iq_split) src = iq_hi - 2 * iq_split;
        int32_t xr = src[2 * i], xi = qs * src[2 * i + 1];
        r1r[i & 7] = xr * c - xi * sn;
        r1i[i & 7] = xr * sn + xi * c;
        if ((i & 3) != 3 || i < 6) continue;
        int32_t ar = r1r[i & 7] + r1r[(i - 6) & 7] + 2 * (r1r[(i - 1) & 7] + r1r[(i - 5) & 7]) +
                     3 * (r1r[(i - 2) & 7] + r1r[(i - 4) & 7]) + 4 * r1r[(i - 3) & 7];
        int32_t ai = r1i[i & 7] + r1i[(i - 6) & 7] + 2 * (r1i[(i - 1) & 7] + r1i[(i - 5) & 7]) +
                     3 * (r1i[(i - 2) & 7] + r1i[(i - 4) & 7]) + 4 * r1i[(i - 3) & 7];
        r2[c4 & 15].r = (float)ar * s1; r2[c4 & 15].i = (float)ai * s1; c4++;
        if ((c4 & 1) || c4 < S2_TAPS) continue;
        float a0r = 0, a0i = 0, a1r = 0, a1i = 0;   // two accumulators: shorter FPU dependency chains
        for (int j = 0; j < S2_TAPS; j += 2) {
            cf v = r2[(c4 - 1 - j) & 15], w = r2[(c4 - 2 - j) & 15];
            a0r += s2_taps[j] * v.r; a0i += s2_taps[j] * v.i;
            a1r += s2_taps[j + 1] * w.r; a1i += s2_taps[j + 1] * w.i;
        }
        r3[n2 & 15].r = a0r + a1r; r3[n2 & 15].i = a0i + a1i; n2++;
        for (;;) {
            long up = m * S3_DOWN;
            long n0 = up / S3_UP; int p = (int)(up % S3_UP);
            if (n0 > n2 - 1) break;
            m++;
            if (n0 < S3_TAPS - 1) continue;
            float b0r = 0, b0i = 0, b1r = 0, b1i = 0;
            const float *tp = s3_taps[p];
            for (int j = 0; j < S3_TAPS; j += 2) {
                cf v = r3[(n0 - j) & 15], w = r3[(n0 - j - 1) & 15];
                b0r += tp[j] * v.r; b0i += tp[j] * v.i;
                b1r += tp[j + 1] * w.r; b1i += tp[j + 1] * w.i;
            }
            if (out < ELRS_MAX_CH_SAMP) { ch_buf[out].r = b0r + b1r; ch_buf[out].i = b0i + b1i; out++; }
        }
    }
    return out;
}
int elrs_ddc_reftest(const int8_t *iq, int n, float off, int inv, double *maxdiff) {
    mem_init(); int a = channelise_ref(iq, n, off, inv); static cf ref[ELRS_MAX_CH_SAMP]; memcpy(ref, ch_buf, sizeof(cf) * a);
    int b = channelise(iq, n, off, inv); double md = 0; for (int k = 0; k < a && k < b; k++) { double d = fabs(ref[k].r - ch_buf[k].r) + fabs(ref[k].i - ch_buf[k].i); if (d > md) md = d; }
    *maxdiff = md; return a == b ? a : -1;
}
#endif
#define MIX_PERIOD 80
/* words != NULL: read raw ESP-SDR dump words (I = bits 2..9, -Q = bits 12..19) instead of packed int8 pairs */
static HOT int channelise_src(const int8_t *iq, const uint32_t *words, int n, float off_hz, bool inv, cf *dst) {
    if (!lut_ready) lut_init();
    const float mirror = elrs_mirror ? -1.f : 1.f;
    if (!ilut_ready) {
        if (!isin_lut) isin_lut = (int16_t *)malloc(sizeof(int16_t) << LUT_BITS);
        for (int i = 0; i < (1 << LUT_BITS); i++) isin_lut[i] = (int16_t)lrintf(16384.0f * sin_lut[i]);
        ilut_ready = true;
    }
    uint32_t dph = (uint32_t)(int32_t)lrintf(-off_hz / ELRS_FS_IN * 4294967296.0f);
    int qs = inv ? 1 : -1;  // CAP16 stores -Q; inverted IQ = conjugate
    const uint32_t qmask = (1u << LUT_BITS) - 1, qoff = 1u << (LUT_BITS - 2);
    /* mixer table: exact for offsets on the 200 kHz grid, otherwise fall back to per-sample phase */
    float grid = off_hz / 200000.0f;
    bool periodic = fabsf(grid - rintf(grid)) < 1e-4f;
    int16_t mc[MIX_PERIOD], ms[MIX_PERIOD];   /* local: channelise may run on both cores */
    if (periodic) {
        uint32_t ph = 0;
        for (int k = 0; k < MIX_PERIOD; k++) {
            uint32_t li = ph >> (32 - LUT_BITS); ph += dph;
            ms[k] = isin_lut[li]; mc[k] = isin_lut[(li + qoff) & qmask];
        }
    }
    /* stage 2/3 windows: each sample is written twice (k and k+16) so the newest 16 are contiguous */
    float r2r[32], r2i[32], r3r[32], r3i[32];
    int p3 = 0; long n0 = -1;   /* stage-3 polyphase state: output m uses input n0 = floor(16m/13), phase p3 = 16m mod 13 */
    uint32_t ph = 0;
    int c4 = 0; long n2 = 0; int out = 0;
    const float s1 = 1.0f / (16384.0f * 16.0f);
    int32_t pwr = 0, pwi = 0, pbr = 0, pbi = 0;   /* previous block W' and B */
    int t = 0;                                     /* index into the mixer table */
    const bool aligned = ((uintptr_t)iq & 3u) == 0;
    for (int i0 = 0; i0 + 3 < n; i0 += 4) {
        int32_t xr[4], xi[4];
        if (words) {
            for (int q = 0; q < 4; q++) {
                uint32_t w = words[i0 + q];
                xr[q] = (int8_t)(uint8_t)(w >> 2); xi[q] = qs * (int8_t)(uint8_t)(w >> 12);
            }
        } else if (i0 + 3 < iq_split && aligned) {
            /* two 32-bit loads instead of eight byte loads (slow SRAM banks on C3/S3); little endian */
            const uint32_t *w = (const uint32_t *)(const void *)(iq + 2 * i0);
            uint32_t w0 = w[0], w1 = w[1];
            xr[0] = (int8_t)w0; xi[0] = qs * (int8_t)(w0 >> 8); xr[1] = (int8_t)(w0 >> 16); xi[1] = qs * (int8_t)(w0 >> 24);
            xr[2] = (int8_t)w1; xi[2] = qs * (int8_t)(w1 >> 8); xr[3] = (int8_t)(w1 >> 16); xi[3] = qs * (int8_t)(w1 >> 24);
        } else if (i0 + 3 < iq_split) {
            const int8_t *p = iq + 2 * i0;
            xr[0] = p[0]; xi[0] = qs * p[1]; xr[1] = p[2]; xi[1] = qs * p[3];
            xr[2] = p[4]; xi[2] = qs * p[5]; xr[3] = p[6]; xi[3] = qs * p[7];
        } else {
            for (int q = 0; q < 4; q++) {
                int i = i0 + q;
                const int8_t *p = i < iq_split ? iq + 2 * i : iq_hi + 2 * (i - iq_split);
                xr[q] = p[0]; xi[q] = qs * p[1];
            }
        }
        int32_t mr[4], mi[4];
        if (periodic) {
            for (int q = 0; q < 4; q++) {
                int32_t c = mc[t + q], sn = ms[t + q];
                mr[q] = xr[q] * c - xi[q] * sn; mi[q] = xr[q] * sn + xi[q] * c;
            }
            t += 4; if (t == MIX_PERIOD) t = 0;
        } else {
            for (int q = 0; q < 4; q++) {
                uint32_t li = ph >> (32 - LUT_BITS); ph += dph;
                int32_t sn = isin_lut[li], c = isin_lut[(li + qoff) & qmask];
                mr[q] = xr[q] * c - xi[q] * sn; mi[q] = xr[q] * sn + xi[q] * c;
            }
        }
        int32_t br = mr[0] + mr[1] + mr[2] + mr[3], bi = mi[0] + mi[1] + mi[2] + mi[3];
        int32_t wr = 4 * mr[0] + 3 * mr[1] + 2 * mr[2] + mr[3], wi = 4 * mi[0] + 3 * mi[1] + 2 * mi[2] + mi[3];
        if (elrs_prof_mode == 2) { elrs_prof_sink += xr[0] + xi[3]; continue; }
        bool first = i0 == 0;
        int32_t ar = wr + 4 * pbr - pwr, ai = wi + 4 * pbi - pwi;
        pwr = wr; pwi = wi; pbr = br; pbi = bi;
        if (first) continue;   /* the original filter starts at input 7, i.e. after block 1 */
        if (elrs_prof_mode == 1) { elrs_prof_sink += ar + ai; continue; }
        {
            int q2 = c4 & 15; float vr = (float)ar * s1, vi = (float)ai * s1;
            r2r[q2] = r2r[q2 + 16] = vr; r2i[q2] = r2i[q2 + 16] = vi; c4++;
        }
        if ((c4 & 1) || c4 < S2_TAPS) continue;
        {
            /* window w[k], k = 0..15 oldest..newest = r2[c4-16 .. c4-1]; s2 taps are symmetric */
            const float *wr2 = &r2r[c4 & 15], *wi2 = &r2i[c4 & 15];
            float a0r = 0, a0i = 0, a1r = 0, a1i = 0;
            for (int k = 0; k < S2_TAPS; k += 2) {
                a0r += s2_taps[k] * wr2[k]; a0i += s2_taps[k] * wi2[k];
                a1r += s2_taps[k + 1] * wr2[k + 1]; a1i += s2_taps[k + 1] * wi2[k + 1];
            }
            int q3 = (int)(n2 & 15);
            r3r[q3] = r3r[q3 + 16] = a0r + a1r; r3i[q3] = r3i[q3 + 16] = a0i + a1i; n2++;
        }
        if (n0 < 0) { n0 = 0; p3 = 0; }
        while (n0 <= n2 - 1) {
            if (n0 >= S3_TAPS - 1) {
                /* taps tp[j] apply to r3[n0 - j]; window base b: r3[n0-11 .. n0] contiguous at r3?[b .. b+11] */
                const float *tp = s3_taps[p3];
                int b = (int)((n0 - (S3_TAPS - 1)) & 15);
                const float *wr3 = &r3r[b], *wi3 = &r3i[b];
                float b0r = 0, b0i = 0, b1r = 0, b1i = 0;
                for (int j = 0; j < S3_TAPS; j += 2) {
                    int k = S3_TAPS - 1 - j;
                    b0r += tp[j] * wr3[k]; b0i += tp[j] * wi3[k];
                    b1r += tp[j + 1] * wr3[k - 1]; b1i += tp[j + 1] * wi3[k - 1];
                }
                if (out < ELRS_MAX_CH_SAMP) { dst[out].r = b0r + b1r; dst[out].i = mirror * (b0i + b1i); out++; }
            }
            /* next output: 16m/13 advances by 1 + 3/13 */
            n0 += 1; p3 += S3_DOWN - S3_UP;
            if (p3 >= S3_UP) { p3 -= S3_UP; n0++; }
        }
    }
    return out;
}
/* Stage 1 only (mix + triangular decimate-by-4), output int16 I/Q pairs scaled >> 11 (as the integer path). */
static HOT int stage1_src(const int8_t *iq, const uint32_t *words, int n, float off_hz, bool inv, int16_t *dst) {
    if (!lut_ready) lut_init();
    if (!ilut_ready) {
        if (!isin_lut) isin_lut = (int16_t *)malloc(sizeof(int16_t) << LUT_BITS);
        for (int i = 0; i < (1 << LUT_BITS); i++) isin_lut[i] = (int16_t)lrintf(16384.0f * sin_lut[i]);
        ilut_ready = true;
    }
    uint32_t dph = (uint32_t)(int32_t)lrintf(-off_hz / ELRS_FS_IN * 4294967296.0f);
    int qs = inv ? 1 : -1;  // CAP16 stores -Q; inverted IQ = conjugate
    const uint32_t qmask = (1u << LUT_BITS) - 1, qoff = 1u << (LUT_BITS - 2);
    /* mixer table: exact for offsets on the 200 kHz grid, otherwise fall back to per-sample phase */
    float grid = off_hz / 200000.0f;
    bool periodic = fabsf(grid - rintf(grid)) < 1e-4f;
    int16_t mc[MIX_PERIOD], ms[MIX_PERIOD];   /* local: channelise may run on both cores */
    if (periodic) {
        uint32_t ph = 0;
        for (int k = 0; k < MIX_PERIOD; k++) {
            uint32_t li = ph >> (32 - LUT_BITS); ph += dph;
            ms[k] = isin_lut[li]; mc[k] = isin_lut[(li + qoff) & qmask];
        }
    }
    uint32_t ph = 0;
    int out = 0;
    int32_t pwr = 0, pwi = 0, pbr = 0, pbi = 0;   /* previous block W' and B */
    int t = 0;                                     /* index into the mixer table */
    const bool aligned = ((uintptr_t)iq & 3u) == 0;
    for (int i0 = 0; i0 + 3 < n; i0 += 4) {
        int32_t xr[4], xi[4];
        if (words) {
            for (int q = 0; q < 4; q++) {
                uint32_t w = words[i0 + q];
                xr[q] = (int8_t)(uint8_t)(w >> 2); xi[q] = qs * (int8_t)(uint8_t)(w >> 12);
            }
        } else if (i0 + 3 < iq_split && aligned) {
            /* two 32-bit loads instead of eight byte loads (slow SRAM banks on C3/S3); little endian */
            const uint32_t *w = (const uint32_t *)(const void *)(iq + 2 * i0);
            uint32_t w0 = w[0], w1 = w[1];
            xr[0] = (int8_t)w0; xi[0] = qs * (int8_t)(w0 >> 8); xr[1] = (int8_t)(w0 >> 16); xi[1] = qs * (int8_t)(w0 >> 24);
            xr[2] = (int8_t)w1; xi[2] = qs * (int8_t)(w1 >> 8); xr[3] = (int8_t)(w1 >> 16); xi[3] = qs * (int8_t)(w1 >> 24);
        } else if (i0 + 3 < iq_split) {
            const int8_t *p = iq + 2 * i0;
            xr[0] = p[0]; xi[0] = qs * p[1]; xr[1] = p[2]; xi[1] = qs * p[3];
            xr[2] = p[4]; xi[2] = qs * p[5]; xr[3] = p[6]; xi[3] = qs * p[7];
        } else {
            for (int q = 0; q < 4; q++) {
                int i = i0 + q;
                const int8_t *p = i < iq_split ? iq + 2 * i : iq_hi + 2 * (i - iq_split);
                xr[q] = p[0]; xi[q] = qs * p[1];
            }
        }
        int32_t mr[4], mi[4];
        if (periodic) {
            for (int q = 0; q < 4; q++) {
                int32_t c = mc[t + q], sn = ms[t + q];
                mr[q] = xr[q] * c - xi[q] * sn; mi[q] = xr[q] * sn + xi[q] * c;
            }
            t += 4; if (t == MIX_PERIOD) t = 0;
        } else {
            for (int q = 0; q < 4; q++) {
                uint32_t li = ph >> (32 - LUT_BITS); ph += dph;
                int32_t sn = isin_lut[li], c = isin_lut[(li + qoff) & qmask];
                mr[q] = xr[q] * c - xi[q] * sn; mi[q] = xr[q] * sn + xi[q] * c;
            }
        }
        int32_t br = mr[0] + mr[1] + mr[2] + mr[3], bi = mi[0] + mi[1] + mi[2] + mi[3];
        int32_t wr = 4 * mr[0] + 3 * mr[1] + 2 * mr[2] + mr[3], wi = 4 * mi[0] + 3 * mi[1] + 2 * mi[2] + mi[3];
        bool first = i0 == 0;
        int32_t ar = wr + 4 * pbr - pwr, ai = wi + 4 * pbi - pwi;
        pwr = wr; pwi = wi; pbr = br; pbi = bi;
        if (first) continue;
        int32_t sr = ar >> 11, si = ai >> 11;
        if (sr > 32767) sr = 32767; else if (sr < -32768) sr = -32768;
        if (si > 32767) si = 32767; else if (si < -32768) si = -32768;
        dst[2 * out] = (int16_t)sr; dst[2 * out + 1] = (int16_t)si; out++;
    }
    return out;
}
/* Stages 2+3 from stage-1 int16 pairs (m samples at 4 MS/s) into the 1.625 MS/s channel buffer. */
static HOT int stage23(const int16_t *s1v, int m1, cf *dst) {
    float r2r[32], r2i[32], r3r[32], r3i[32];
    int p3 = 0; long n0 = -1, n2 = 0; int c4 = 0, out = 0;
    const float sc = 2048.0f / (16384.0f * 16.0f);   /* undo the >> 11, then the float path's scale */
    for (int q = 0; q < m1; q++) {
        {
            int q2 = c4 & 15; float vr = (float)s1v[2 * q] * sc, vi = (float)s1v[2 * q + 1] * sc;
            r2r[q2] = r2r[q2 + 16] = vr; r2i[q2] = r2i[q2 + 16] = vi; c4++;
        }
        if ((c4 & 1) || c4 < S2_TAPS) continue;
        {
            /* window w[k], k = 0..15 oldest..newest = r2[c4-16 .. c4-1]; s2 taps are symmetric */
            const float *wr2 = &r2r[c4 & 15], *wi2 = &r2i[c4 & 15];
            float a0r = 0, a0i = 0, a1r = 0, a1i = 0;
            for (int k = 0; k < S2_TAPS; k += 2) {
                a0r += s2_taps[k] * wr2[k]; a0i += s2_taps[k] * wi2[k];
                a1r += s2_taps[k + 1] * wr2[k + 1]; a1i += s2_taps[k + 1] * wi2[k + 1];
            }
            int q3 = (int)(n2 & 15);
            r3r[q3] = r3r[q3 + 16] = a0r + a1r; r3i[q3] = r3i[q3 + 16] = a0i + a1i; n2++;
        }
        if (n0 < 0) { n0 = 0; p3 = 0; }
        while (n0 <= n2 - 1) {
            if (n0 >= S3_TAPS - 1) {
                /* taps tp[j] apply to r3[n0 - j]; window base b: r3[n0-11 .. n0] contiguous at r3?[b .. b+11] */
                const float *tp = s3_taps[p3];
                int b = (int)((n0 - (S3_TAPS - 1)) & 15);
                const float *wr3 = &r3r[b], *wi3 = &r3i[b];
                float b0r = 0, b0i = 0, b1r = 0, b1i = 0;
                for (int j = 0; j < S3_TAPS; j += 2) {
                    int k = S3_TAPS - 1 - j;
                    b0r += tp[j] * wr3[k]; b0i += tp[j] * wi3[k];
                    b1r += tp[j + 1] * wr3[k - 1]; b1i += tp[j + 1] * wi3[k - 1];
                }
                if (out < ELRS_MAX_CH_SAMP) { dst[out].r = b0r + b1r; dst[out].i = elrs_mirror ? -(b0i + b1i) : b0i + b1i; out++; }
            }
            /* next output: 16m/13 advances by 1 + 3/13 */
            n0 += 1; p3 += S3_DOWN - S3_UP;
            if (p3 >= S3_UP) { p3 -= S3_UP; n0++; }
        }
    }
    return out;
}
static int channelise_to(const int8_t *iq, int n, float off_hz, bool inv, cf *dst) { return channelise_src(iq, NULL, n, off_hz, inv, dst); }
static int channelise(const int8_t *iq, int n, float off_hz, bool inv) { return channelise_to(iq, n, off_hz, inv, ch_buf); }

#else  /* ELRS_FIXED: integer DDC and FFT for cores without an FPU (ESP32-C3/C6/C5) */

typedef struct { int16_t r, i; } cq;
static cq *ch_q;   /* heap, see sin_lut */
static int32_t fq_r[128], fq_i[128];
static int16_t rq_r[128], rq_i[128];       // Q14 upchirp reference (downchirp = conjugate)
static int16_t twq_r[64], twq_i[64];       // Q14 twiddles
static int twq_n, rq_sf = -1;
static int16_t isin_lut[1 << LUT_BITS];    // Q14
static bool ilut_ready;
static int16_t s2q[S2_TAPS];               // Q15
static int16_t s3q[S3_UP][S3_TAPS];        // Q14
static bool tq_ready;

static void fixed_tables(void) {
    if (!lut_ready) lut_init();
    if (!ch_q) ch_q = (cq *)malloc(sizeof(cq) * ELRS_MAX_CH_SAMP);
    if (!ilut_ready) { for (int i = 0; i < (1 << LUT_BITS); i++) isin_lut[i] = (int16_t)lrintf(16384.0f * sin_lut[i]); ilut_ready = true; }
    if (!tq_ready) {
        for (int j = 0; j < S2_TAPS; j++) s2q[j] = (int16_t)lrintf(s2_taps[j] * 16.0f * 32768.0f);
        for (int p = 0; p < S3_UP; p++) for (int j = 0; j < S3_TAPS; j++) s3q[p][j] = (int16_t)lrintf(s3_taps[p][j] * 16384.0f);
        tq_ready = true;
    }
}
static void fixed_init(int sf, int n) {
    if (!lut_ready) lut_init();
    if (!ilut_ready) { for (int i = 0; i < (1 << LUT_BITS); i++) isin_lut[i] = (int16_t)lrintf(16384.0f * sin_lut[i]); ilut_ready = true; }
    if (!tq_ready) {
        for (int j = 0; j < S2_TAPS; j++) s2q[j] = (int16_t)lrintf(s2_taps[j] * 16.0f * 32768.0f);  // undo the /16 of the float path
        for (int p = 0; p < S3_UP; p++) for (int j = 0; j < S3_TAPS; j++) s3q[p][j] = (int16_t)lrintf(s3_taps[p][j] * 16384.0f);
        tq_ready = true;
    }
    if (rq_sf != sf) {
        int M = 1 << sf, N = 2 * M;
        for (int k = 0; k < N; k++) {
            double u = k / 2.0, ph = 2.0 * M_PI * (u * u / (2.0 * M) - u / 2.0);
            rq_r[k] = (int16_t)lrint(16383.0 * cos(ph)); rq_i[k] = (int16_t)lrint(16383.0 * sin(ph));
        }
        rq_sf = sf;
    }
    if (twq_n != n) {
        for (int k = 0; k < n / 2; k++) { twq_r[k] = (int16_t)lrint(16383.0 * cos(-2.0 * M_PI * k / n)); twq_i[k] = (int16_t)lrint(16383.0 * sin(-2.0 * M_PI * k / n)); }
        twq_n = n;
    }
}

/* butterflies only: input must already be in bit-reversed order */
static HOT void fft_q_stages(int n) {
    for (int len = 2; len <= n; len <<= 1) {
        int tstep = n / len;
        for (int i = 0; i < n; i += len)
            for (int k = 0; k < len / 2; k++) {
                int32_t wr = twq_r[k * tstep], wi = twq_i[k * tstep];
                int a = i + k, b = a + len / 2;
                int32_t tr = (fq_r[b] * wr - fq_i[b] * wi) >> 14, ti = (fq_r[b] * wi + fq_i[b] * wr) >> 14;
                int32_t ur = fq_r[a], ui = fq_i[a];
                fq_r[a] = (ur + tr) >> 1; fq_i[a] = (ui + ti) >> 1;
                fq_r[b] = (ur - tr) >> 1; fq_i[b] = (ui - ti) >> 1;
            }
    }
}
static uint8_t qrev[128]; static int qrev_n;
static void qrev_init(int n) {
    int bits = 0; while ((1 << bits) < n) bits++;
    for (int i = 0; i < n; i++) { int r = 0; for (int b = 0; b < bits; b++) r |= ((i >> b) & 1) << (bits - 1 - b); qrev[i] = (uint8_t)r; }
    qrev_n = n;
}
static void fft_q(int n) {
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) { int32_t t = fq_r[i]; fq_r[i] = fq_r[j]; fq_r[j] = t; t = fq_i[i]; fq_i[i] = fq_i[j]; fq_i[j] = t; }
    }
    for (int len = 2; len <= n; len <<= 1) {
        int tstep = n / len;
        for (int i = 0; i < n; i += len)
            for (int k = 0; k < len / 2; k++) {
                int32_t wr = twq_r[k * tstep], wi = twq_i[k * tstep];
                int a = i + k, b = a + len / 2;
                int32_t tr = (fq_r[b] * wr - fq_i[b] * wi) >> 14, ti = (fq_r[b] * wi + fq_i[b] * wr) >> 14;
                int32_t ur = fq_r[a], ui = fq_i[a];
                fq_r[a] = (ur + tr) >> 1; fq_i[a] = (ui + ti) >> 1;    // scale 1/2 per stage
                fq_r[b] = (ur - tr) >> 1; fq_i[b] = (ui - ti) >> 1;
            }
    }
}

// Same contract as the float version; y is ignored (ch_q is used), ref selects up/down.
static HOT int sym_fft(const void *y, int ny, int start, int sf, const cf *ref, float *ratio) {
    (void)y;
    int M = 1 << sf, N = 2 * M;
    if (start < 0 || start + N > ny) { *ratio = 0; return -1; }
    fixed_init(sf, N);
    int conj = (ref == ref_up) ? 0 : 1;   // ref_up multiplies by the upchirp; ref_dn by its conjugate
    if (qrev_n != N) qrev_init(N);
    /* dechirp straight into bit-reversed order: the FFT skips its reorder pass */
    const cq *ys = ch_q + start;
    for (int k = 0; k < N; k++) {
        int32_t ar = ys[k].r, ai = ys[k].i, br = rq_r[k], bi = conj ? -rq_i[k] : rq_i[k];
        int q = qrev[k];
        fq_r[q] = (ar * br - ai * bi) >> 14;
        fq_i[q] = (ar * bi + ai * br) >> 14;
    }
    fft_q_stages(N);
    uint64_t sum = 0; uint32_t best = 0; int bk = 0;
    for (int k = 0; k < M; k++) {
        int32_t pr = fq_r[k], pi = fq_i[k], qr = fq_r[N - M + k], qi = fq_i[N - M + k];
        uint32_t v = (uint32_t)((pr * pr + pi * pi) >> 1) + (uint32_t)((qr * qr + qi * qi) >> 1);
        sum += v;
        if (v > best) { best = v; bk = k; }
    }
    *ratio = sum ? (float)((uint64_t)best * (uint64_t)M) / (float)sum : 0.0f;   // one soft-float divide per symbol
    return bk;
}
/* One sample per chip, integer (experimental, TM_1X only): every second channel sample and reference sample,
   M-point FFT. Note fft_q_stages() steps twiddles by n/len, so this needs an M-point twiddle table first. */
static uint8_t qrev1[64]; static int qrev1_m;
__attribute__((unused)) static HOT int symx(const void *y, int ny, int start, int sf, float *ratio) {
    (void)y;
    int M = 1 << sf, N = 2 * M;
    if (start < 0 || start + N > ny) { *ratio = 0; return -1; }
    fixed_init(sf, N);
    if (qrev1_m != M) {
        for (int i = 0; i < M; i++) { int r = 0; for (int b = 0; b < sf; b++) r |= ((i >> b) & 1) << (sf - 1 - b); qrev1[i] = (uint8_t)r; }
        qrev1_m = M;
    }
    const cq *ys = ch_q + start;
    for (int n = 0; n < M; n++) {
        int32_t ar = ys[2 * n].r, ai = ys[2 * n].i, br = rq_r[2 * n], bi = -rq_i[2 * n];
        int q = qrev1[n];
        fq_r[q] = (ar * br - ai * bi) >> 14;
        fq_i[q] = (ar * bi + ai * br) >> 14;
    }
    fft_q_stages(M);
    uint64_t sum = 0; uint32_t best = 0; int bk = 0;
    for (int k = 0; k < M; k++) {
        int32_t pr = fq_r[k], pi = fq_i[k];
        uint32_t v = (uint32_t)(pr * pr + pi * pi);
        sum += v;
        if (v > best) { best = v; bk = k; }
    }
    *ratio = sum ? (float)((uint64_t)best * (uint64_t)M) / (float)sum : 0.0f;
    return bk;
}

static int channelise_ref_q(const int8_t *iq, int n, float off_hz, bool inv);
/* Integer filter, restructured like the float one: block sums for the triangle, 80-sample mixer table on the
   200 kHz grid, linear stage-2/3 windows and an incremental polyphase phase. Exact integer arithmetic, so the
   output is bit-identical to the straightforward version (channelise_ref_q, kept for the host test). */
static HOT int channelise(const int8_t *iq, int n, float off_hz, bool inv) {
    fixed_tables();   /* not fixed_init: keep the SF-dependent refs and twiddles cached */
    uint32_t dph = (uint32_t)(int32_t)lrintf(-off_hz / ELRS_FS_IN * 4294967296.0f);
    int qs = inv ? 1 : -1;
    const uint32_t qmask = (1u << LUT_BITS) - 1, qoff = 1u << (LUT_BITS - 2);
    float grid = off_hz / 200000.0f;
    bool periodic = fabsf(grid - rintf(grid)) < 1e-4f;
    if (!periodic || iq_hi) return channelise_ref_q(iq, n, off_hz, inv);
    int16_t mc[80], ms[80];
    { uint32_t ph = 0; for (int k = 0; k < 80; k++) { uint32_t li = ph >> (32 - LUT_BITS); ph += dph; ms[k] = isin_lut[li]; mc[k] = isin_lut[(li + qoff) & qmask]; } }
    int32_t r2r[32], r2i[32], r3r[32], r3i[32];
    int c4 = 0, out = 0, t = 0, p3 = 0; long n2 = 0, n0 = -1;
    int32_t pwr = 0, pwi = 0, pbr = 0, pbi = 0;
    for (int i0 = 0; i0 + 3 < n; i0 += 4) {
        const int8_t *p = iq + 2 * i0;
        int32_t mr[4], mi[4];
        for (int q = 0; q < 4; q++) {
            int32_t xr = p[2 * q], xi = qs * p[2 * q + 1], cc = mc[t + q], sn = ms[t + q];
            mr[q] = xr * cc - xi * sn; mi[q] = xr * sn + xi * cc;
        }
        t += 4; if (t == 80) t = 0;
        int32_t br = mr[0] + mr[1] + mr[2] + mr[3], bi = mi[0] + mi[1] + mi[2] + mi[3];
        int32_t wr = 4 * mr[0] + 3 * mr[1] + 2 * mr[2] + mr[3], wi = 4 * mi[0] + 3 * mi[1] + 2 * mi[2] + mi[3];
        int32_t ar = wr + 4 * pbr - pwr, ai = wi + 4 * pbi - pwi;
        pwr = wr; pwi = wi; pbr = br; pbi = bi;
        if (i0 == 0) continue;
        { int q2 = c4 & 15; r2r[q2] = r2r[q2 + 16] = ar >> 11; r2i[q2] = r2i[q2 + 16] = ai >> 11; c4++; }
        if ((c4 & 1) || c4 < S2_TAPS) continue;
        {
            /* original: sum_j s2q[j] * r2[c4-1-j]; window w[k] = r2[c4-16+k] -> s2q[15-k] * w[k] */
            const int32_t *w2r = &r2r[c4 & 15], *w2i = &r2i[c4 & 15];
            int32_t a2r = 0, a2i = 0;
            for (int k = 0; k < S2_TAPS; k++) { a2r += s2q[S2_TAPS - 1 - k] * w2r[k]; a2i += s2q[S2_TAPS - 1 - k] * w2i[k]; }
            int q3 = (int)(n2 & 15); r3r[q3] = r3r[q3 + 16] = a2r >> 15; r3i[q3] = r3i[q3 + 16] = a2i >> 15; n2++;
        }
        if (n0 < 0) { n0 = 0; p3 = 0; }
        while (n0 <= n2 - 1) {
            if (n0 >= S3_TAPS - 1) {
                const int16_t *tp = s3q[p3];
                int b = (int)((n0 - (S3_TAPS - 1)) & 15);
                const int32_t *w3r = &r3r[b], *w3i = &r3i[b];
                int32_t a3r = 0, a3i = 0;
                for (int j = 0; j < S3_TAPS; j++) { a3r += tp[j] * w3r[S3_TAPS - 1 - j]; a3i += tp[j] * w3i[S3_TAPS - 1 - j]; }
                a3r >>= 14; a3i >>= 14;
                a3r = a3r > 32767 ? 32767 : (a3r < -32768 ? -32768 : a3r);
                a3i = a3i > 32767 ? 32767 : (a3i < -32768 ? -32768 : a3i);
                if (out < ELRS_MAX_CH_SAMP) { ch_q[out].r = (int16_t)a3r; ch_q[out].i = (int16_t)a3i; out++; }
            }
            n0 += 1; p3 += S3_DOWN - S3_UP;
            if (p3 >= S3_UP) { p3 -= S3_UP; n0++; }
        }
    }
    return out;
}
static int channelise_ref_q(const int8_t *iq, int n, float off_hz, bool inv) {
    fixed_tables();   /* not fixed_init: keep the SF-dependent refs and twiddles cached */
    uint32_t dph = (uint32_t)(int32_t)lrintf(-off_hz / ELRS_FS_IN * 4294967296.0f);
    int qs = inv ? 1 : -1;
    int32_t r1r[8], r1i[8], r2r[16], r2i[16], r3r[16], r3i[16];
    uint32_t ph = 0;
    int c4 = 0; long n2 = 0, m = 0; int out = 0;
    const uint32_t qmask = (1u << LUT_BITS) - 1, qoff = 1u << (LUT_BITS - 2);
    const int8_t *src = iq;
    for (int i = 0; i < n; i++) {
        uint32_t li = ph >> (32 - LUT_BITS); ph += dph;
        int32_t sn = isin_lut[li], c = isin_lut[(li + qoff) & qmask];
        if (i == iq_split) src = iq_hi - 2 * iq_split;
        int32_t xr = src[2 * i], xi = qs * src[2 * i + 1];
        r1r[i & 7] = xr * c - xi * sn;
        r1i[i & 7] = xr * sn + xi * c;
        if ((i & 3) != 3 || i < 6) continue;
        int32_t ar = r1r[i & 7] + r1r[(i - 6) & 7] + 2 * (r1r[(i - 1) & 7] + r1r[(i - 5) & 7]) +
                     3 * (r1r[(i - 2) & 7] + r1r[(i - 4) & 7]) + 4 * r1r[(i - 3) & 7];
        int32_t ai = r1i[i & 7] + r1i[(i - 6) & 7] + 2 * (r1i[(i - 1) & 7] + r1i[(i - 5) & 7]) +
                     3 * (r1i[(i - 2) & 7] + r1i[(i - 4) & 7]) + 4 * r1i[(i - 3) & 7];
        r2r[c4 & 15] = ar >> 11; r2i[c4 & 15] = ai >> 11; c4++;          // |x| <= 2^14
        if ((c4 & 1) || c4 < S2_TAPS) continue;
        int32_t a2r = 0, a2i = 0;
        for (int j = 0; j < S2_TAPS; j++) { a2r += s2q[j] * r2r[(c4 - 1 - j) & 15]; a2i += s2q[j] * r2i[(c4 - 1 - j) & 15]; }
        r3r[n2 & 15] = a2r >> 15; r3i[n2 & 15] = a2i >> 15; n2++;
        for (;;) {
            long up = m * S3_DOWN;
            long n0 = up / S3_UP; int p = (int)(up % S3_UP);
            if (n0 > n2 - 1) break;
            m++;
            if (n0 < S3_TAPS - 1) continue;
            int32_t a3r = 0, a3i = 0;
            for (int j = 0; j < S3_TAPS; j++) { a3r += s3q[p][j] * r3r[(n0 - j) & 15]; a3i += s3q[p][j] * r3i[(n0 - j) & 15]; }
            a3r >>= 14; a3i >>= 14;
            a3r = a3r > 32767 ? 32767 : (a3r < -32768 ? -32768 : a3r);
            a3i = a3i > 32767 ? 32767 : (a3i < -32768 ? -32768 : a3i);
            if (out < ELRS_MAX_CH_SAMP) { ch_q[out].r = (int16_t)a3r; ch_q[out].i = (int16_t)a3i; out++; }
        }
    }
    return out;
}
#ifdef ELRS_DDC_REFTEST
int elrs_ddc_reftest_q(const int8_t *iq, int n, float off, int inv, double *maxdiff) {
    mem_init(); fixed_tables(); if (!ch_q) ch_q = (cq *)malloc(sizeof(cq) * ELRS_MAX_CH_SAMP);
    static cq ref[ELRS_MAX_CH_SAMP]; int a = channelise_ref_q(iq, n, off, inv); memcpy(ref, ch_q, sizeof(cq) * a);
    int b = channelise(iq, n, off, inv); double md = 0;
    for (int k = 0; k < a && k < b; k++) { double d = abs(ref[k].r - ch_q[k].r) + abs(ref[k].i - ch_q[k].i); if (d > md) md = d; }
    *maxdiff = md; return a == b ? a : -1;
}
#endif
#endif /* ELRS_FIXED */

// ---------------------------------------------------------------------------
// LI decoding helpers
// ---------------------------------------------------------------------------
static int gray(int x) { return x ^ (x >> 1); }

static void whiten(uint8_t *b, int n) {
    uint8_t st = 0xFF;
    for (int i = 0; i < n; i++) {
        b[i] ^= st;
        uint8_t fb = ((st >> 7) ^ (st >> 5) ^ (st >> 4) ^ (st >> 3)) & 1;
        st = (uint8_t)((st << 1) | fb);
    }
}

static void li_decode(const int *words, int nw, const elrs_lora_cfg_t *cfg, elrs_lora_decode_t *d) {
    int N = 2 * cfg->nbytes, B = cfg->cr * N;
    int8_t planes[8][32];
    memset(planes, -1, sizeof planes);
    int i = 0;
    for (int s = 0; s < nw && i < B; s++)
        for (int r = 0; r < cfg->sf && i < B; r++, i++)
            planes[i / N][i % N] = (int8_t)((words[s] >> r) & 1);
    d->miss_bits = 0;
    for (int b = 0; b < 4; b++) for (int k = 0; k < N; k++) if (planes[b][k] < 0) d->miss_bits++;
    d->have_payload = d->miss_bits == 0;
    if (d->miss_bits <= 8) {
        for (int j = 0; j < cfg->nbytes; j++) {
            int lo = 0, hi = 0;
            for (int b = 0; b < 4; b++) { lo |= (planes[b][2 * j] > 0) << b; hi |= (planes[b][2 * j + 1] > 0) << b; }
            d->payload[j] = (uint8_t)(lo | (hi << 4));
        }
        whiten(d->payload, cfg->nbytes);
    }
    d->parity_ok = d->parity_total = 0;
    for (int k = 0; k < N; k++) {
        int8_t *c = &planes[0][0];
        int b0 = planes[0][k], b1 = planes[1][k], b2 = planes[2][k], b3 = planes[3][k];
        (void)c;
        if (b0 < 0 || b1 < 0 || b2 < 0 || b3 < 0) continue;
        int par[4] = {b0 ^ b1 ^ b2, b1 ^ b2 ^ b3, b0 ^ b1 ^ b3, b0 ^ b2 ^ b3};
        for (int j = 0; j < cfg->cr - 4; j++) {
            if (planes[4 + j][k] < 0) continue;
            d->parity_total++;
            d->parity_ok += (planes[4 + j][k] == par[j]);
        }
    }
}

// ---------------------------------------------------------------------------
// Public: band power screen (Welch, 256-pt segments)
// ---------------------------------------------------------------------------
void elrs_lora_band_power(const int8_t *iq, int n, const float *offsets, int nch, float *power, float *noise) {
    static cf *seg;
    static float acc[128];
    mem_init();
    if (!seg) seg = (cf *)aligned_alloc(16, sizeof(cf) * 128);
    memset(acc, 0, sizeof acc);
    int nseg = 0;
    for (int s = 0; s + 128 <= n; s += 512, nseg++) {       // sparse segments: cheap screen
#ifdef ELRS_FIXED
        /* integer FFT (no FPU on C3/C6): input x128 so the 1/128 scaling keeps noise above LSB */
        fixed_tables();
        if (twq_n != 128) fixed_init(rq_sf > 0 ? rq_sf : 6, 128);
        for (int k = 0; k < 128; k++) {
            int i = s + k; const int8_t *p = i < iq_split ? iq + 2 * i : iq_hi + 2 * (i - iq_split);
            fq_r[k] = (int32_t)p[0] << 7; fq_i[k] = -(int32_t)p[1] << 7;
        }
        fft_q(128);
        for (int k = 0; k < 128; k++) acc[k] += (float)(fq_r[k] * fq_r[k] + fq_i[k] * fq_i[k]);
#else
        for (int k = 0; k < 128; k++) {
            int i = s + k; const int8_t *p = i < iq_split ? iq + 2 * i : iq_hi + 2 * (i - iq_split);
            seg[k].r = p[0]; seg[k].i = -p[1];
        }
        fft(seg, 128);
        for (int k = 0; k < 128; k++) acc[k] += seg[k].r * seg[k].r + seg[k].i * seg[k].i;
#endif
    }
    float tmp[128]; memcpy(tmp, acc, sizeof tmp);
    // median as noise floor
    for (int i = 0; i < 128; i++) for (int j = i + 1; j < 128; j++) if (tmp[j] < tmp[i]) { float t = tmp[i]; tmp[i] = tmp[j]; tmp[j] = t; }
    *noise = tmp[64];
    for (int c = 0; c < nch; c++) {
        // bins of 125 kHz; channel +-375 kHz
        int kc = (int)lrintf(offsets[c] / 125000.0f);
        float p = 0;
        for (int d = -3; d <= 3; d++) p += acc[(kc + d + 128) & 127];
        power[c] = p / 7.0f;
    }
}

// ---------------------------------------------------------------------------
// Public: decode one channel
// ---------------------------------------------------------------------------
int elrs_lora_decode_channel(const int8_t *iq, int n, float off, const elrs_lora_cfg_t *cfg,
                             elrs_lora_decode_t *out, int max_out, elrs_lora_timing_t *tm) {
    mem_init();
    uint32_t t0 = now_us();
    int sf = cfg->sf, M = 1 << sf, N = 2 * M;
    make_refs(sf);
    int ny = channelise(iq, n, off, cfg->inverted_iq);
    uint32_t t1 = now_us();

    // Coarse grid: step N/4. An SFD is only useful if the systematic planes (4*2*nbytes bits)
    // still fit after it: limit the grid to those start positions.
    int need_words = (4 * 2 * cfg->nbytes + sf - 1) / sf;
    int last_t = ny - (int)((17 + (cfg->sfd_only ? 0 : 4 * need_words)) * N / 4);
    int step = N / 4, G = ny / step;
    if (G > (int)(sizeof grid_pu / sizeof grid_pu[0])) G = sizeof grid_pu / sizeof grid_pu[0];
    for (int g = 0; g < G; g++) {
        bool outside = cfg->search_hi > 0 && (g * step < cfg->search_lo - 4 * N || g * step > cfg->search_hi + 4 * N);
        if (g * step > last_t + 4 * N || outside) { grid_pd[g] = grid_pu[g] = 0; continue; }
        sym_fft(ch_buf, ny, g * step, sf, ref_up, &grid_pd[g]);  // downchirp -> tone
        sym_fft(ch_buf, ny, g * step, sf, ref_dn, &grid_pu[g]);  // upchirp -> tone
    }
    int nout = 0;
    int taken[ELRS_MAX_DECODES];
    for (int pass = 0; pass < max_out && pass < ELRS_MAX_DECODES; pass++) {
        float best = 0; int bg = -1;
        for (int g = 0; g + 13 < G && g * step <= last_t; g++) {
            bool near = false;
            for (int q = 0; q < nout; q++) if (g > taken[q] - 4 && g < taken[q] + 4) near = true;
            if (near) continue;
            if (cfg->search_hi > 0 && (g * step < cfg->search_lo || g * step > cfg->search_hi)) continue;
            // grid step N/4: SFD downchirps at g, g+4; fixed upchirps at g+9, g+13
            float s = grid_pd[g] + grid_pd[g + 4] + grid_pu[g + 9] + grid_pu[g + 13];
            // Timing only: the two chirps downwards must be there as well, or the preamble passes for an SFD
            if (cfg->sfd_only && 4 * (grid_pd[g] + grid_pd[g + 4]) < s) continue;
            if (s > best) { best = s; bg = g; }
        }
        if (bg < 0 || best < 4 * 6.0f) break;
        taken[nout] = bg;
        // refine sample timing around the grid point
        // coarse (step 4) then fine (step 1) timing refinement
        int bt = bg * step; float bs = 0;
        for (int pass2 = 0; pass2 < 2; pass2++) {
            int c0 = bt, lo = pass2 ? c0 - 1 : bg * step - step, hi = pass2 ? c0 + 1 : bg * step + step;
            int st = pass2 ? 1 : 2;
            for (int t = lo; t <= hi; t += st) {
                float a, b, c, d;
                sym_fft(ch_buf, ny, t, sf, ref_up, &a); sym_fft(ch_buf, ny, t + N, sf, ref_up, &b);
                sym_fft(ch_buf, ny, t + (9 * N) / 4, sf, ref_dn, &c); sym_fft(ch_buf, ny, t + (13 * N) / 4, sf, ref_dn, &d);
                if (a + b + c + d > bs) { bs = a + b + c + d; bt = t; }
            }
        }
        // fixed upchirps (z = 1) give the combined CFO/timing bin offset
        float r1, r2;
        int tfix = bt + (9 * N) / 4;
        int k1 = sym_fft(ch_buf, ny, tfix, sf, ref_dn, &r1);
        int k2 = sym_fft(ch_buf, ny, tfix + N, sf, ref_dn, &r2);
        int kfix = (r2 > r1) ? k2 : k1;
        if (cfg->sfd_only) {         // and both of a pair must have the same tone
            float r; const int d1 = sym_fft(ch_buf, ny, bt, sf, ref_up, &r), d2 = sym_fft(ch_buf, ny, bt + N, sf, ref_up, &r), a = (d1 - d2) & (M - 1), b = (k1 - k2) & (M - 1);
            if ((a > 1 && a < M - 1) || (b > 1 && b < M - 1)) break;
        }
        int words[40], nw = 0;
        int tdata = bt + (17 * N) / 4;
        int max_words = (cfg->cr * 2 * cfg->nbytes + sf - 1) / sf;
        for (int j = 0; j < max_words; j++) {
            float r;
            int k = sym_fft(ch_buf, ny, tdata + j * N, sf, ref_dn, &r);
            if (k < 0) break;
            int z = ((k - kfix + 1) % M + M) % M;
            words[nw++] = gray((z - 1 + M) % M);
        }
        elrs_lora_decode_t *d = &out[nout];
        memset(d, 0, sizeof *d);
        d->chan_offset_hz = off; d->t_sfd = bt; d->score = bs / 4; d->nsym = nw; d->kfix = kfix;
        li_decode(words, nw, cfg, d);
        nout++;
    }
    uint32_t t2 = now_us();
    if (tm) { tm->us_ddc += t1 - t0; tm->us_search += t2 - t1; tm->us_total += t2 - t0; }
    return nout;
}

// ---------------------------------------------------------------------------
// Public: decode with known timing (no SFD needed in the burst)
// ---------------------------------------------------------------------------
#ifdef TM_1X
/* experimental: one sample per chip. Loses ~30 % of decodes (the two dechirped chirp segments add coherently
   and cancel unless sampled on chip boundaries); kept only for further work. */
#define TSYM_RAW(y, ny, s, sf, r) symx((y), (ny), (s), (sf), (r))
#else
#define TSYM_RAW(y, ny, s, sf, r) sym_fft((y), (ny), (s), (sf), ref_dn, (r))
#endif
/* per-search cache of symbol transforms (the final timing check already transforms the first data symbols) */
static struct { int16_t start; int8_t k, k2; float r, r2; } tcache[96]; static int tcache_n; static bool tcache_keep;
static int weak_w[40], weak_w2[40], weak_n; static float weak_r[40];
static int tsym(const cf *y, int ny, int s, int sf, float *r) {
#ifdef TM_NO_CACHE
    return TSYM_RAW(y, ny, s, sf, r);
#endif
    for (int i = 0; i < tcache_n; i++) if (tcache[i].start == s) { *r = tcache[i].r; sc_k2 = tcache[i].k2; sc_r2 = tcache[i].r2; return tcache[i].k; }
    int k = TSYM_RAW(y, ny, s, sf, r);
    if (tcache_n < (int)(sizeof tcache / sizeof *tcache)) { tcache[tcache_n].start = s; tcache[tcache_n].k = k; tcache[tcache_n].r = *r; tcache[tcache_n].k2 = sc_k2; tcache[tcache_n].r2 = sc_r2; tcache_n++; }
    return k;
}
static float timed_metric(const cf *y, int ny, int tau, int sf, int nsym_max) {
    int N = 2 << sf;
    float m = 0, r;
    if (tau + N >= 0) { tsym(y, ny, tau + N, sf, &r); m += r; }
    for (int j = 0; j < nsym_max; j++) {
        int s = tau + 2 * N + j * N;
        if (s + N > ny) break;
        tsym(y, ny, s, sf, &r); m += r;
    }
    return m;
}

static int timed_ny;   /* channelised length of the last decode_timed burst (for elrs_lora_retime) */
static int timed_search(const cf *y, int ny, float off, const elrs_lora_cfg_t *cfg, int t_fix, int win, elrs_lora_decode_t *out);
int elrs_lora_decode_timed(const int8_t *iq, int n, float off, const elrs_lora_cfg_t *cfg,
                           int t_fix, int win, elrs_lora_decode_t *out, elrs_lora_timing_t *tm) {
    mem_init();
    uint32_t t0 = now_us();
    make_refs(cfg->sf);
    int ny = timed_ny = channelise(iq, n, off, cfg->inverted_iq);
    uint32_t t1 = now_us();
    int r = timed_search(ch_buf, ny, off, cfg, t_fix, win, out);
    uint32_t t2 = now_us();
    if (tm) { tm->us_ddc += t1 - t0; tm->us_search += t2 - t1; tm->us_total += t2 - t0; }
    return r;
}
int elrs_lora_retime(float off, const elrs_lora_cfg_t *cfg, int t_fix, int win, elrs_lora_decode_t *out) {
    return timed_ny > 0 ? timed_search(ch_buf, timed_ny, off, cfg, t_fix, win, out) : 0;
}
#ifndef TM_COARSE
#define TM_COARSE 2   /* data symbols in the coarse timing metric (plus fixed upchirp 2) */
#endif
#ifndef TM_FINE
#define TM_FINE 5
#endif
#ifndef TM_NO_TRIANGLE
#define TM_TRIANGLE 1   /* triangle-fit refinement: ~38% fewer FFTs, same accuracy on the synthetic sets */
#endif
static int timed_search(const cf *y, int ny, float off, const elrs_lora_cfg_t *cfg, int t_fix, int win, elrs_lora_decode_t *out) {
    int sf = cfg->sf, M = 1 << sf, N = 2 * M;
    if (!tcache_keep) tcache_n = 0;
    /* coarse scan, step N/16 (4 chips); keep the metric at every grid point */
    const int st0 = N / 16;
    float mg[64]; int ng = 0, bi = 0;
    for (int t = t_fix - win; t <= t_fix + win && ng < 64; t += st0, ng++) {
        mg[ng] = timed_metric(y, ny, t, sf, TM_COARSE);
        if (mg[ng] > mg[bi]) bi = ng;
    }
    int bt = t_fix - win + bi * st0;
#ifdef TM_TRIANGLE
    /* near its peak the metric falls off linearly with timing error: fit a triangle through 3 grid points */
    if (bi > 0 && bi < ng - 1) {
        float m0 = mg[bi], ml = mg[bi - 1], mr = mg[bi + 1], d = 0;
        if (mr >= ml) { float B = (m0 - ml) / st0; if (B > 0) d = 0.5f * (st0 - (m0 - mr) / B); }
        else          { float B = (m0 - mr) / st0; if (B > 0) d = -0.5f * (st0 - (m0 - ml) / B); }
        if (d > st0 / 2) d = st0 / 2;
        if (d < -st0 / 2) d = -st0 / 2;
        bt += (int)lrintf(d);
    }
    float bs = timed_metric(y, ny, bt, sf, TM_FINE);
    { int c0 = bt;
      for (int t = c0 - 1; t <= c0 + 1; t += 2) { float m = timed_metric(y, ny, t, sf, TM_FINE); if (m > bs) { bs = m; bt = t; } } }
#else
    float bs = timed_metric(y, ny, bt, sf, TM_FINE);
    for (int st = st0 / 2; st >= 1; st /= 2) {
        int c0 = bt;
        for (int t = c0 - st; t <= c0 + st; t += 2 * st) {
            float m = timed_metric(y, ny, t, sf, TM_FINE);
            if (m > bs) { bs = m; bt = t; }
        }
    }
#endif
    float r1 = 0, r2 = 0;
    int k1 = tsym(y, ny, bt, sf, &r1);
    int k2 = tsym(y, ny, bt + N, sf, &r2);
    if (k1 < 0 && k2 < 0) return 0;
    int kfix = (k2 >= 0 && r2 >= r1) ? k2 : k1;
    int words[40], nw = 0;
    int max_words = (cfg->cr * 2 * cfg->nbytes + sf - 1) / sf;
    for (int j = 0; j < max_words; j++) {
        float r;
        int k = tsym(y, ny, bt + 2 * N + j * N, sf, &r);
        if (k < 0) break;
        int z = ((k - kfix + 1) % M + M) % M;
        weak_r[nw] = sc_r2; weak_w2[nw] = gray(((sc_k2 - kfix) % M + M) % M);
        words[nw++] = gray((z - 1 + M) % M);
    }
    memcpy(weak_w, words, sizeof weak_w); { const int pay = (64 + sf - 1) / sf; weak_n = nw > pay ? pay : nw; }   /* the first 11 symbols carry all payload bits */
    memset(out, 0, sizeof *out);
    out->chan_offset_hz = off; out->t_sfd = bt - (9 * N) / 4; out->score = bs; out->nsym = nw; out->kfix = kfix;
    li_decode(words, nw, cfg, out);
    return 1;
}

#ifndef ELRS_FIXED
// Split pipeline: DDC on one core into a caller buffer, timing search + demod on another.
int elrs_lora_ch_bytes(void) { return (int)(sizeof(cf) * ELRS_MAX_CH_SAMP); }
int elrs_lora_channelise(const int8_t *iq, int n, float off, bool inv, void *dst) {
    mem_init();
    return channelise_to(iq, n, off, inv, (cf *)dst);
}
int elrs_lora_stage1_words(const uint32_t *words, int n, float off, bool inv, int16_t *dst) {
    mem_init();
    return stage1_src(NULL, words, n, off, inv, dst);
}
int elrs_lora_stage23(const int16_t *s1, int m, void *dst) { return stage23(s1, m, (cf *)dst); }
int elrs_lora_channelise_words(const uint32_t *words, int n, float off, bool inv, void *dst) {
    mem_init();
    return channelise_src(NULL, words, n, off, inv, (cf *)dst);
}
int elrs_lora_decode_timed_ch(const void *ch, int ny, float off, const elrs_lora_cfg_t *cfg,
                              int t_fix, int win, elrs_lora_decode_t *out) {
    mem_init();
    make_refs(cfg->sf);
    return timed_search((const cf *)ch, ny, off, cfg, t_fix, win, out);
}
// The same recording again with another window: what the first look has transformed is still known (the time grids agree if the centres are whole steps apart).
int elrs_lora_decode_again_ch(const void *ch, int ny, float off, const elrs_lora_cfg_t *cfg, int t_fix, int win, elrs_lora_decode_t *out) {
    tcache_keep = true; const int nd = timed_search((const cf *)ch, ny, off, cfg, t_fix, win, out); tcache_keep = false; return nd;
}
#endif

#if defined(ESP_PLATFORM) && !defined(ELRS_FIXED)
/* micro-profile of one SF6 symbol transform: returns microseconds for 100 repetitions of each piece */
void elrs_lora_fft_profile(unsigned us[4]) {
    mem_init(); make_refs(6);
    cf *y = ch_buf;   /* reuse the channel buffer (no extra .bss) */
    for (int k = 0; k < 256; k++) { y[k].r = (float)(k & 7); y[k].i = (float)(k % 5); }
    uint32_t t0 = now_us(); float r = 0;
    for (int i = 0; i < 100; i++) sym_fft(y, 256, 0, 6, ref_dn, &r);
    uint32_t t1 = now_us();
    for (int i = 0; i < 100; i++) dsps_fft2r_fc32((float *)fft_buf, 128);
    uint32_t t2 = now_us();
    for (int i = 0; i < 100; i++) dsps_bit_rev_fc32((float *)fft_buf, 128);
    uint32_t t3 = now_us();
    for (int i = 0; i < 100; i++) for (int n = 0; n < 128; n++) { cf a = y[n], b = ref_dn[n]; fft_buf[n].r = a.r * b.r - a.i * b.i; fft_buf[n].i = a.r * b.i + a.i * b.r; }
    uint32_t t4 = now_us();
    us[0] = t1 - t0; us[1] = t2 - t1; us[2] = t3 - t2; us[3] = t4 - t3; (void)r;
}
#endif

// ---------------------------------------------------------------------------
// ELRS OTA4
// ---------------------------------------------------------------------------
static uint16_t crc14_tab[256];
static bool crc14_ready;
static void crc14_init(void) {
    for (int i = 0; i < 256; i++) {
        uint16_t c = (uint16_t)(i << 6);
        for (int j = 0; j < 8; j++) c = (uint16_t)((c << 1) ^ ((c & 0x2000) ? 0x2E57 : 0));
        crc14_tab[i] = c;
    }
    crc14_ready = true;
}
uint16_t elrs_crc14(const uint8_t *data, int len, uint16_t crc) {
    if (!crc14_ready) crc14_init();
    while (len--) crc = (uint16_t)((crc << 8) ^ crc14_tab[((crc >> 6) ^ *data++) & 0xFF]);
    return crc & 0x3FFF;
}
// The CRC is linear in its initial value: crc(data, init) = crc(data, 0) ^ L(init), with L a 14x14
// GF(2) matrix (7 data bytes). Invert L once, then each solve is 14 conditional XORs.
static uint16_t linv[14];   // linv[j] = init contribution for target bit j
static bool linv_ready;
static void linv_init(void) {
    static const uint8_t zeros[7] = {0};
    uint16_t col[14], inv[14];
    for (int i = 0; i < 14; i++) { col[i] = elrs_crc14(zeros, 7, (uint16_t)(1u << i)); inv[i] = (uint16_t)(1u << i); }
    // Gaussian elimination on columns: make col[] the identity, applying the same ops to inv[]
    for (int bit = 0; bit < 14; bit++) {
        int p = -1;
        for (int i = bit; i < 14; i++) if (col[i] & (1u << bit)) { p = i; break; }
        if (p < 0) continue;
        uint16_t t = col[p]; col[p] = col[bit]; col[bit] = t;
        t = inv[p]; inv[p] = inv[bit]; inv[bit] = t;
        for (int i = 0; i < 14; i++)
            if (i != bit && (col[i] & (1u << bit))) { col[i] ^= col[bit]; inv[i] ^= inv[bit]; }
    }
    for (int j = 0; j < 14; j++) linv[j] = inv[j];   // col[j] == 1<<j now
    linv_ready = true;
}
int elrs_ota4_solve_init(const uint8_t pkt[8]) {
    if (!linv_ready) linv_init();
    uint8_t b[8]; memcpy(b, pkt, 8);
    uint16_t crc_in = (uint16_t)(((b[0] >> 2) << 8) | b[7]);
    b[0] &= 0x03;
    uint16_t target = crc_in ^ elrs_crc14(b, 7, 0);
    uint16_t init = 0;
    for (int j = 0; j < 14; j++) if (target & (1u << j)) init ^= linv[j];
    return init;
}
int elrs_lora_weak_fix(const elrs_lora_cfg_t *cfg, uint16_t expect, elrs_lora_decode_t *out) {
    static const uint8_t mask[7] = {1, 2, 4, 3, 8, 5, 16};
    int ord[5], n = 0;
    for (; n < 5 && n < weak_n; n++) {
        int b = -1;
        for (int j = 0; j < weak_n; j++) {
            int used = 0;
            for (int i = 0; i < n; i++) used |= ord[i] == j;
            if (!used && (b < 0 || weak_r[j] > weak_r[b])) b = j;
        }
        ord[n] = b;
    }
    for (int t = 0; t < 7; t++) {
        int v[40]; memcpy(v, weak_w, sizeof v);
        for (int b = 0; b < n; b++) if (mask[t] >> b & 1) v[ord[b]] = weak_w2[ord[b]];
        li_decode(v, weak_n, cfg, out);
        if (out->have_payload && elrs_ota4_solve_init(out->payload) == (int)expect) return 1;
    }
    return 0;
}
int elrs_ota4_fix_tail(uint8_t pkt[8], int miss_bits, uint16_t expect_init) {
    if (miss_bits < 0 || miss_bits > 4) return 0;
    // missing bits are plane 3 (bit 3 of each nibble), codewords 16-miss .. 15
    uint8_t mbyte[4], mbit[4];
    for (int i = 0; i < miss_bits; i++) { int k = 16 - miss_bits + i; mbyte[i] = (uint8_t)(k / 2); mbit[i] = (uint8_t)((k & 1) ? 0x80 : 0x08); }
    uint8_t base[8]; memcpy(base, pkt, 8);
    for (int v = 0; v < (1 << miss_bits); v++) {
        uint8_t b[8]; memcpy(b, base, 8);
        for (int i = 0; i < miss_bits; i++) if (v & (1 << i)) b[mbyte[i]] ^= mbit[i];
        if (elrs_ota4_solve_init(b) == (int)expect_init) { memcpy(pkt, b, 8); return 1; }
    }
    return 0;
}
void elrs_ota4_channels(const uint8_t pkt[8], uint16_t ch10[4]) {
    uint64_t v = 0;
    for (int i = 0; i < 5; i++) v |= (uint64_t)pkt[1 + i] << (8 * i);
    for (int c = 0; c < 4; c++) ch10[c] = (uint16_t)((v >> (10 * c)) & 0x3FF);
}
