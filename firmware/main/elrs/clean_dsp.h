// SPDX-License-Identifier: GPL-3.0-or-later
// Vector (PIE) versions of the receive filters. Each is compared with the plain version on real samples before it is used.
#pragma once
#include "esp_cpu.h"
#include "clean_ddc_taps.h"
void s3_unpack_iq10_win(const uint32_t *src, int16_t *dst, const int16_t *win2, unsigned groups8);
int elrs_vec_ddc = 1, elrs_vec_s1_diff = -1, elrs_vec_s23_permille = -1;      // on/off; largest difference; error relative to signal

// Stage 1: mix by -fs/4 and decimate by 4 with weights 1 2 3 4 3 2 1, as two 16-value dot products per output.
static __attribute__((noinline)) void IRAM_ATTR vec_stage1(const int16_t *x, int16_t *out, int n, int16_t *state) {
    static const int16_t c[4][8] __attribute__((aligned(16))) = {
        {0,0, 0,-1, -2,0, 0,3}, {4,0, 0,-3, -2,0, 0,1},           // I: previous, current block of 4 samples
        {0,0, -1,0, 0,2, 3,0}, {0,-4, -3,0, 0,2, 1,0}};           // Q
    const int16_t *k = c[0]; int sh = 5, a;
    __asm__ volatile("ee.vld.128.ip q2, %3, 16\n ee.vld.128.ip q3, %3, 16\n ee.vld.128.ip q4, %3, 16\n ee.vld.128.ip q5, %3, 16\n"
        "ee.vld.128.ip q0, %5, 0\n loopnez %2, 1f\n"
        " ee.vld.128.ip q1, %0, 16\n ee.zero.accx\n ee.vmulas.s16.accx q0, q2\n ee.vmulas.s16.accx q1, q3\n ee.srs.accx %4, %6, 0\n s16i %4, %1, 0\n"
        " ee.zero.accx\n ee.vmulas.s16.accx q0, q4\n ee.vmulas.s16.accx q1, q5\n ee.srs.accx %4, %6, 0\n s16i %4, %1, 2\n addi %1, %1, 4\n ee.orq q0, q1, q1\n1:\n"
        "ee.vst.128.ip q0, %5, 0\n" : "+a"(x), "+a"(out), "+a"(n), "+a"(k), "=&a"(a) : "a"(state), "a"(sh) : "memory");
}
int IRAM_ATTR elrs_vec_stage1_words(const uint32_t *words, int n, int16_t *dst) {
    int16_t *x = (int16_t *)(ELRS_STAGE1_SIMD_ADDR), *win = x + 2 * S1L, *state = win + 2 * S1L;      // 2560 + 2560 + 16 bytes
    for (int k = 0; k < 2 * S1L; k++) win[k] = 32767;
    memset(state, 0, 16);
    int out = 0;
    for (int base = 0; base + 8 <= n; base += S1L) {
        int len = n - base; if (len > S1L) len = S1L; len &= ~7;
        s3_unpack_iq10_win(words + base, x, win, (unsigned)len / 8u);
        vec_stage1(x, dst + 2 * out, len / 4, state); out += len / 4;
        if (len < S1L) break;
    }
    memmove(dst, dst + 2, (size_t)(out - 1) * 4);             // first output has no history
    return out - 1;
}

// Same result straight from the packed samples (I bits 0-9, Q bits 10-19): unpack and filter in one pass, nothing stored in between.
// Q keeps a few bits of I below its last digit (under one ADC step).
static __attribute__((noinline)) void IRAM_ATTR vec_stage1_packed(const uint32_t *w, int16_t *out, int n, int16_t *state) {
    static const int16_t c[4][8] __attribute__((aligned(16))) = {
        {0,0, 0,-1, -2,0, 0,3}, {4,0, 0,-3, -2,0, 0,1}, {0,0, -1,0, 0,2, 3,0}, {0,-4, -3,0, 0,2, 1,0}};
    const int16_t *k = c[0]; int sh = 5, a = (int)0xffff0000;
    __asm__ volatile("ee.movi.32.q q3, %4, 0\n ee.movi.32.q q3, %4, 1\n ee.movi.32.q q3, %4, 2\n ee.movi.32.q q3, %4, 3\n"
        "ee.vld.128.ip q4, %3, 16\n ee.vld.128.ip q5, %3, 16\n ee.vld.128.ip q6, %3, 16\n ee.vld.128.ip q7, %3, 16\n"
        "ee.vld.128.ip q0, %5, 0\n loopnez %2, 1f\n"
        " ee.vld.128.ip q2, %0, 16\n ssai 6\n ee.vsl.32 q1, q2\n ssai 12\n ee.vsl.32 q2, q2\n ee.xorq q2, q2, q1\n ee.andq q2, q2, q3\n ee.xorq q1, q1, q2\n"
        " ee.zero.accx\n ee.vmulas.s16.accx q0, q4\n ee.vmulas.s16.accx q1, q5\n ee.srs.accx %4, %6, 0\n"
        " ee.zero.accx\n ee.vmulas.s16.accx q0, q6\n ee.vmulas.s16.accx q1, q7\n s16i %4, %1, 0\n ee.srs.accx %4, %6, 0\n ee.orq q0, q1, q1\n s16i %4, %1, 2\n addi %1, %1, 4\n1:\n"
        "ee.vst.128.ip q0, %5, 0\n" : "+a"(w), "+a"(out), "+a"(n), "+a"(k), "+a"(a) : "a"(state), "a"(sh) : "memory");
}
void IRAM_ATTR elrs_vec_stage1_part(const uint32_t *w, int16_t *out, int n, int16_t *state) { if (n > 0) vec_stage1_packed(w, out, n, state); }
int elrs_bench[6];                                            // cycles: unpack, filter, old total, packed total, second stage, largest difference
void elrs_dsp_bench(const uint32_t *words, int n, int16_t *d1) {
    int16_t *x = (int16_t *)(ELRS_STAGE1_SIMD_ADDR), *win = x + 2 * S1L, *state = win + 2 * S1L;
    uint32_t t = esp_cpu_get_cycle_count(); s3_unpack_iq10_win(words, x, win, S1L / 8); elrs_bench[0] = (int)(esp_cpu_get_cycle_count() - t) * (n / S1L);
    t = esp_cpu_get_cycle_count(); vec_stage1(x, d1, S1L / 4, state); elrs_bench[1] = (int)(esp_cpu_get_cycle_count() - t) * (n / S1L);
    t = esp_cpu_get_cycle_count(); elrs_vec_stage1_words(words, n, d1); elrs_bench[2] = esp_cpu_get_cycle_count() - t;
    int16_t keep[64]; memcpy(keep, d1 + 200, sizeof keep);
    memset(state, 0, 16);
    t = esp_cpu_get_cycle_count(); vec_stage1_packed(words, d1, n / 4, state); elrs_bench[3] = esp_cpu_get_cycle_count() - t;
    int m = 0; for (int i = 0; i < 64; i++) { int e = keep[i] - d1[202 + i]; if (e < 0) e = -e; if (e > m) m = e; }
    elrs_bench[5] = m;
}

// Stages 2+3: 16 taps per output. The same taps read the Q values by starting one value later.
static int16_t DDC_TAB[13 * 32] __attribute__((aligned(16)));
static bool ddc_tab_ready;
static __attribute__((noinline)) void IRAM_ATTR vec_dot2(const int16_t *x, const int16_t *c, int16_t *out) {
    const int16_t *p = x, *r = x + 1; int sh = 16, a;
#define DOT(ptr, off) "ee.zero.accx\n ee.ld.128.usar.ip q0, " ptr ", 16\n ee.ld.128.usar.ip q1, " ptr ", 16\n ee.src.q q2, q0, q1\n ee.vmulas.s16.accx q2, q4\n" \
        "ee.ld.128.usar.ip q0, " ptr ", 16\n ee.src.q q2, q1, q0\n ee.vmulas.s16.accx q2, q5\n ee.ld.128.usar.ip q1, " ptr ", 16\n ee.src.q q2, q0, q1\n ee.vmulas.s16.accx q2, q6\n" \
        "ee.ld.128.usar.ip q0, " ptr ", 16\n ee.src.q q2, q1, q0\n ee.vmulas.s16.accx q2, q7\n ee.srs.accx %3, %5, 0\n s16i %3, %4, " off "\n"
    __asm__ volatile("ee.vld.128.ip q4, %2, 16\n ee.vld.128.ip q5, %2, 16\n ee.vld.128.ip q6, %2, 16\n ee.vld.128.ip q7, %2, 16\n"
        DOT("%0", "0") DOT("%1", "2") : "+a"(p), "+a"(r), "+a"(c), "=&a"(a) : "a"(out), "a"(sh) : "memory");
#undef DOT
}
static void ddc_tab_init(void) {
    if (!ddc_tab_ready) {
        for (int p = 0; p < 13; p++) for (int k = 0; k < 16; k++) { DDC_TAB[32 * p + 2 * k] = ddc_taps[p][k]; DDC_TAB[32 * p + 2 * k + 1] = 0; }
        ddc_tab_ready = true;
    }
}
// In pieces: s1 holds samples first..end-1 of the recording; returns true while there may be more to do with these samples.
void elrs_vec23_start(elrs_vec23_t *f) {
    ddc_tab_init(); f->n0 = f->p = f->out = 0; f->max = 3300;
    while (f->n0 < S3_TAPS - 1) { f->n0++; f->p += 3; if (f->p >= 13) { f->p -= 13; f->n0++; } }
}
int elrs_vec23_need(const elrs_vec23_t *f) { return 2 * (f->n0 - (S3_TAPS - 1)); }      // oldest sample still needed
bool IRAM_ATTR elrs_vec_stage23_part(elrs_vec23_t *f, const int16_t *s1, int first, int end, int16_t *dst, int max) {
    for (; max > 0 && f->out < f->max; max--) {
        if (2 * f->n0 + 16 > end) return false;
        vec_dot2(s1 + 2 * (2 * (f->n0 - (S3_TAPS - 1)) + DDC_OFFSET - first), DDC_TAB + 32 * f->p, dst + 2 * f->out++);
        f->n0++; f->p += 3; if (f->p >= 13) { f->p -= 13; f->n0++; }
    }
    return f->out < f->max;
}
int IRAM_ATTR elrs_vec_stage23(const int16_t *s1, int m, int16_t *dst) {
    ddc_tab_init();
    // same output instants as stage23(): n0 counts 2 MS/s samples, p the phase
    int n0 = 0, p = 0, out = 0;
    while (n0 < S3_TAPS - 1) { n0++; p += 3; if (p >= 13) { p -= 13; n0++; } }
    for (; 2 * n0 + 16 <= m && out < ELRS_MAX_CH_SAMP; out++) {
        vec_dot2(s1 + 2 * (2 * (n0 - (S3_TAPS - 1)) + DDC_OFFSET), DDC_TAB + 32 * p, dst + 2 * out);
        n0++; p += 3; if (p >= 13) { p -= 13; n0++; }
    }
    return out;
}

#include "fast_ddc.h"
int elrs_fast = 1;
void IRAM_ATTR fast_first(const uint32_t *w, int16_t *out, int n, int16_t *state) { if (n > 0) s3_fast_s1(w, out, n, state, fast_tab); }
enum { FAST_MAX = 2100 };            // a recording has at most 2048 samples at 2 MS/s and at least 3000 at 4 MS/s: the number tells which filter made it
// Entry points: use the vector version once it has matched the plain one, otherwise (or when switched off) the plain one.
int elrs_lora_stage1_auto(const uint32_t *words, int n, int16_t *dst) {
    if (elrs_fast && elrs_vec_ddc && elrs_vec_s1_diff >= 0) { int16_t st[16] __attribute__((aligned(16))) = {0}; fast_first(words, dst, n / 8, st); return n / 8; }
    if (!elrs_vec_ddc || elrs_vec_s1_diff > 40) return elrs_lora_stage1_words_fs4(words, n, dst);
    int16_t state[8] __attribute__((aligned(16))) = {0}, x0[2];
    const int m = n / 4 - 1;
    vec_stage1_packed(words, x0, 1, state); vec_stage1_packed(words + 4, dst, m, state);      // first output has no history
    if (elrs_vec_s1_diff < 0) {
        int16_t t[2 * S1L / 4]; int d = 0;
        int k = elrs_lora_stage1_words_fs4(words, S1L, t);
        for (int i = 0; i < 2 * k; i++) { int e = t[i] - dst[i]; if (e < 0) e = -e; if (e > d) d = e; }
        elrs_vec_s1_diff = d;
    }
    return m;
}
// Compare the vector filter with the plain one on fixed noise, once, before the link starts. (On live packets the result depended on
// timing: a start at 500 Hz could fail it and leave the slow filter on.) Normal here: 246 per mille, the plain filter has more taps.
void elrs_vec_stage23_check(int16_t *s1, int16_t *dst, void *fscratch) {
    enum { M = 1200 };
    uint32_t r = 0x12345678u; float es = 0, ss = 0;
    for (int i = 0; i < 2 * (M + 40); i++) { r ^= r << 13; r ^= r >> 17; r ^= r << 5; s1[i] = (int16_t)((int)(r & 4095) - 2048); }
    const int ny = elrs_vec_stage23(s1, M, dst), nf = stage23(s1, M, (cf *)fscratch); const cf *f = (const cf *)fscratch;
    for (int i = 0; i < ny && i < nf; i++) {
        float a = f[i].r * ELRS_SC16_SCALE, b = f[i].i * ELRS_SC16_SCALE, x = dst[2 * i] - a, y = dst[2 * i + 1] - b;
        ss += a * a + b * b; es += x * x + y * y;
    }
    elrs_vec_s23_permille = nf != ny || nf < 100 ? 1000 : (int)(1000 * sqrtf(es / (ss + 1)));
}
int elrs_lora_stage23_auto(const int16_t *s1, int m, int16_t *dst, void *fscratch) {
    if (m <= FAST_MAX) { elrs_fast_t f; fast_start(&f); while (fast_part(&f, s1, 0, m, dst, ELRS_MAX_CH_SAMP)) if (f.at + 8 > m) break; return f.out; }
    if (!elrs_vec_ddc || elrs_vec_s23_permille > 300 || elrs_vec_s23_permille < 0) return elrs_lora_stage23_q16(s1, m, dst, fscratch);
    return elrs_vec_stage23(s1, m, dst);
}

// Whole packet (250 Hz: 22 symbols, 500 Hz: 20): turn the symbol spectra into soft bits (each symbol scaled by its own energy, so a burst counts little),
// add up the 8 bits of every (8,4) codeword and take the best of its 16 candidates. out: timing and reference from the timed search.
int elrs_list = 1, elrs_list_ref_ok, elrs_list_dmax = 100; uint16_t elrs_list_ref[4];
unsigned elrs_list_tries, elrs_list_ok, elrs_list_implaus, elrs_list_shadow_n, elrs_list_shadow_hit;
int elrs_lora_soft_fix(const int16_t *ch, int ny, const elrs_lora_cfg_t *cfg, uint16_t expect, elrs_lora_decode_t *out) {
    static const uint8_t cw[16] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17, 0xe8, 0x39, 0x9a, 0x4b, 0x5c, 0x8d, 0x2e, 0xff};
    float soft[8][16]; memset(soft, 0, sizeof soft);
    const int used = soft_n, sf = cfg->sf, cr = cfg->cr, M = 1 << sf, total = 16 * cr;      // spectra kept by the timed search, 64 words per symbol
    for (int j = 0; j < used; j++) {
        const int32_t *p = soft_store + 64 * j; int32_t v[64]; float sum = 0;
        for (int g = 0; g < M; g++) { int z = g ^ (g >> 1); z ^= z >> 2; z ^= z >> 4; v[g] = p[(z + out->kfix) & (M - 1)]; }       // by transmitted bits
        for (int k = 0; k < M; k += 2) sum += (float)v[k] + (float)v[k + 1];
        const float s = 1.0f / sqrtf(sum + 1.0f);
        for (int b = 0, n = M; b < sf; b++, n >>= 1) {        // strongest bin with this bit 0 and 1, then merge the pairs for the next bit
            int32_t m0 = 0, m1 = 0;
            for (int k = 0; k < n; k += 2) {
                const int32_t x = v[k], y = v[k + 1];
                if (x > m0) m0 = x;
                if (y > m1) m1 = y;
                v[k / 2] = x > y ? x : y;
            }
            int t = sf * j + b; if (t >= total) t -= total - 1;
            soft[t / 16][t % 16] += (sqrtf((float)m1) - sqrtf((float)m0)) * s;
        }
    }
    if (used < 14) return 0;
    uint8_t nib[16], nib2[16]; float marg[16];
    for (int k = 0; k < 16; k++) {
        float best = -1e9f, sec = -1e9f; nib2[k] = 0;
        for (int c = 0; c < 16; c++) {
            float m = 0; for (int i = 0; i < cr; i++) m += cw[c] >> i & 1 ? soft[i][k] : -soft[i][k];
            if (m > best) { sec = best; nib2[k] = nib[k]; best = m; nib[k] = (uint8_t)c; }
            else if (m > sec) { sec = m; nib2[k] = (uint8_t)c; }
        }
        marg[k] = best - sec;
    }
    for (int j = 0; j < 8; j++) out->payload[j] = (uint8_t)(nib[2 * j] | nib[2 * j + 1] << 4);
    whiten(out->payload, 8); out->have_payload = true; out->miss_bits = 0;
    if (elrs_ota4_solve_init(out->payload) == (int)expect) return 1;
    // List: put the runner-up codeword into each of the 3 least certain nibbles. A candidate must pass the CRC and be an
    // RC packet whose 4 channels are within elrs_list_dmax of the last good packet (random noise passes that ~1 in 4000).
    if (!elrs_list || !elrs_list_ref_ok) return 0;
    for (int t = 0; t < 3; t++) {
        int kmin = -1; for (int k = 0; k < 16; k++) if (marg[k] >= 0 && (kmin < 0 || marg[k] < marg[kmin])) kmin = k;
        if (kmin < 0) break;
        marg[kmin] = -1;
        uint8_t q[8];
        for (int j = 0; j < 8; j++) { uint8_t a = 2 * j == kmin ? nib2[kmin] : nib[2 * j], b = 2 * j + 1 == kmin ? nib2[kmin] : nib[2 * j + 1]; q[j] = (uint8_t)(a | b << 4); }
        whiten(q, 8);
        int ini = elrs_ota4_solve_init(q);
        elrs_list_tries++;
        if (ini != (int)expect) { if (ini >= 0) { int x = (ini ^ expect) & 0x3fff; elrs_list_shadow_n++; if (x > 0 && x < 1024) elrs_list_shadow_hit++; } continue; }
        if ((q[0] & 3) != 0) { elrs_list_implaus++; continue; }
        uint16_t ch[4]; elrs_ota4_channels(q, ch); int ok = 1;
        for (int c = 0; c < 4; c++) { int d = (int)ch[c] - (int)elrs_list_ref[c]; if (d < 0) d = -d; if (d > elrs_list_dmax) ok = 0; }
        if (!ok) { elrs_list_implaus++; continue; }
        memcpy(out->payload, q, 8); elrs_list_ok++;
        return 1;
    }
    return 0;
}
