// SPDX-License-Identifier: GPL-3.0-or-later
// One-stage receive filter for the classic ESP32 (see design_fir.py), using the LX6 MAC16 unit: a multiply-add and a load per cycle.
#pragma once
#include <stdint.h>
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define FIR_MEM DRAM_ATTR __attribute__((aligned(4)))
#define FIR_HOT IRAM_ATTR __attribute__((noinline))      // inlined copies would run from flash
#else
#define FIR_MEM __attribute__((aligned(4)))
#define FIR_HOT
#endif
#include "fir_taps.h"
_Static_assert(FIR_L % 4 == 0, "four taps per round");
static int32_t fir_plain(const uint32_t *w, const int16_t *c, int swap) {
    int32_t a = 0;
    for (int i = 0; i < FIR_L; i++) { int hi = (i & 1) ^ swap; a += (int32_t)(hi ? (int16_t)(w[i] >> 16) : (int16_t)w[i]) * c[i]; }
    return a;
}
#if defined(ESP_PLATFORM) && defined(__XTENSA__)
#define FIR_ASM(even, odd) \
    __asm__ volatile("movi.n %0, 0\n wsr %0, acclo\n wsr %0, acchi\n addi %1, %1, -4\n addi %2, %2, -4\n" \
        " ldinc m0, %1\n ldinc m1, %1\n ldinc m2, %2\n ldinc m3, %2\n loopnez %3, 1f\n" \
        " mula.dd." even ".ldinc m0, %1, m0, m2\n mula.dd." odd ".ldinc m1, %1, m1, m2\n ldinc m2, %2\n" \
        " mula.dd." even ".ldinc m0, %1, m0, m3\n mula.dd." odd ".ldinc m1, %1, m1, m3\n ldinc m3, %2\n1:\n rsr %0, acclo\n" \
        : "=&a"(a), "+a"(w), "+a"(c) : "a"(FIR_L / 4) : "memory", "acc")
static inline int32_t __attribute__((always_inline)) fir_r(const uint32_t *w, const int16_t *c) { int32_t a; FIR_ASM("ll", "hh"); return a; }
static inline int32_t __attribute__((always_inline)) fir_j(const uint32_t *w, const int16_t *c) { int32_t a; FIR_ASM("hl", "lh"); return a; }
#else
static inline int32_t fir_r(const uint32_t *w, const int16_t *c) { return fir_plain(w, c, 0); }
static inline int32_t fir_j(const uint32_t *w, const int16_t *c) { return fir_plain(w, c, 1); }
#endif
// For the self-check: one output through the fast path.
static void FIR_HOT __attribute__((unused)) fir_once(const uint32_t *w, int p, int32_t *a, int32_t *b) { *a = fir_r(w, fir_c[p][0]); *b = fir_j(w, fir_c[p][1]); }
// Raw dump words -> filter format, in place.
static void FIR_HOT fir_prepare(uint32_t *w, int n) {
    for (uint32_t *e = w + (n & ~3); w < e; w += 4) {
        uint32_t a = w[0], b = w[1], c = w[2], d = w[3]; const uint32_t f = 1u << 25;
        a = (a << 6) ^ f; b = (b << 6) ^ f; c = (c << 6) ^ f; d = (d << 6) ^ f;
        w[0] = a; w[1] = b; w[2] = c; w[3] = d;
    }
}
// n prepared words -> complex float pairs at 1.625 MS/s. Returns the number of outputs (at most max).
static int FIR_HOT fir_run(const uint32_t *w, int n, float *dst, int max) {
    int s = FIR_START, p = 0, out = 0;
    for (; s + FIR_L + 2 <= n && out < max; out++) {          // the last loads read two words ahead
        const float r = (float)(fir_r(w + s, fir_c[p][0]) - fir_bias[p][0]), j = (float)(fir_j(w + s, fir_c[p][1]) - fir_bias[p][1]);
        switch (s & 3) {                                       // times (-j)^s
        case 0: dst[0] = r; dst[1] = j; break;
        case 1: dst[0] = j; dst[1] = -r; break;
        case 2: dst[0] = -r; dst[1] = -j; break;
        default: dst[0] = -j; dst[1] = r;
        }
        if (elrs_mirror) dst[1] = -dst[1];
        dst += 2; s += fir_adv[p]; if (++p == 13) p = 0;
    }
    return out;
}
