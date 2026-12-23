// SPDX-License-Identifier: GPL-3.0-or-later
// Fast search: one recording at 16 MS/s holds 16 of the 80 channels at once. A 32 us piece of it tells which one a packet is on. No hardware here; also builds on a PC.
#pragma once
#include "c3lora.h"
enum { FIND_WORDS = 512 };
static uint32_t find_floor[16];                                   // usual energy of each channel
// Energy of the 16 channels around the tuned one: a 16-point Fourier transform for every microsecond. e[k]: k MHz above, 16 - k: below.
static void HOT find_energy(const uint32_t *w, int n, uint32_t e[16]) {
    static C3TAB const uint8_t rev[16] = {0,8,4,12,2,10,6,14,1,9,5,13,3,11,7,15};
    static C3TAB const int16_t tw[8][2] = {{4096,0},{3784,-1567},{2896,-2896},{1567,-3784},{0,-4096},{-1567,-3784},{-2896,-2896},{-3784,-1567}};
    memset(e, 0, 16 * sizeof *e);
    for (const uint32_t *end = w + n; w < end; w += 16) {
        int32_t re[16], im[16];
        for (int i = 0; i < 16; i += 4) {
#define IN(j, a, b) const uint32_t x##j = C3_PAIR((int32_t)(w[rev[i + j]] << 22) >> 22, (int32_t)(w[rev[i + j]] << 12) >> 22); const int32_t a = (int32_t)x##j >> 16, b = (int16_t)x##j;
            IN(0, a0, b0) IN(1, a1, b1) IN(2, a2, b2) IN(3, a3, b3)
#undef IN
            const int32_t ar = a0 + a1, ai = b0 + b1, br = a0 - a1, bi = b0 - b1, cr = a2 + a3, ci = b2 + b3, dr = a2 - a3, di = b2 - b3;
            re[i] = ar + cr; im[i] = ai + ci; re[i+2] = ar - cr; im[i+2] = ai - ci; re[i+1] = br + di; im[i+1] = bi - dr; re[i+3] = br - di; im[i+3] = bi + dr;
        }
        for (int h = 4, st = 2; h < 16; h *= 2, st /= 2) for (int j = 0; j < h; j++) {
            const int32_t c = tw[j * st][0], s = tw[j * st][1];
            for (int i = j; i < 16; i += 2 * h) { const int32_t xr = re[i+h], xi = im[i+h], r = (xr * c - xi * s) >> 12, m = (xr * s + xi * c) >> 12; re[i+h] = re[i] - r; im[i+h] = im[i] - m; re[i] += r; im[i] += m; }
        }
        for (int k = 0; k < 16; k++) e[k] += (uint32_t)(re[k] * re[k] + im[k] * im[k]) >> 8;
    }
}
// Offset in MHz (-7 ... 7) of a channel that is 4 times as strong as usual and stands alone (Wi-Fi fills them all), or 99. The middle one holds the
// receiver's own DC offset and is not used.
static int HOT find_channel(const uint32_t *w, int n) {
    uint32_t e[16]; find_energy(w, n, e); int b = 1, wide = 0;
    for (int k = 1; k < 16; k++) if (k != 8 && e[k] > e[b]) b = k;
    for (int k = 1; k < 16; k++) if (k != 8 && e[k] > e[b] / 8) wide++;
    const bool hit = find_floor[b] && e[b] / 4 > find_floor[b] && wide <= 3;
    for (int k = 0; k < 16; k++) { const uint32_t f = find_floor[k], v = f && e[k] / 4 > f ? 4 * f : e[k]; find_floor[k] = f ? f + ((int32_t)(v - f) >> 5) : v + 1; }
    return hit ? b < 8 ? b : b - 16 : 99;
}
// Which spreading factor does the preamble in L_buf have? 6, 5, or 0: none.
static int find_sf(int first) {
    for (int k = 0; k < 2; k++) { L_SF = k ? 11 - first : first; L_N = 1 << L_SF; if (lora_preamble()) return L_SF; }
    return 0;
}
