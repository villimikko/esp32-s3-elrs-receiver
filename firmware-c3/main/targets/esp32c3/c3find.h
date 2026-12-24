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
// Offset in MHz (-7 ... 7) of a channel that is 2.25 times as strong as usual (noise: about once in 7 s) and stands alone (Wi-Fi fills them all), or 99. The middle one holds the
// receiver's own DC offset and is not used.
static int HOT find_channel(const uint32_t *w, int n) {
    uint32_t e[16]; find_energy(w, n, e); int b = 1, wide = 0;
    for (int k = 1; k < 16; k++) if (k != 8 && e[k] > e[b]) b = k;
    for (int k = 1; k < 16; k++) if (k != 8 && e[k] > e[b] / 8 && e[k] / 3 > find_floor[k] / 2) wide++;
    const bool hit = find_floor[b] && e[b] / 9 > find_floor[b] / 4 && wide <= 3;
    for (int k = 0; k < 16; k++) { const uint32_t f = find_floor[k], v = f && e[k] / 3 > f ? 3 * f : e[k]; find_floor[k] = f ? f + ((int32_t)(v - f) >> 5) : v + 1; }
    return hit ? b < 8 ? b : b - 16 : 99;
}
// Weak signals: the energy shares (1/256) of a window's tones, added up over several windows. In noise each is 256 / L_N on average.
static void HOT find_add(int32_t t, bool up, uint32_t *sum, uint32_t most) {
    lora_fetch(t, up); lora_fft(); const uint32_t scale = (uint32_t)(((uint64_t)1 << (40 - L_SF)) / L_energy);
    for (int k = 0; k < L_N; k++) { const int32_t x = L_re[k] >> 3, y = L_im[k] >> 3; const uint32_t v = (uint32_t)(((uint64_t)(uint32_t)(x * x + y * y) * scale) >> 32); sum[k] += v < most ? v : most; }
}
static uint32_t find_top(const uint32_t *sum, int *pos) {         // the largest, and its place in 1/16 bin
    int b = 0; const int m = L_N - 1; for (int k = 1; k <= m; k++) if (sum[k] > sum[b]) b = k;
    const int l = (int)sum[(b - 1) & m], r = (int)sum[(b + 1) & m], c = (int)sum[b], d = 2 * c - l - r; *pos = 16 * b + (d > 0 ? 8 * (r - l) / d : 0); return sum[b];
}
// The same up-chirp tone all through L_buf (252 us)? One window alone is not enough. Noise passes about once in 400 recordings.
static bool find_preamble(void) {
    uint32_t sum[64] = {0}; int pos; const int32_t end = (L_n - 8) * 13; L_rot = 0; const uint32_t most = L_SF == 6 ? 40 : 80;
    for (int32_t t = 40; t + SYM < end; t += SYM) find_add(t, true, sum, most);
    return find_top(sum, &pos) > (L_SF == 6 ? 60u : 160u);
}
// Which spreading factor does the preamble in L_buf have? 6, 5, or 0: none.
static int find_sf(int first) {
    for (int k = 0; k < 2; k++) { L_SF = k ? 11 - first : first; L_N = 1 << L_SF; if (find_preamble()) return L_SF; }
    return 0;
}
// As lora_sfd(), for weaker signals: the two down-chirps count together, and so do up to four chirps of the preamble before them.
static bool find_sfd(int32_t *sfd, int *c16) {
    uint32_t p[3][64], best = 0; int32_t bt = 0; int down = 0, up, pos; const int32_t end = (L_n - 8) * 13; const int m = 16 * L_N; L_rot = 0;
    for (int j = 0; 40 + j * (SYM / 2) + SYM < end; j++) {
        uint32_t *const now = p[j % 3], both[64]; memset(now, 0, sizeof p[0]); find_add(40 + j * (SYM / 2), false, now, 256); if (j < 2) continue;
        for (int k = 0; k < L_N; k++) both[k] = now[k] + p[(j + 1) % 3][k];
        const uint32_t v = find_top(both, &pos); if (v > best) { best = v; bt = 40 + (j - 2) * (SYM / 2); down = pos; }
    }
    if (best < (L_SF == 6 ? 56u : 112u)) return false;
    uint32_t sum[64] = {0}; int n = 0; for (int k = 3; k < 7; k++) if (bt - k * SYM > 40) { find_add(bt - k * SYM, true, sum, 256); n++; }
    if (n < 2) { memset(sum, 0, sizeof sum); if (bt + 17 * SYM / 4 > end) return false; find_add(bt + 9 * SYM / 4, true, sum, 256); find_add(bt + 13 * SYM / 4, true, sum, 256); }      // too close to the start: the two fixed chirps after them (code 1)
    (void)find_top(sum, &up); if (n < 2) up -= 16;
    int c = wrap16(up + down) >> 1; if (c > 8 * L_N / 2) c -= 8 * L_N; if (c < -8 * L_N / 2) c += 8 * L_N;     // up = delay + offset, down = offset - delay
    const int delay = (up - c) & (m - 1); int s1 = -1; int32_t at = 0;
    for (int32_t s = bt - delay * CHIP / 16 - 2 * SYM; s <= bt + SYM; s += SYM / 2) {
        int qa, qb; if (s < 0 || s + 2 * SYM > end) continue;
        (void)lora_peak(s, false, &qa); (void)lora_peak(s + SYM, false, &qb); if (qa + qb > s1) { s1 = qa + qb; at = s; }
    }
    if (s1 < 0) return false;
    *sfd = at; *c16 = c; return true;
}
