// SPDX-License-Identifier: GPL-3.0-or-later
// Samples for replies at the slow LoRa rates and FLRC: 40 MS/s, I and Q as 10-bit numbers in one word. Everything comes from a phase counter
// and a table with one turn of a circle, so a whole FLRC packet takes about half a millisecond to make.
#pragma once
#include <math.h>
#include <stdint.h>
#include "elrs_slow.h"
#ifndef WAVE_ATTR
#define WAVE_ATTR
#endif
enum { WAVE_TURN = 512, WAVE_CODES = 72, WAVE_DOWN = -1, WAVE_QUARTER = -2, FLRC_LEAD_BITS = 14, FLRC_AIR_BITS = FLRC_LEAD_BITS + 241 };
static void wave_turn(uint32_t *tab, float a, float mi, float mq, float di, float dq) {       // mi, mq, di, dq: correction of the mixer's errors
    const float wc = cosf(6.2831853f / WAVE_TURN), ws = sinf(6.2831853f / WAVE_TURN); float c = a * cosf(3.14159265f / WAVE_TURN), s = a * sinf(3.14159265f / WAVE_TURN);
    for (int k = 0; k < WAVE_TURN; k++) {
        int i = lrintf(c + mi * c + mq * s + di), q = lrintf(s + mq * c - mi * s + dq);
        i = i > 511 ? 511 : i < -511 ? -511 : i; q = q > 511 ? 511 : q < -511 ? -511 : q; tab[k] = (i & 1023u) | (q & 1023u) << 10;
        const float t = c * wc - s * ws; s = s * wc + c * ws; c = t;
    }
}
static int wave_period(int sf) { return (640 << sf) / 13; }                 // samples per symbol, rounded down
// One rising chirp, `n` samples from its start at the lowest frequency
static void WAVE_ATTR wave_chirp(uint32_t *d, int n, int sf, const uint32_t *tab) {
    const double a = 13.0 / (640 << sf), M = 1 << sf; uint32_t ph = 0, inc = (uint32_t)(int32_t)llrint((M / 2 * a * a - M / 2 * a) * 4294967296.0); const uint32_t dd = (uint32_t)llrint(M * a * a * 4294967296.0);
    for (int k = 0; k < n; k++) { d[k] = tab[ph >> 23]; ph += inc; inc += dd; }
}
// The symbols of a packet: values, WAVE_DOWN and WAVE_QUARTER. SF7 and SF8, 8 bytes.
static int wave_codes(const uint8_t p[8], int sf, int cr, int preamble, int16_t *c) {
    const slow_fmt_t f = {sf, cr, 8}; const int total = cr * 16, n = slow_symbols(&f); uint16_t plane[8] = {0}; uint8_t w = 255; int m = 0;
    for (int j = 0; j < 8; j++) {
        const unsigned b = p[j] ^ w; w = (uint8_t)(w << 1 | (((w >> 7) ^ (w >> 5) ^ (w >> 4) ^ (w >> 3)) & 1));
        for (int k = 0; k < 4; k++) plane[k] |= (uint16_t)((((b >> k) & 1) | ((b >> (k + 3)) & 2)) << (2 * j));
    }
    plane[4] = plane[0] ^ plane[1] ^ plane[2]; plane[5] = plane[1] ^ plane[2] ^ plane[3]; plane[6] = plane[0] ^ plane[1] ^ plane[3]; plane[7] = plane[0] ^ plane[2] ^ plane[3];
    while (m < preamble) c[m++] = 0;
    c[m++] = 8; c[m++] = 16; c[m++] = WAVE_DOWN; c[m++] = WAVE_DOWN; c[m++] = WAVE_QUARTER;
    for (int j = 0, at = 0; j < n; j++) {
        const int v = j < 8 ? sf - 2 : sf; int g = 0;                       // the first 8 symbols carry two bits less
        for (int k = 0; k < v; k++) { int i = at + k; if (i >= total) i -= total - 1; g |= ((plane[i / 16] >> (i % 16)) & 1) << k; }
        at += v; if (v < sf) g = g << 2 | (__builtin_popcount((unsigned)g) & 1) << 1;
        g ^= g >> 1; g ^= g >> 2; g ^= g >> 4; c[m++] = (int16_t)((g + 1) & ((1 << sf) - 1));
    }
    return m;
}
// First sample of a symbol in the table: value v starts v chips later. Multiple of 4 for the fast copy.
static inline int wave_offset(int code) { return code <= 0 ? 0 : ((code * 640 + 6) / 13 + 2) & ~3; }
#ifdef ELRS_FLRC_WAVE
// Frequency bits of an FLRC packet, first to last: alternating start, known part, coded 8 bytes + CRC-24 + 6 zeros.
static void wave_flrc_bits(const uint8_t p[11], uint32_t sync, uint8_t r[FLRC_AIR_BITS]) {
    static const char pre[] = "111100100110100100101"; uint8_t b[241];
    for (int k = 0; k < 21; k++) b[k] = (uint8_t)(pre[k] - '0');
    for (int k = 0; k < 32; k++) b[21 + k] = (sync >> (31 - k)) & 1;
    for (int i = 0, w = 0; i < 94; i++) { w = (w << 1 | (i < 88 ? p[i >> 3] >> (7 - (i & 7)) & 1 : 0)) & 127; b[53 + 2 * i] = (uint8_t)__builtin_parity(w & 0x6d); b[54 + 2 * i] = (uint8_t)__builtin_parity(w & 0x4f); }
    for (int k = 0; k < FLRC_LEAD_BITS; k++) r[k] = k & 1;
    for (int k = 0; k < 241; k++) r[FLRC_LEAD_BITS + k] = (uint8_t)((k & 1) ^ b[k] ^ (k ? b[k - 1] : 1) ^ 1);
}
// MSK, 162.5 kHz up or down, edges rounded like a Gaussian filter with BT = 1. Returns the number of samples (15692).
static int WAVE_ATTR wave_flrc(uint32_t *d, const uint8_t r[FLRC_AIR_BITS], float shift_hz, const uint32_t *tab) {
    static float edge[32]; if (edge[31] == 0) for (int k = 0; k < 32; k++) edge[k] = erff((k + .5f) / 64 / (.1325f * 1.41421356f));       // from the middle of an edge outwards, half a bit
    const float dev = 162500 * (4294967296.0f / 40e6f), mid = shift_hz * (4294967296.0f / 40e6f); uint32_t ph = 0; int n = 0;
    for (int k = 0; k < FLRC_AIR_BITS; k++) {
        const float v = r[k] ? dev : -dev, before = k && r[k - 1] != r[k] ? 0 : v, after = k + 1 < FLRC_AIR_BITS && r[k + 1] != r[k] ? 0 : v;
        const int a = (k * 800 + 6) / 13, z = ((k + 1) * 800 + 6) / 13;     // 40 MS/s / 0.65 Mb/s = 800 / 13 samples per bit
        for (int s = 0; s < 32; s++) {                                      // the frequency changes in 64 steps per bit at most
            const int e = a + (z - a) * (s + 1) / 32; const float x = s < 16 ? (before != 0 ? v : v * edge[2 * s + 1]) : (after != 0 ? v : v * edge[63 - 2 * s]);
            const uint32_t inc = (uint32_t)(int32_t)(x + mid); while (n < e) { d[n++] = tab[ph >> 23]; ph += inc; }
        }
    }
    return n;
}
#endif
