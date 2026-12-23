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
enum { WAVE_TURN = 512, WAVE_CODES = 72, WAVE_DOWN = -1, WAVE_QUARTER = -2, FLRC_LEAD_BITS = 25,      // the SX1280 sends 36; more does not fit in one SRAM bank
        FLRC_AIR_BITS = FLRC_LEAD_BITS + 241 };
// mi, mq, di, dq: correction of the mixer's errors; mirror: turn the other way
static void wave_turn(uint32_t *tab, float a, float mi, float mq, float di, float dq, bool mirror) {
    const float wc = cosf(6.2831853f / WAVE_TURN), ws = (mirror ? -1 : 1) * sinf(6.2831853f / WAVE_TURN); float c = a * cosf(3.14159265f / WAVE_TURN), s = (mirror ? -a : a) * sinf(3.14159265f / WAVE_TURN);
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
// The symbols of a packet: values, WAVE_DOWN and WAVE_QUARTER. nb: 8 or 13 bytes.
static int wave_codes(const uint8_t *p, int nb, int sf, int cr, int preamble, int16_t *c) {
    const slow_fmt_t f = {sf, cr, nb}; const int nib = 2 * nb, total = cr * nib, n = slow_symbols(&f); uint32_t plane[8] = {0}; uint8_t w = 255; int m = 0;
    for (int j = 0; j < nb; j++) {
        const unsigned b = p[j] ^ w; w = (uint8_t)(w << 1 | (((w >> 7) ^ (w >> 5) ^ (w >> 4) ^ (w >> 3)) & 1));
        for (int k = 0; k < 4; k++) plane[k] |= (uint32_t)(((b >> k) & 1) | ((b >> (k + 3)) & 2)) << (2 * j);
    }
    plane[4] = plane[0] ^ plane[1] ^ plane[2]; plane[5] = plane[1] ^ plane[2] ^ plane[3]; plane[6] = plane[0] ^ plane[1] ^ plane[3]; plane[7] = plane[0] ^ plane[2] ^ plane[3];
    while (m < preamble) c[m++] = 0;
    c[m++] = 8; c[m++] = 16; c[m++] = WAVE_DOWN; c[m++] = WAVE_DOWN; c[m++] = WAVE_QUARTER;
    if (sf < 7) { c[m++] = 1; c[m++] = 1; }                                 // SF5 and SF6: two fixed symbols
    for (int j = 0, at = 0; j < n; j++) {
        const int v = sf >= 7 && j < 8 ? sf - 2 : sf; int g = 0;                       // the first 8 symbols carry two bits less
        for (int k = 0; k < v; k++) { int i = at + k; if (i >= total) i -= total - 1; g |= ((plane[i / nib] >> (i % nib)) & 1) << k; }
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
    b[53 + 2 * 64] ^= p[8] >> 7;                                            // measured: this code bit does not depend on the first bit of the CRC
    for (int k = 0; k < FLRC_LEAD_BITS; k++) r[k] = (k ^ FLRC_LEAD_BITS) & 1;
    for (int k = 0; k < 241; k++) r[FLRC_LEAD_BITS + k] = (uint8_t)((k & 1) ^ b[k] ^ (k ? b[k - 1] : 1) ^ 1);
}
// MSK, 162.5 kHz up or down, edges rounded like a Gaussian filter with BT = 1. Returns the number of samples (16369).
__attribute__((optimize("O3"))) static int WAVE_ATTR wave_flrc(uint32_t *d, const uint8_t r[FLRC_AIR_BITS], float shift_hz, const uint32_t *tab) {
    enum { STEPS = 8 };                                                     // per half bit with an edge
    const float dev = 162500 * (4294967296.0f / 40e6f), mid = shift_hz * (4294967296.0f / 40e6f); uint32_t ph = 0, inc[2][STEPS]; uint32_t *o = d;
    for (int k = 0; k < STEPS; k++) {                                       // from the middle of an edge outwards
        const float x = erff((k + .5f) / (2 * STEPS) / (.1325f * 1.41421356f)); inc[0][k] = (uint32_t)(int32_t)(mid - dev * x); inc[1][k] = (uint32_t)(int32_t)(mid + dev * x);
    }
    const uint32_t flat[2] = { (uint32_t)(int32_t)(mid - dev), (uint32_t)(int32_t)(mid + dev) };
    for (int k = 0; k < 2 * FLRC_AIR_BITS; k++) {                           // half bits: 400 / 13 samples
        const int b = k >> 1, v = r[b], other = k & 1 ? b + 1 : b - 1, len = ((k + 1) * 400 + 6) / 13 - (k * 400 + 6) / 13;
        if (other < 0 || other >= FLRC_AIR_BITS || r[other] == v) {
            const uint32_t f = flat[v]; int n = len;
            for (; n >= 4; n -= 4, o += 4) { o[0] = tab[ph >> 23]; ph += f; o[1] = tab[ph >> 23]; ph += f; o[2] = tab[ph >> 23]; ph += f; o[3] = tab[ph >> 23]; ph += f; }
            while (n--) { *o++ = tab[ph >> 23]; ph += f; }
        } else for (int s = 0; s < STEPS; s++) {                            // 3 or 4 samples per step
            const uint32_t f = inc[v][k & 1 ? STEPS - 1 - s : s]; const int n = len * (s + 1) / STEPS - len * s / STEPS;
            o[0] = tab[ph >> 23]; ph += f; o[1] = tab[ph >> 23]; ph += f; o[2] = tab[ph >> 23]; ph += f; if (n > 3) { o[3] = tab[ph >> 23]; ph += f; } o += n;
        }
    }
    return (int)(o - d);
}
#endif
