// SPDX-License-Identifier: GPL-3.0-or-later
// ExpressLRS FLRC packets (SX1280, 0.65 Mb/s, coding rate 1/2, 8 bytes) from samples at 1.625 MS/s, 2.5 per bit.
// On the air: 21 known preamble bits, 32 bits sync word (from the UID), then 88 information bits (8 bytes, CRC-24) and 6 zero bits through
// the usual K=7 code (133, 171 octal), no interleaver. MSK: comparing two samples 2 bits apart gives 1 ^ b[k+1] ^ b[k-1] without knowing the phase.
#pragma once
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#ifndef FLRC_ATTR
#define FLRC_ATTR
#endif
enum { FLRC_HEAD = 53, FLRC_INFO = 88, FLRC_CODE = 2 * FLRC_INFO, FLRC_MAXWIN = 700, FLRC_SPAN = 578 };       // SPAN: samples from the first known bit to the last code bit
typedef struct { uint8_t p[11]; float t, clear, cfo; int cost; } flrc_out_t;     // t: sample of the first known bit, clear: 0-1, cfo: Hz, cost: 0 = perfect
typedef struct { float re[2 * FLRC_MAXWIN], im[2 * FLRC_MAXWIN], mag[2 * FLRC_MAXWIN]; uint8_t back[FLRC_INFO + 6][64]; } flrc_work_t;
#ifndef FLRC_WORK
static flrc_work_t flrc_mem;
#define FLRC_WORK (&flrc_mem)
#endif
#define flrc_re (FLRC_WORK->re)
#define flrc_im (FLRC_WORK->im)
#define flrc_mag (FLRC_WORK->mag)
#define flrc_back (FLRC_WORK->back)
static float flrc_sign[52], flrc_join[2]; static uint8_t flrc_label[64];
static void flrc_init(uint32_t sync) {           // sync word: UID bytes 2 to 5, the last one xor the OTA version
    static const char pre[] = "111100100110100100101"; uint8_t b[FLRC_HEAD];
    for (int k = 0; k < 21; k++) b[k] = (uint8_t)(pre[k] - '0');
    for (int k = 0; k < 32; k++) b[21 + k] = (sync >> (31 - k)) & 1;
    for (int k = 0; k < 52; k++) flrc_sign[k] = (1 ^ b[k + 1] ^ (k ? b[k - 1] : 1)) ? 1.f : -1.f;      // checked against recordings for k = 0
    for (int k = 0; k < 2; k++) flrc_join[k] = b[51 + k] ? -1.f : 1.f;       // the first two code bits are compared with the last two of the sync word
    for (int s = 0; s < 64; s++) flrc_label[s] = (uint8_t)(__builtin_parity((s << 1) & 0x6d) | __builtin_parity((s << 1) & 0x4f) << 1);   // code bits for a 0; a 1 inverts both
}
// Decodes one packet whose first known bit is between samples `from` and `to` of q (pairs I, Q). False when it is not clear.
static bool FLRC_ATTR flrc_decode(const int16_t *q, int ny, int from, int to, flrc_out_t *o) {
    if (from < 0) from = 0;
    if (to > ny - FLRC_SPAN - 2) to = ny - FLRC_SPAN - 2;
    if (to < from) return false;
    if (to - from > FLRC_MAXWIN - 150) to = from + FLRC_MAXWIN - 150;
    const int n0 = to - from + 135; const int16_t *a = q + 2 * from;
    for (int k = 0; k < n0; k++) {               // x[k+5] * conj(x[k]), then the points halfway
        const float i0 = a[2*k], q0 = a[2*k+1], i1 = a[2*k+10], q1 = a[2*k+11]; flrc_re[2*k] = i1 * i0 + q1 * q0; flrc_im[2*k] = q1 * i0 - i1 * q0;
        flrc_mag[2*k] = fabsf(flrc_re[2*k]) + fabsf(flrc_im[2*k]);
        if (k) { flrc_re[2*k-1] = (flrc_re[2*k-2] + flrc_re[2*k]) * .5f; flrc_im[2*k-1] = (flrc_im[2*k-2] + flrc_im[2*k]) * .5f; flrc_mag[2*k-1] = (flrc_mag[2*k-2] + flrc_mag[2*k]) * .5f; }
    }
    float best = 0, br = 1, bi = 0; int at = 0;
    for (int h = 0, end = 2 * (to - from), step = 2; h <= end; h += step) {        // whole samples until it is clear, then every half sample next to it
        float r = 0, i = 0, m = 1; const float *R = flrc_re + h, *I = flrc_im + h, *M = flrc_mag + h;
        for (int k = 0; k < 52; k++, R += 5, I += 5, M += 5) { const float s = flrc_sign[k]; r += s * *R; i += s * *I; m += *M; }
        const float v = (r * r + i * i) / (m * m); if (v > best) { best = v; br = r; bi = i; at = h; }
        if (step == 2 && h >= at + 6 && (best > .37f || h > end - 2)) {      // a half match may be just the edge of the packet
             step = 1; end = at + 3 < end ? at + 3 : end; h = at - 4 < -1 ? -1 : at - 4; }        // h++ follows
    }
    o->t = from + at * .5f; o->clear = sqrtf(best); o->cfo = atan2f(bi, br) * (1.625e6f / (5 * 6.2831853f));
    if (o->clear < .45f) return false;
    const float g = 1 / sqrtf(br * br + bi * bi); br *= g; bi *= g;
    // soft code bits, scaled so that a typical one is 64
    const int steps = 2 * from + at + 5 * (52 + FLRC_CODE + 12) + 12 < 2 * ny ? FLRC_INFO + 6 : FLRC_INFO, codes = 2 * steps;       // with the 6 zero bits that end the code, if recorded
    float s[FLRC_CODE + 12], sum = 1; const int h0 = 2 * from + at + 5 * 52;
    for (int k = 0; k < codes; k++) {
        const int h = h0 + 5 * k, n = h >> 1; float r = 0, i = 0;
        for (int e = 0; e <= (h & 1); e++) { const int16_t *z = q + 2 * (n + e); r += (float)z[10] * z[0] + (float)z[11] * z[1]; i += (float)z[11] * z[0] - (float)z[10] * z[1]; }
        s[k] = (r * br + i * bi) * (h & 1 ? .5f : 1.f); sum += fabsf(s[k]);
    }
    s[0] *= flrc_join[0]; s[1] *= flrc_join[1];
    // No wrong code bit: run the code backwards. Same result as the search below, which is for damaged packets. The register starts with ones.
    // The SX1280 leaves the first CRC bit out of its first code bit; here that shows in bits 128 and 130.
    {
        uint8_t d[11] = {0}; int e = 63, w = 0, w64 = 0, t = 0;
        for (; t < FLRC_INFO; t++) {
            const int x = s[2*t] > 0, y = s[2*t+1] > 0, l = flrc_label[e], u = (l >> 1 ^ y) & 1;
            w ^= 1 ^ u; if (t == 64) w64 = w;
            if (((l ^ x) & 1) != (u ^ (t == 64 || t == 65 ? w64 : 0))) break;
            d[t >> 3] |= (uint8_t)(w << (7 - (t & 7))); e = (e << 1 | u) & 63;
        }
        if (t == FLRC_INFO) { memcpy(o->p, d, sizeof d); o->cost = 0; return true; }
    }
    s[128] = s[130] = 0;
    const float f = 64 * codes / sum; int32_t pm[2][64]; for (int k = 0; k < 64; k++) pm[0][k] = 1 << 20; pm[0][63] = 0;     // the register holds ones: "no change" bits
    int32_t cost = 0;
    for (int t = 0; t < steps; t++) {        // u[t] = 1 ^ w[t] ^ w[t-1] goes through the same code
        int x = (int)(s[2*t] * f), y = (int)(s[2*t+1] * f); x = x > 127 ? 127 : x < -127 ? -127 : x; y = y > 127 ? 127 : y < -127 ? -127 : y;
        const int32_t c[4] = { (x > 0 ? x : 0) + (y > 0 ? y : 0), (x < 0 ? -x : 0) + (y > 0 ? y : 0), (x > 0 ? x : 0) + (y < 0 ? -y : 0), (x < 0 ? -x : 0) + (y < 0 ? -y : 0) };
        const int32_t *p = pm[t & 1]; int32_t *z = pm[~t & 1]; uint8_t *k = flrc_back[t];
        for (int j = 0; j < 32; j++) {           // states j and j+32 lead to 2j and 2j+1
            const int l0 = flrc_label[j], l1 = flrc_label[j + 32]; const int32_t a0 = p[j] + c[l0], a1 = p[j+32] + c[l1], b0 = p[j] + c[l0 ^ 3], b1 = p[j+32] + c[l1 ^ 3];
            z[2*j] = a0 <= a1 ? a0 : a1; k[2*j] = a0 > a1; z[2*j+1] = b0 <= b1 ? b0 : b1; k[2*j+1] = b0 > b1;
        }
    }
    const int32_t *p = pm[steps & 1]; int e = 0; for (int k = 1; k < 64; k++) if (p[k] < p[e]) e = k;
    if (steps > FLRC_INFO) e = p[63] <= p[31] ? 63 : 31;     // zeros: "no change" again, except perhaps at the first
    cost = p[e]; uint8_t u[FLRC_INFO + 6]; for (int t = steps - 1; t >= 0; t--) { u[t] = e & 1; e = e >> 1 | flrc_back[t][e] << 5; }
    memset(o->p, 0, sizeof o->p); int w = 0; for (int t = 0; t < FLRC_INFO; t++) { w ^= 1 ^ u[t]; o->p[t >> 3] |= (uint8_t)(w << (7 - (t & 7))); }
    o->cost = cost; return true;
}
// Next place after `from` where the level doubles: a packet's first known bit comes 0-80 samples later. -1: none.
static int FLRC_ATTR flrc_rise(const int16_t *q, int ny, int from) {
    enum { B = 32 }; int low = 1 << 30, prev = 0;
    for (int k = 0; k + B <= ny; k += B) { int e = 0; for (int n = 0; n < 2 * B; n += 3) e += abs(q[2 * k + n]); if (e < low) low = e; }
    for (int k = from & ~(B - 1); k + B <= ny; k += B) {
        int e = 0; for (int n = 0; n < 2 * B; n += 3) e += abs(q[2 * k + n]);
        if (e > 3 * low + 100 && (k == from || prev * 2 < e)) return k;
        prev = e;
    }
    return -1;
}
static uint32_t flrc_crc24(const uint8_t *d, int n, uint32_t c) {
    while (n--) { c ^= (uint32_t)*d++ << 16; for (int b = 0; b < 8; b++) c = (c << 1 ^ (c & 0x800000 ? 0x5D6DCB : 0)) & 0xffffff; }
    return c;
}
