// SPDX-License-Identifier: GPL-3.0-or-later
// Integer-only decoder for ELRS 2.4 GHz 250 Hz packets (LoRa SF6, 812.5 kHz, long interleaver 4/8, 8 bytes) from 1.25 MS/s samples.
// Same code on the ESP8266 and on a PC. Time unit: 1/13 input sample; one chip = 20 units, one symbol = 1280 units (78.77 us).
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "lora_tables.h"
#ifndef HOT
#define HOT
#endif
enum { SYM = 1280, CHIP = 20 };
typedef struct { uint8_t p[8]; int sfd, cfo, cfo16, nsym, par_ok, par_n, fixed, init; } lora_pkt_t;      // sfd: start of the first down-chirp, units; cfo in bins
// ELRS mirrors its LoRa signal (inverted I/Q) for the binding phrases whose last UID byte is odd. This decoder was made for that kind;
// L_mirror turns the samples of the other kind around. Frequency offsets then come out with the opposite sign.
static bool L_mirror;
static const uint32_t *L_buf; static int L_n;
static int32_t L_re[64], L_im[64]; static uint32_t L_energy; static int L_pos, L_rot;     // tone position in 1/16 bin; fractional frequency offset removed from up-chirps, 1/8 bin

// One symbol of 64 chips starting at time t: interpolate, multiply with the chirp (up: remove an up-chirp).
static void HOT lora_fetch(int32_t t, bool up) {
    int32_t i = t / 13, ph = t % 13; uint32_t e = 0;
    for (int k = 0; k < 64; k++) {
        int32_t a = 0, b = 0;
        if (i >= 3 && i + 4 < L_n) {
            const uint32_t *x = L_buf + i - 3; const int16_t *h = L_FIR[ph];
#define TAP(j) a += h[j] * ((int32_t)x[j] >> 16); b += h[j] * (int16_t)x[j];
            TAP(0) TAP(1) TAP(2) TAP(3) TAP(4) TAP(5) TAP(6) TAP(7)
#undef TAP
            a >>= 11; b >>= 11;                         // at most about 11 bits
            if (L_mirror) b = -b;
        }
        e += (uint32_t)(a * a + b * b) >> 6;
        const int32_t c = up ? L_UP[L_rot][k][0] : L_CH[k][0], s = up ? L_UP[L_rot][k][1] : -L_CH[k][1]; const int r = L_REV[k];
        L_re[r] = (a * c - b * s) >> 12; L_im[r] = (a * s + b * c) >> 12;
        i += 1; ph += 7; if (ph >= 13) { ph -= 13; i++; }          // 20/13 input samples per chip
    }
    L_energy = e ? e : 1;
}
static void HOT lora_fft(void) {
    for (int i = 0; i < 64; i += 4) {                              // first two stages need no multiplications
        const int32_t ar = L_re[i] + L_re[i+1], ai = L_im[i] + L_im[i+1], br = L_re[i] - L_re[i+1], bi = L_im[i] - L_im[i+1];
        const int32_t cr = L_re[i+2] + L_re[i+3], ci = L_im[i+2] + L_im[i+3], dr = L_re[i+2] - L_re[i+3], di = L_im[i+2] - L_im[i+3];
        L_re[i] = ar + cr; L_im[i] = ai + ci; L_re[i+2] = ar - cr; L_im[i+2] = ai - ci;
        L_re[i+1] = br + di; L_im[i+1] = bi - dr; L_re[i+3] = br - di; L_im[i+3] = bi + dr;
    }
    for (int h = 4, st = 8; h < 64; h *= 2, st /= 2)
        for (int j = 0; j < h; j++) {
            const int32_t c = L_TW[j * st][0], s = L_TW[j * st][1];
            for (int i = j; i < 64; i += 2 * h) {
                const int32_t xr = L_re[i+h], xi = L_im[i+h], r = (xr * c - xi * s) >> 12, m = (xr * s + xi * c) >> 12;
                L_re[i+h] = L_re[i] - r; L_im[i+h] = L_im[i] - m; L_re[i] += r; L_im[i] += m;
            }
        }
}
// Strongest bin; *q = its share of the symbol's energy, 0 ... 256.
static int HOT lora_peak(int32_t t, bool up, int *q) {
    lora_fetch(t, up); lora_fft();
    uint32_t m = 0; int b = 0;
    for (int k = 0; k < 64; k++) { const int32_t x = L_re[k] >> 3, y = L_im[k] >> 3; const uint32_t v = (uint32_t)(x * x + y * y); if (v > m) { m = v; b = k; } }
    const int u = (b + 1) & 63, d = (b - 1) & 63; const int32_t mu = abs(L_re[u] >> 3) + abs(L_im[u] >> 3), md = abs(L_re[d] >> 3) + abs(L_im[d] >> 3), mb = abs(L_re[b] >> 3) + abs(L_im[b] >> 3);
    L_pos = 16 * b + (mu > md ? 16 * mu / (mb + mu + 1) : -(16 * md / (mb + md + 1)));     // two strongest bins of a tone between bins
    m >>= 6; while (m > 0xffffff) { m >>= 1; L_energy >>= 1; }       // |X|^2 / 64^2 against energy / 64
    *q = L_energy ? (m << 8) / L_energy : 0;
    return b;
}
// CRC start value that makes the packet valid. The step is invertible, so run it backwards.
static int lora_init(const uint8_t *p) {
    uint8_t d[7]; memcpy(d, p, 7); d[0] &= 3; uint32_t c = ((uint32_t)(p[0] >> 2) << 8 | p[7]) & 0x3fff;
    for (int i = 6; i >= 0; i--) { for (int b = 0; b < 8; b++) c = c & 1 ? ((c ^ 0x2E57) & 0x3fff) >> 1 | 0x2000 : c >> 1; c ^= (uint32_t)d[i] << 6; c &= 0x3fff; }
    return (int)c;
}
static void lora_bits(const uint8_t *g, int nsym, lora_pkt_t *o) {
    uint16_t pl[8] = {0}, have[8] = {0};
    for (int j = 0; j < nsym; j++) {
        const unsigned v = g[j] ^ g[j] >> 1;
        for (int k = 0; k < 6; k++) { const int bit = 6 * j + k; if (bit >= 128) break; have[bit / 16] |= 1u << bit % 16; pl[bit / 16] |= (v >> k & 1u) << bit % 16; }
    }
    const uint16_t want[4] = {(uint16_t)(pl[0] ^ pl[1] ^ pl[2]), (uint16_t)(pl[1] ^ pl[2] ^ pl[3]), (uint16_t)(pl[0] ^ pl[1] ^ pl[3]), (uint16_t)(pl[0] ^ pl[2] ^ pl[3])};
    o->par_ok = o->par_n = o->fixed = 0; uint16_t syn[4];
    for (int i = 0; i < 4; i++) { syn[i] = (want[i] ^ pl[4 + i]) & have[4 + i]; o->par_n += __builtin_popcount(have[4 + i]); o->par_ok += __builtin_popcount((uint16_t)(~syn[i] & have[4 + i])); }
    if (nsym >= 22) {                                              // one wrong bit of eight: three failing checks point to it
        const uint16_t s0 = syn[0], s1 = syn[1], s2 = syn[2], s3 = syn[3];
        const uint16_t f0 = s0 & ~s1 & s2 & s3, f1 = s0 & s1 & s2 & ~s3, f2 = s0 & s1 & ~s2 & s3, f3 = ~s0 & s1 & s2 & s3;
        pl[0] ^= f0; pl[1] ^= f1; pl[2] ^= f2; pl[3] ^= f3; o->fixed = __builtin_popcount(f0) + __builtin_popcount(f1) + __builtin_popcount(f2) + __builtin_popcount(f3);
    }
    uint8_t w = 255;
    for (int j = 0; j < 8; j++) {
        unsigned b = 0;
        for (int k = 0; k < 4; k++) { b |= (pl[k] >> 2 * j & 1u) << k; b |= (pl[k] >> (2 * j + 1) & 1u) << (k + 4); }
        o->p[j] = b ^ w; w = (uint8_t)(w << 1 | ((w >> 7 ^ w >> 5 ^ w >> 4 ^ w >> 3) & 1));
    }
    o->init = lora_init(o->p);
}
// Decode a packet whose first fixed up-chirp starts near t (within a few chips). Returns the timing correction in units, or -999.
static int HOT lora_data(int32_t t, int maxsym, lora_pkt_t *o) {
    int best = -1, bd = 0, q, q2, f = 0;
    for (int d = -8; d <= 8; d += 4) {                             // centre the tone in its bin
        const int b = lora_peak(t + d, true, &q), b2 = lora_peak(t + SYM + d, true, &q2);
        if (b == b2 && q + q2 > best) { best = q + q2; bd = d; f = b; }
    }
    if (best < 100) return -999;
    uint8_t g[22]; int n = 0; t += bd;
    for (; n < maxsym && (t + (n + 3) * SYM) / 13 + 5 < L_n; n++) g[n] = (uint8_t)((lora_peak(t + (n + 2) * SYM, true, &q) - f) & 63);
    o->nsym = n; o->cfo = f > 32 ? f - 64 : f;
    if (n < 11) return -999;
    lora_bits(g, n, o); return bd;
}
// Timing already known to a few chips and the frequency offset c16 (1/16 bin) known: two fixed symbols and 11 data symbols only.
// The first fixed symbol gives this packet's own timing error, *err in 1/16 chip (+: the packet started earlier than expected).
static bool HOT lora_track(int32_t t, int c16, lora_pkt_t *o, int *err) {
    const int want = ((c16 + 1) >> 4) + 1; L_rot = ((c16 + 1) & 15) >> 1;       // the fixed chirps carry code 1
    int q, q2; (void)lora_peak(t, true, &q); int e = (L_pos - 16 * want) & 1023; if (e >= 512) e -= 1024;
    if (e > 448 || e < -448) return false;                                      // single packets come up to 17 us (222) late from some transmitters
    t -= e * CHIP / 16;
    const int f = lora_peak(t + SYM, true, &q2);
    if (f != (want & 63) || q + q2 < 40) return false;
    uint8_t g[11]; for (int n = 0; n < 11; n++) g[n] = (uint8_t)((lora_peak(t + (n + 2) * SYM, true, &q) - f) & 63);
    o->nsym = 11; o->cfo = f; *err = e; lora_bits(g, 11, o); return true;
}
// Find the next packet from time *pos on. *pos moves on. Returns false at the end of the recording.
static bool lora_find(int32_t *pos, lora_pkt_t *o) {
    L_rot = 0; int run = 0, last = -9, q; const int32_t end = (L_n - 8) * 13;
    for (int32_t t = *pos; t + 24 * SYM < end; t += SYM) {
        const int b = lora_peak(t, true, &q), step = (b - last + 1) & 63;
        run = q > 90 ? (step <= 2 && run ? run + 1 : 1) : 0; last = b;
        if (run < 4) continue;
        const int up16 = L_pos; int bq = 0, bd = 0; int32_t bt = 0;     // the SFD must follow within 15 symbols
        for (int m = 1; m <= 16 && t + (m + 1) * SYM < end; m++) { (void)lora_peak(t + m * SYM, false, &q); if (q > bq) { bq = q; bd = L_pos; bt = t + m * SYM; } }
        if (bq < 60) { *pos = t + SYM; run = 0; continue; }
        // up tone = delay + offset, down tone = offset - delay (1/16 bins); the half is known modulo 32 bins only
        int c = (up16 + bd) & 1023; if (c >= 512) c -= 1024; c >>= 1;
        const int delay = (up16 - c) & 1023; int s1 = -1; int32_t sfd = 0; L_rot = 0;
        for (int32_t s = bt - delay * CHIP / 16 - 2 * SYM; s <= bt + 2 * SYM; s += SYM / 2) {
            int qa, qb; if (s < 0 || s + 2 * SYM > end) continue; (void)lora_peak(s, false, &qa); (void)lora_peak(s + SYM, false, &qb); if (qa + qb > s1) { s1 = qa + qb; sfd = s; }
        }
        L_rot = ((c + 1) & 15) >> 1; o->cfo16 = c;
        *pos = sfd + 3 * SYM;
        // Down-chirps repeat, so a start half a symbol off looks almost as good. The parity decides.
        static const int8_t alt[3] = {0, -1, 1}; lora_pkt_t z; int top = -1;
        for (int a = 0; a < 3 && s1 > 100; a++) {
            const int32_t s = sfd + alt[a] * (SYM / 2); const int d = s < 0 ? -999 : lora_data(s + 2 * SYM + SYM / 4, 22, &z); if (d == -999) continue;
            const int r = z.par_n ? z.par_ok * 100 / z.par_n : 0; if (r > top) { top = r; *o = z; o->sfd = s + d; o->cfo16 = c; }
            if (r >= 90) break;
        }
        L_rot = 0;
        if (top >= 0) { *pos = o->sfd + 26 * SYM; return true; }
        t = *pos - SYM; run = 0;
    }
    return false;
}
