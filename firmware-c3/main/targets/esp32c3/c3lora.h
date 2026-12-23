// SPDX-License-Identifier: GPL-3.0-or-later
// Integer-only decoder for ELRS 2.4 GHz LoRa packets of 8 bytes (250 Hz: SF6, LI 4/8; 500 Hz: SF5, LI 4/6) from 2 MS/s samples.
// Same code on the ESP32-C3 and on a PC. After shield-test/esp8266/iqrec/lora8266.h. Time unit: 1/13 sample; one chip = 32 units.
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "c3_tables.h"
#ifndef HOT
#define HOT
#endif
enum { CHIP = 32 };
static int L_N = 64, L_SF = 6;                                    // chips per symbol, spreading factor
#define SYM (L_N * CHIP)
#define NDATA ((64 + L_SF - 1) / L_SF)                            // symbols that carry the 64 data bits
typedef struct { uint8_t p[8]; int init, par_ok, par_n; } lora_pkt_t;
// ELRS mirrors its LoRa signal (inverted I/Q) for the binding phrases whose last UID byte is odd. This decoder was made for that kind;
// L_mirror turns the samples of the other kind around. Frequency offsets then come out with the opposite sign.
static bool L_mirror;
static const uint32_t *L_buf; static int L_n;                     // samples: I in the high half, Q in the low half
static int32_t L_re[64], L_im[64]; static uint32_t L_energy; static int L_pos, L_rot, L_second; static uint32_t L_margin;   // second strongest bin (not a neighbour) and its power against the first, 0 ... 256; tone in 1/16 bin; frequency offset removed, 1/8 bin

static void HOT lora_fetch(int32_t t, bool up) {
    int32_t i = t / 13, ph = t % 13; uint32_t e = 0; const int N = L_N;
    const int16_t (*ref)[2] = N == 64 ? L_UP64[up ? L_rot : 0] : L_UP32[up ? L_rot : 0]; const uint8_t *rev = N == 64 ? L_REV64 : L_REV32;
    for (int k = 0; k < N; k++) {
        int32_t a = 0, b = 0;
        if (i >= 3 && i + 4 < L_n) {
            const uint32_t *x = L_buf + i - 3; const int16_t *h = L_FIR[ph];
#define TAP(j) { const int32_t w = (int32_t)x[j], g = h[j]; a += g * (w >> 16); b += g * (int16_t)w; }
            TAP(0) TAP(1) TAP(2) TAP(3) TAP(4) TAP(5) TAP(6) TAP(7)
#undef TAP
            a >>= 11; b >>= 11;
            if (L_mirror) b = -b;
        }
        e += (uint32_t)(a * a + b * b) >> 6;
        const int32_t c = ref[k][0], s = up ? ref[k][1] : -ref[k][1]; const int r = rev[k];
        L_re[r] = (a * c - b * s) >> 12; L_im[r] = (a * s + b * c) >> 12;
        i += 2; ph += 6; if (ph >= 13) { ph -= 13; i++; }          // 32/13 samples per chip
    }
    L_energy = e ? e : 1;
}
static void HOT lora_fft(void) {
    const int N = L_N;
    for (int i = 0; i < N; i += 4) {
        const int32_t ar = L_re[i] + L_re[i+1], ai = L_im[i] + L_im[i+1], br = L_re[i] - L_re[i+1], bi = L_im[i] - L_im[i+1];
        const int32_t cr = L_re[i+2] + L_re[i+3], ci = L_im[i+2] + L_im[i+3], dr = L_re[i+2] - L_re[i+3], di = L_im[i+2] - L_im[i+3];
        L_re[i] = ar + cr; L_im[i] = ai + ci; L_re[i+2] = ar - cr; L_im[i+2] = ai - ci;
        L_re[i+1] = br + di; L_im[i+1] = bi - dr; L_re[i+3] = br - di; L_im[i+3] = bi + dr;
    }
    for (int h = 4, st = 8; h < N; h *= 2, st /= 2)
        for (int j = 0; j < h; j++) {
            const int32_t c = L_TW[j * st][0], s = L_TW[j * st][1];
            for (int i = j; i < N; i += 2 * h) {
                const int32_t xr = L_re[i+h], xi = L_im[i+h], r = (xr * c - xi * s) >> 12, m = (xr * s + xi * c) >> 12;
                L_re[i+h] = L_re[i] - r; L_im[i+h] = L_im[i] - m; L_re[i] += r; L_im[i] += m;
            }
        }
}
static int L_q;                                                   // share of the energy in the fixed chirp's tone, 0 ... 256
static int L_want2;                                               // also look for the second strongest bin
// Strongest bin; *q = its share of the symbol's energy, 0 ... 256.
static int HOT lora_peak(int32_t t, bool up, int *q) {
    lora_fetch(t, up); lora_fft();
    uint32_t m = 0; int b = 0; const int N = L_N;
    for (int k = 0; k < N; k++) { const int32_t x = L_re[k] >> 3, y = L_im[k] >> 3; const uint32_t v = (uint32_t)(x * x + y * y); if (v > m) { m = v; b = k; } }
    const int u = (b + 1) & (N - 1), d = (b - 1) & (N - 1); const int32_t mu = abs(L_re[u] >> 3) + abs(L_im[u] >> 3), md = abs(L_re[d] >> 3) + abs(L_im[d] >> 3), mb = abs(L_re[b] >> 3) + abs(L_im[b] >> 3);
    L_pos = 16 * b + (mu > md ? 16 * mu / (mb + mu + 1) : -(16 * md / (mb + md + 1)));
    if (L_want2) { uint32_t m2 = 0; int b2 = b; for (int k = 0; k < N; k++) { if (k == b) continue; const int32_t x = L_re[k] >> 3, y = L_im[k] >> 3; const uint32_t v = (uint32_t)(x * x + y * y); if (v > m2) { m2 = v; b2 = k; } } L_second = b2; L_margin = m >> 8 ? m2 / (m >> 8) : 256; }
    m >>= L_SF; while (m > 0xffffff) { m >>= 1; L_energy >>= 1; }
    *q = L_energy ? (m << 8) / L_energy : 0;
    return b;
}
static int lora_init(const uint8_t *p) {                          // CRC start value that makes the packet valid
    uint8_t d[7]; memcpy(d, p, 7); d[0] &= 3; uint32_t c = ((uint32_t)(p[0] >> 2) << 8 | p[7]) & 0x3fff;
    for (int i = 6; i >= 0; i--) { for (int b = 0; b < 8; b++) c = c & 1 ? ((c ^ 0x2E57) & 0x3fff) >> 1 | 0x2000 : c >> 1; c ^= (uint32_t)d[i] << 6; c &= 0x3fff; }
    return (int)c;
}
static void HOT lora_bytes(const uint16_t *pl, lora_pkt_t *o) {        // message bytes from the first four bit planes
    uint8_t w = 255;
    for (int j = 0; j < 8; j++) {
        unsigned b = 0;
        for (int k = 0; k < 4; k++) { b |= (pl[k] >> 2 * j & 1u) << k; b |= (pl[k] >> (2 * j + 1) & 1u) << (k + 4); }
        o->p[j] = b ^ w; w = (uint8_t)(w << 1 | ((w >> 7 ^ w >> 5 ^ w >> 4 ^ w >> 3) & 1));
    }
    o->init = lora_init(o->p);
}
static void HOT lora_bits(const uint8_t *g, int nsym, lora_pkt_t *o) {
    uint16_t pl[8] = {0}, have[8] = {0};
    for (int j = 0; j < nsym; j++) {
        const unsigned v = g[j] ^ g[j] >> 1;
        for (int k = 0; k < L_SF; k++) { const int bit = L_SF * j + k; if (bit >= 128) break; have[bit / 16] |= 1u << bit % 16; pl[bit / 16] |= (v >> k & 1u) << bit % 16; }
    }
    const uint16_t want[2] = {(uint16_t)(pl[0] ^ pl[1] ^ pl[2]), (uint16_t)(pl[1] ^ pl[2] ^ pl[3])}; o->par_ok = o->par_n = 0;
    for (int i = 0; i < 2; i++) { o->par_n += __builtin_popcount(have[4 + i]); o->par_ok += __builtin_popcount((uint16_t)(~(want[i] ^ pl[4 + i]) & have[4 + i])); }
    lora_bytes(pl, o);
}
static inline int wrap16(int e) { const int m = 16 * L_N; e &= m - 1; return e >= m / 2 ? e - m : e; }
// Second fixed up-chirp starts near t, frequency offset c16 (1/16 bin) known: it gives this packet's timing error *err in 1/16 chip
// (+: the packet started earlier than expected), then the data symbols follow.
// expect >= 0: the CRC start value of a normal packet in this slot; with it a failed packet is repaired: the second-best bins of the four
// least certain symbols are tried in all 15 combinations. Each try passes by chance once in 16384.
static unsigned L_repaired, L_repair_tries;
static bool HOT lora_track(int32_t t, int c16, int expect, lora_pkt_t *o, int *err) {
    const int want = ((c16 + 1) >> 4) + 1; L_rot = ((c16 + 1) & 15) >> 1;       // the fixed chirps carry code 1
    int q; (void)lora_peak(t, true, &q); L_q = q; if (q < 40) expect = -1;         // probably an empty slot: not worth repairing
    int e = wrap16(L_pos - 16 * want); *err = e;
    // Some transmitters send single packets late: 17 us (222) every 25 ms seen with an ESP8285 module. The checksum decides, so only the far end is refused.
    const int most = 7 * L_N; if (q < 20 || e > most || e < -most) return false;
    if (e > 5 || e < -5) t -= e * CHIP / 16;                                    // small errors do no harm
    const int f = want & (L_N - 1); uint8_t g[13], g2[13]; uint32_t mar[13]; const int nd = NDATA; L_want2 = expect >= 0;
    for (int n = 0; n < nd; n++) { g[n] = (uint8_t)((lora_peak(t + (n + 1) * SYM, true, &q) - f) & (L_N - 1)); g2[n] = (uint8_t)((L_second - f) & (L_N - 1)); mar[n] = L_margin; }
    L_want2 = 0; lora_bits(g, nd, o);
    if (expect >= 0 && !((o->p[0] & 3) == 2 ? (o->init ^ expect) < 256 : o->init == expect)) {
        int w[4]; for (int k = 0; k < 4; k++) { int b = -1; for (int n = 0; n < nd; n++) { bool used = false; for (int j = 0; j < k; j++) used |= w[j] == n; if (!used && (b < 0 || mar[n] > mar[b])) b = n; } w[k] = b; }
        lora_pkt_t z; L_repair_tries++;
        for (int m = 1; m < 16; m++) {
            uint8_t h[13]; memcpy(h, g, sizeof h); for (int k = 0; k < 4; k++) if (m >> k & 1) h[w[k]] = g2[w[k]];
            lora_bits(h, nd, &z); if (z.init == expect && (z.p[0] & 3) == 0) { *o = z; L_repaired++; break; }
        }
    }
    return true;
}
// Look for the 2.25 down-chirps in a recording. *sfd: start of the first one (may be off by half a symbol), *c16: frequency offset.
static bool lora_sfd(int32_t *sfd, int *c16) {
    int bq = 0, bd = 0, q, u1 = 0, u2 = 0, q1, q2; int32_t bt = 0; const int32_t end = (L_n - 8) * 13; L_rot = 0;
    for (int32_t t = 40; t + SYM < end; t += SYM) { (void)lora_peak(t, false, &q); if (q > bq) { bq = q; bd = L_pos; bt = t; } }
    if (bq < 50) return false;
    // the tone of an up-chirp: from the preamble (5 and 6 symbols before), or from the fixed ones (code 1) after the 2.25 down-chirps
    int up = 0; bool have = false; const int m = 16 * L_N;
    if (bt - 6 * SYM > 40) { (void)lora_peak(bt - 5 * SYM, true, &q1); u1 = L_pos; (void)lora_peak(bt - 6 * SYM, true, &q2); u2 = L_pos; have = q1 >= 40 && q2 >= 40 && abs(wrap16(u1 - u2)) <= 16; up = wrap16(u1 - u2) / 2 + u2; }
    if (!have && bt + 4 * SYM < end) { (void)lora_peak(bt + 9 * SYM / 4, true, &q1); have = q1 >= 60; up = L_pos - 16; }
    if (!have) return false;
    int c = wrap16(up + bd) >> 1; if (c > 8 * L_N / 2) c -= 8 * L_N; if (c < -8 * L_N / 2) c += 8 * L_N;     // up = delay + offset, down = offset - delay
    const int delay = (up - c) & (m - 1); int s1 = -1; int32_t best = 0;
    for (int32_t s = bt - delay * CHIP / 16 - 2 * SYM; s <= bt + SYM; s += SYM / 2) {
        int qa, qb; if (s < 0 || s + 2 * SYM > end) continue; (void)lora_peak(s, false, &qa); (void)lora_peak(s + SYM, false, &qb); if (qa + qb > s1) { s1 = qa + qb; best = s; }
    }
    if (s1 < 100) return false;
    *sfd = best; *c16 = c; return true;
}
// Precise frequency offset from the two whole down-chirps (first at t) and the two fixed up-chirps after them: a timing error moves them in
// opposite directions, a frequency error in the same one. In 1/16 bin; false if the chirps are not clear.
static bool HOT lora_offset(int32_t t, int *c16) {
    int q, d = 0, u = 0, ref = 0; L_rot = 0;
    for (int k = 0; k < 4; k++) {
        (void)lora_peak(k < 2 ? t + k * SYM : t + (4 * k + 1) * SYM / 4, k >= 2, &q); if (q < 50) return false;
        const int p = wrap16(L_pos - (k >= 2 ? 16 : 0)); if (k == 0) ref = p; else if (abs(p - ref) > 110) return false;
        if (k < 2) d += p; else u += p;
    }
    const int s = d + u; *c16 = (s >= 0 ? s + 2 : s - 2) / 4; return true;
}
// Short recording: two neighbouring windows with the same up-chirp tone, so probably a preamble.
static bool HOT lora_preamble(void) {
    int q, last = 0, run = 0; const int32_t end = (L_n - 8) * 13; L_rot = 0;
    for (int32_t t = 40; t + SYM < end; t += SYM) { (void)lora_peak(t, true, &q); run = q > 60 ? (run && abs(wrap16(L_pos - last)) <= 20 ? run + 1 : 1) : 0; last = L_pos; if (run == 2) return true; }
    return false;
}
// 16 MS/s dump words (I bits 0-9, Q bits 10-19, two's complement) -> 2 MS/s: sums of 8. step 2 uses every other word (sums of 4, doubled).
#ifdef C3_SWAP                                                    // the C3's dump has I and Q swapped: every chirp would be upside down
#define C3_PAIR(i, q) (((uint32_t)(q) << 16) | ((uint32_t)(i) & 0xffffu))
#else
#define C3_PAIR(i, q) (((uint32_t)(i) << 16) | ((uint32_t)(q) & 0xffffu))
#endif
static void HOT c3_box(const uint32_t *w, uint32_t *out, int nout, int step) {
    if (step == 1) for (int k = 0; k < nout; k++, w += 8) {
        uint32_t s = 0, t = 0, x;
#define ADD(j) x = w[j] ^ 0x80200u; s += x & 0x3ffu; t += x & 0xffc00u;
        ADD(0) ADD(1) ADD(2) ADD(3) ADD(4) ADD(5) ADD(6) ADD(7)
        out[k] = C3_PAIR(s - 4096, (t >> 10) - 4096);
    } else for (int k = 0; k < nout; k++, w += 8) {
        uint32_t s = 0, t = 0, x; ADD(0) ADD(2) ADD(4) ADD(6)
#undef ADD
        out[k] = C3_PAIR(2 * s - 4096, 2 * (t >> 10) - 4096);
    }
    // The receiver has a constant offset, often stronger than its noise. It would look like noise to the decoder: take the mean out.
    int32_t a = 0, b = 0; for (int k = 0; k < nout; k++) { a += (int32_t)out[k] >> 16; b += (int16_t)out[k]; }
    a /= nout; b /= nout; for (int k = 0; k < nout; k++) out[k] = (uint32_t)(((int32_t)out[k] >> 16) - a) << 16 | ((uint32_t)((int16_t)out[k] - b) & 0xffffu);
}
