// SPDX-License-Identifier: GPL-3.0-or-later
// Weak-signal decoder of the classic ESP32 (250 and 500 Hz), after elrs_fine.h of the ESP32-S3 but with floats, which this chip is good at.
// The frequency difference of the two crystals hardly changes. With it known, the tone of the fixed chirp before the data gives the packet's time, so no
// search is needed (2 transforms instead of about 40), and both parts of every chirp, before and after its jump, can be added in phase.
#pragma once
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "elrs_lora.h"
#ifdef ESP_PLATFORM
#include "esp_attr.h"
#define WEAK_HOT __attribute__((noinline))      // from flash on purpose: core 1 runs little else, so it stays in the cache. In fast memory it slowed the filter on core 0 by half
#define WEAK_DATA DRAM_ATTR
#else
#define WEAK_HOT
#define WEAK_DATA
#endif
enum { WEAK_SYMS = 22 };
static WEAK_DATA const uint8_t weak_cw[16] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17, 0xe8, 0x39, 0x9a, 0x4b, 0x5c, 0x8d, 0x2e, 0xff};
static struct { float cfo; int n, bad, wait; unsigned missed; } weak_track;      // offset in bins (812.5 kHz >> sf), packets it was learned from, times only the search found a packet, packets not to learn from
static unsigned weak_count[7];                               // packets by: quick look, wide one, the same two after clearing bursts, error correction, a swapped half-byte, the search
static int weak_on = 3;                                      // 1 error correction, 2 clear bursts, 4: only the search, as before
static int64_t weak_plain, weak_full; static volatile bool weak_open;      // time of the last ordinary packet and of the last corrected one; error correction is allowed
static uint8_t weak_last[8];                                 // the last packet with stick values
static int weak_sf; static uint8_t weak_rev[64], weak_gray[64];     // place of value v in the transform's output / 2; value's bits
static float weak_ref[2 * 128], weak_buf[2 * 128], weak_cos[256], weak_turn[6 * 32];
static int16_t weak_met[WEAK_SYMS][64];                      // log-likelihood of every value of every symbol, 1/16
typedef struct { float *iq; int ny, ny2; float gap; } weak_rec_t;      // samples (pairs) at 1.625 MS/s; ny2 more after them that begin at time `gap`, 0: one part
typedef struct { float t, slip, power, noise; int n; uint32_t have; uint8_t v[WEAK_SYMS], p[8]; } weak_out_t;      // have: a bit for every symbol in the recording
enum { WEAK_ROUNDS = 2, WEAK_MOVE = 16, WEAK_SURE = 48, WEAK_ALTS = 10, WEAK_COST = 88, WEAK_LIMIT = 60 };
// rounds of error correction; how far a stick moves between two packets, and how sure that is (1/16 of a natural logarithm, like the next two); half-bytes
// that may be swapped; how unlikely a message with swaps may be, and that together with the number of messages tried
static void weak_reset(void) { memset(&weak_track, 0, sizeof weak_track); weak_plain = weak_full = -1000000; }
static void weak_setup(int sf) {
    if (weak_sf == sf) return;
    for (int k = 0; k < 256; k++) weak_cos[k] = cosf(6.2831853f * (float)k / 256);
    for (int j = 0; j < 32; j++) { float t = 0; for (int b = 0; b < 5; b++) t += (float)(j >> b & 1) * 1.5707963f / (float)(1 << b); for (int i = 0; i < 3; i++) { weak_turn[6 * j + 2 * i] = cosf(t * .5f * (float)(i + 1)); weak_turn[6 * j + 2 * i + 1] = -sinf(t * .5f * (float)(i + 1)); } }
    for (int v = 0; v < 1 << sf; v++) { int r = 0; for (int b = 0; b < sf; b++) r |= (v >> b & 1) << (sf - 1 - b); weak_rev[v] = (uint8_t)r; weak_gray[v] = (uint8_t)(v ^ v >> 1); }
    weak_sf = sf; weak_reset();
}
// Transform of 64 points, or of 128 whose first step (sum and difference of the halves) is done already. Two steps at a time, half the time of the chip
// library's. Result in bit-reversed order.
static WEAK_HOT void weak_fft(float *a, int n) {
    const float *const end = a + 2 * n;
    for (int q = 16; q; q /= 4) {
        const float *w = weak_turn;
        for (float *x = a; x < end; x += 6 * q, w += 6) {
            const float br = w[0], bi = w[1], cr = w[2], ci = w[3], dr = w[4], di = w[5]; float *b = x + 2 * q, *c = b + 2 * q, *d = c + 2 * q;
            for (int k = 0; k < q; k++, x += 2, b += 2, c += 2, d += 2) {
                const float b0 = b[0], b1 = b[1], c0 = c[0], c1 = c[1], d0 = d[0], d1 = d[1];
                const float ur = b0 * br - b1 * bi, ui = b0 * bi + b1 * br, vr = c0 * cr - c1 * ci, vi = c0 * ci + c1 * cr, zr = d0 * dr - d1 * di, zi = d0 * di + d1 * dr;
                const float pr = x[0] + vr, pi = x[1] + vi, mr = x[0] - vr, mi = x[1] - vi, sr = ur + zr, si = ui + zi, er = ur - zr, ei = ui - zi;
                x[0] = pr + sr; x[1] = pi + si; b[0] = pr - sr; b[1] = pi - si; c[0] = mr + ei; c[1] = mi - er; d[0] = mr - ei; d[1] = mi + er;
            }
        }
    }
}
static inline float weak_sqrt(float p) { union { float f; uint32_t u; } a, b; a.f = p; b.u = 0x5f375a86u - (a.u >> 1); const float r = p * b.f; return r * (1.5f - .5f * r * b.f); }     // to 0.2 %
// Conjugate up-chirp, moved by cfo bins; its first sample is `late` chips after the symbol's start.
static WEAK_HOT void weak_chirp(int sf, float late, float cfo) {
    const int M = 1 << sf; const float a = .5f / (float)M, S = 4294967296.f;
    uint32_t ph = (uint32_t)(int64_t)((late * late * a - late * .5f + cfo * late * 2 * a) * S), d = (uint32_t)(int64_t)((.25f * a + late * a - .25f + cfo * a) * S); const uint32_t dd = (uint32_t)(int64_t)(.5f * a * S);
    for (float *r = weak_ref, *e = r + 4 * M; r < e; r += 2, ph += d, d += dd) { const uint32_t x = (ph + (1u << 23)) >> 24; r[0] = weak_cos[x]; r[1] = -weak_cos[(x + 192) & 255]; }
}
// Spectrum of the symbol that starts at sample a. At least `least` samples of it must be in the recording.
static WEAK_HOT bool weak_symbol(const float *y, int ny, int a, int N, int least) {
    const float *x = y + 2 * a, *r = weak_ref; float *b = weak_buf;
    if (a < 0 || a + N > ny) {
        const int k = a < 0 ? -a : 0, n = a + N > ny ? ny - a : N; if (n - k < least) return false;
        memset(b, 0, sizeof weak_buf); memcpy(b + 2 * k, x + 2 * k, (size_t)(n - k) * 8); x = b;
    }
    if (N == 128) for (const float *e = b + 128; b < e; b += 2, x += 2, r += 2) {
        const float p = x[0], q = x[1], c = r[0], s = r[1], p2 = x[128], q2 = x[129], c2 = r[128], s2 = r[129], t = p * c - q * s, u = p * s + q * c, t2 = p2 * c2 - q2 * s2, u2 = p2 * s2 + q2 * c2;
        b[0] = t + t2; b[1] = u + u2; b[128] = t - t2; b[129] = u - u2; }
    else for (const float *e = b + 128; b < e; b += 2, x += 2, r += 2) { const float p = x[0], q = x[1], c = r[0], s = r[1]; b[0] = p * c - q * s; b[1] = p * s + q * c; }
    weak_fft(weak_buf, N); return true;
}
// Tone of the fixed chirps when the packet starts at t: how many bins off, d[0] within +-w0 bins, d[1] within +-w1. power: their strength.
static WEAK_HOT void weak_tone(const float *y, int ny, int t, int sf, int w0, int w1, float *d, float *power) {
    enum { W = 40 }; const int M = 1 << sf, N = 2 * M; float c[2][2 * (2 * W + 1)], pw[2 * W + 1]; int sets = 0;
    memset(pw, 0, sizeof pw); weak_chirp(sf, 0, weak_track.cfo + 1);
    for (int s = 0; s < 2; s++) { if (!weak_symbol(y, ny, t + s * N, N, N * 7 / 16)) continue;
        for (int k = W - w1 - 1; k <= W + w1 + 1; k++) { const int i = (k - W) & (N - 1); const float *x = weak_buf + 4 * weak_rev[i & (M - 1)] + (i >= M ? 2 : 0); float *o = c[sets] + 2 * k; o[0] = x[0]; o[1] = x[1]; pw[k] += x[0] * x[0] + x[1] * x[1]; }
        sets++; }
    for (int i = 0; i < 2; i++) { const int w = i ? w1 : w0; int bk = W; for (int k = W - w; k <= W + w; k++) if (pw[k] > pw[bk]) bk = k;
        float num = 0, den = 1e-9f;                          // between the bins (Jacobsen's formula)
        for (int s = 0; s < sets; s++) { const float *x = c[s] + 2 * bk, dr = x[-2] - x[2], di = x[-1] - x[3], er = 2 * x[0] - x[-2] - x[2], ei = 2 * x[1] - x[-1] - x[3]; num += dr * er + di * ei; den += er * er + ei * ei; }
        const float e = num / den; power[i] = pw[bk]; d[i] = (float)(bk - W) + (e > .6f ? .6f : e < -.6f ? -.6f : e); }
}
static WEAK_HOT void weak_bytes(const uint8_t *v, int sf, uint8_t *p) {      // message bytes from the values of the first symbols
    uint32_t pl[2] = {0}; uint8_t wh = 255;                  // 4 planes of 16 bits
    for (int i = 0, j = 0; i < 64; i += sf, j++) for (int b = 0; b < sf && i + b < 64; b++) pl[(i + b) >> 5] |= (uint32_t)(weak_gray[v[j]] >> b & 1) << ((i + b) & 31);
    for (int j = 0; j < 8; j++) { int x = 0; for (int b = 0; b < 4; b++) { const uint32_t q = pl[b >> 1] >> (16 * (b & 1) + 2 * j); x |= (int)(q & 1) << b | (int)(q >> 1 & 1) << (4 + b); }
        p[j] = (uint8_t)(x ^ wh); wh = (uint8_t)(wh << 1 | ((wh >> 7 ^ wh >> 5 ^ wh >> 4 ^ wh >> 3) & 1)); }
}
// Data symbols of a packet that starts at T. mix: both parts of a chirp are added with the phase that belongs to o->slip and the likelihood of all values
// is kept in weak_met. Otherwise a quick look: only as many symbols as hold the message, the parts added as powers.
static WEAK_HOT void weak_data(const weak_rec_t *y, int sf, int ns, float T, bool mix, weak_out_t *o) {
    const int M = 1 << sf, N = 2 * M; const float usual = o->noise, amp = o->power, slip = o->slip; float cx = 0, cy = 0, all = 0, tops = 0; int n = 0; uint32_t have = 0;
    if (mix) memset(weak_met, 0, sizeof weak_met);
    for (int part = 0; part < 2; part++) {                   // a recording may have two parts with a gap between them
        const float *q = part ? y->iq + 2 * y->ny : y->iq, t = part ? T - y->gap : T; const int ny = part ? y->ny2 : y->ny; if (!ny) break;
        const int s0 = (int)ceilf(t); const float late = .5f * ((float)s0 - t), turn = 6.2831853f * (slip + late), rc = cosf(turn), rs = sinf(turn); float px = 0, py = 0;
        weak_chirp(sf, late, weak_track.cfo + 1);            // one bin more: the values on the air start at 1, so a tone is the value itself
        for (int j = 0; j < ns; j++) {
            if (!weak_symbol(q, ny, s0 + (2 + j) * N, N, N * 3 / 4)) continue;
            float top = -1, sum = 0, pw[64]; int at = 0; const float *x = weak_buf;
            if (mix) for (int r = 0; r < M; r++, x += 4) { const float a = x[0] + x[2] * rc - x[3] * rs, b = x[1] + x[2] * rs + x[3] * rc, p = a * a + b * b; pw[r] = p; sum += p; if (p > top) { top = p; at = r; } }
            else for (int r = 0; r < M; r++, x += 4) { const float p = x[0] * x[0] + x[1] * x[1] + x[2] * x[2] + x[3] * x[3]; sum += p; if (p > top) { top = p; at = r; } }
            x = weak_buf + 4 * at; px += x[0] * x[2] + x[1] * x[3]; py += x[1] * x[2] - x[0] * x[3];
            o->v[j] = weak_rev[at]; n++; have |= 1u << j; const float rest = (sum - top) / (float)(M - 1); all += rest; tops += top;
            if (mix) {                                       // ln I0(x) is about sqrt(4 + x*x) - 2; a symbol with a burst of interference counts by its own noise
                const float no = (rest > 1.5f * usual ? rest : usual) + .01f * amp, c = 4 * (amp / no) / no;      // no * no can be too large for a float
                for (int r = 0; r < M; r++) { const float l = weak_sqrt(4 + c * pw[r]) - 2; weak_met[j][weak_gray[weak_rev[r]]] = (int16_t)(l > 250 ? 4000 : (int)(16 * l)); }
            }
        }
        const float a = 6.2831853f * late, c = cosf(a), s = sinf(a); cx += px * c + py * s; cy += py * c - px * s;      // the phase without what the start of this part's samples adds
    }
    o->n = n; o->have = have; o->t = T; if (!n) return;
    const float a = atan2f(cy, cx) * .15915494f; o->slip = a - rintf(a);      // how far the time is off, in chips
    o->noise = all / (float)n + 1e-9f; o->power = tops / (float)n - o->noise; if (o->power < o->noise) o->power = o->noise;
}
// CRC of a message with the expected packet number: 0 = right. Every message bit changes it in a fixed way.
static uint16_t weak_syn[64];
static uint16_t weak_check(const uint8_t *p, uint16_t expect) { uint8_t b[7]; memcpy(b, p, 7); b[0] &= 3; return (uint16_t)(((p[0] >> 2) << 8 | p[7]) ^ elrs_crc14(b, 7, expect)); }
static void weak_known(const uint8_t last[8], int16_t *known) {      // what the last sticks say about the message bits, 1/16
    uint8_t v[8] = {0}, sure[8] = {3, [6] = 128}, wh = 255; memset(known, 0, 64 * 2);       // ordinary packets: the first two bits are 0
    v[6] = last[6] & 128;
    for (int c = 0; c < 4; c++) { uint64_t all = 0; for (int i = 0; i < 5; i++) all |= (uint64_t)last[1 + i] << (8 * i);
        const int x = (int)(all >> (10 * c)) & 1023, lo = x < WEAK_MOVE ? 0 : x - WEAK_MOVE, hi = x + WEAK_MOVE > 1023 ? 1023 : x + WEAK_MOVE;
        for (int b = 9; b >= 0 && !((lo ^ hi) >> b); b--) { const int at = 10 * c + b; sure[1 + at / 8] |= (uint8_t)(1 << at % 8); v[1 + at / 8] |= (uint8_t)((x >> b & 1) << at % 8); } }
    for (int j = 0; j < 8; j++) { for (int b = 0; b < 8; b++) if (sure[j] >> b & 1) known[16 * (b & 3) + 2 * j + (b >> 2)] = (v[j] ^ wh) >> b & 1 ? WEAK_SURE : -WEAK_SURE;
        wh = (uint8_t)(wh << 1 | ((wh >> 7 ^ wh >> 5 ^ wh >> 4 ^ wh >> 3) & 1)); }
}
static inline int weak_max(int a, int b) { return a > b ? a : b; }
// Error correction. What the 16 candidates of every half-byte say about their bits goes back into the symbols, where it rules out values, and so on.
// Then the best message, or one near it that fits the CRC. Returns the number of swaps, -1: nothing fits.
// Swapping makes a packet out of about 1 in 600 noise recordings, so only in the first moments after an ordinary packet, not for the whole time error correction runs.
#ifndef WEAK_SWAP_US
#define WEAK_SWAP_US 10000
#endif
static bool weak_swap;
static WEAK_HOT int weak_soft(int sf, int cr, uint32_t have, uint16_t expect, const int16_t *known, uint8_t *p) {
    const int M = 1 << sf, total = 16 * cr; int16_t in[8 * 16 + 8], prior[8 * 16 + 8]; int code[16][16];
    memset(prior, 0, sizeof prior); memcpy(prior, known, 64 * 2);
    for (int round = 0; ; round++) {
        memset(in, 0, sizeof in);
        for (int j = 0; have >> j; j++) { if (!(have >> j & 1)) continue;
            int u[64], at[6]; for (int b = 0; b < sf; b++) { at[b] = j * sf + b; if (at[b] >= total) at[b] -= total - 1; }
            for (int g = 0; g < M; g++) u[g] = weak_met[j][g];
            for (int b = 0, st = 1; b < sf; b++, st *= 2) { const int a = prior[at[b]]; if (a) for (int k = st; k < M; k += 2 * st) for (int g = k; g < k + st; g++) u[g] += a; }
            for (int b = 0, len = M; b < sf; b++, len /= 2) { int m0 = -100000, m1 = m0;
                for (int k = 0; k < len; k += 2) { const int a = u[k], c = u[k + 1]; m0 = weak_max(m0, a); m1 = weak_max(m1, c); u[k / 2] = weak_max(a, c); }
                in[at[b]] = (int16_t)(in[at[b]] + m1 - m0 - prior[at[b]]); }
        }
        for (int k = 0; k < 16; k++) { int *a = code[k];
            for (int c = 0; c < 16; c++) { a[c] = 0; for (int i = 0; i < cr; i++) if (weak_cw[c] >> i & 1) a[c] += in[16 * i + k] + (i < 4 ? known[16 * i + k] : 0); }
            if (round < WEAK_ROUNDS) for (int i = 0; i < cr; i++) { int m0 = -100000, m1 = m0; for (int c = 0; c < 16; c++) if (weak_cw[c] >> i & 1) m1 = weak_max(m1, a[c]); else m0 = weak_max(m0, a[c]);
                const int e = (m1 - m0 - in[16 * i + k]) * 3 >> 2; prior[16 * i + k] = (int16_t)(e > 3000 ? 3000 : e < -3000 ? -3000 : e); } }
        if (round == WEAK_ROUNDS) break;
    }
    struct { int cost; uint16_t syn; uint8_t k, x; } alt[WEAK_ALTS + 1]; int na = 0; uint8_t nib[16]; uint16_t syn;
    for (int k = 0; k < 16; k++) { int best = 0; for (int c = 1; c < 16; c++) if (code[k][c] > code[k][best]) best = c; nib[k] = (uint8_t)best;
        for (int c = 0; c < 16; c++) if (c != best) { const int cost = code[k][best] - code[k][c]; int i = na; if (cost > WEAK_COST || (na == WEAK_ALTS && cost >= alt[na - 1].cost)) continue;
            if (na < WEAK_ALTS) na++;
            for (; i > 0 && alt[i - 1].cost > cost; i--) alt[i] = alt[i - 1];
            alt[i].cost = cost; alt[i].k = (uint8_t)k; alt[i].x = (uint8_t)(best ^ c); alt[i].syn = 0; for (int b = 0; b < 4; b++) if ((best ^ c) >> b & 1) alt[i].syn ^= weak_syn[16 * b + k]; } }
    uint8_t wh = 255; for (int j = 0; j < 8; j++) { p[j] = (uint8_t)((nib[2 * j] | nib[2 * j + 1] << 4) ^ wh); wh = (uint8_t)(wh << 1 | ((wh >> 7 ^ wh >> 5 ^ wh >> 4 ^ wh >> 3) & 1)); }
    syn = weak_check(p, expect); if (!syn) return 0;
    if (!weak_swap) return -1;
    int most = WEAK_COST + 1, pick[3] = {-1, -1, -1}; uint8_t seen[WEAK_COST / 8 + 1] = {0};
#define WEAK_TRY(sum, sy, i, j, k) { const int e = (sum) >> 3; if (seen[e] < 255) seen[e]++; if ((sy) == syn) { most = (sum); pick[0] = (i); pick[1] = (j); pick[2] = (k); } }
    for (int a = 0; a < na; a++) { if (alt[a].cost >= most) break;
        WEAK_TRY(alt[a].cost, alt[a].syn, a, -1, -1)
        for (int b = 0; b < a; b++) { const int cost = alt[a].cost + alt[b].cost; if (cost >= most) break; if (alt[a].k == alt[b].k) continue;
            const uint16_t two = alt[a].syn ^ alt[b].syn; WEAK_TRY(cost, two, a, b, -1)
            for (int c = 0; c < b; c++) { const int three = cost + alt[c].cost; if (three >= most) break; if (alt[c].k == alt[a].k || alt[c].k == alt[b].k) continue;
                WEAK_TRY(three, (two ^ alt[c].syn), a, b, c) } } }
    if (pick[0] < 0) return -1;
    // Among n messages one fits by chance n times in 16384: the more of them were at least as likely, the more likely the right one has to be.
    int n = 0; for (int e = 0; e <= most >> 3; e++) n += seen[e];
    if (most + 11 * (32 - __builtin_clz((unsigned)n)) > WEAK_LIMIT) return -1;
    int swaps = 0; for (int i = 0; i < 3; i++) if (pick[i] >= 0) { swaps++; p[alt[pick[i]].k / 2] ^= (uint8_t)(alt[pick[i]].x << (alt[pick[i]].k & 1 ? 4 : 0)); }
    return swaps;
}

// Clears short bursts (Wi-Fi): blocks of 8 samples with more than 4 times the typical energy, unless they are a quarter of the recording or more: then
// the signal itself is the burst. Returns the number of blocks cleared.
static WEAK_HOT int weak_blank(float *y, int ny) {
    float e[210], s[33]; int n = ny / 8, c = 0; if (n > 210) n = 210;
    for (int k = 0; k < n; k++) { const float *x = y + 16 * k; float a = 0; for (int i = 0; i < 16; i++) a += x[i] * x[i]; e[k] = a; }
    for (int k = 0; k < 33; k++) { const float v = e[k * n / 33]; int i = k; for (; i > 0 && s[i - 1] > v; i--) s[i] = s[i - 1]; s[i] = v; }      // median of 33 of them
    for (int k = 0; k < n; k++) c += e[k] > 4 * s[16];
    if (4 * c >= n) return 0;
    for (int k = 0; k < n; k++) if (e[k] > 4 * s[16]) memset(y + 16 * k, 0, 64);
    return c;
}
static bool weak_fits(const uint8_t *p, uint16_t expect, uint16_t sync) { return !weak_check(p, expect) || ((p[0] & 3) == 2 && !weak_check(p, sync)); }      // SYNC packets have no packet number in their CRC
// How far the transmitter is from the middle of the receive filter, in 1/1024 MHz; 0: near enough or not known. One transmitter module was 137 kHz off, which
// costs half a dB. An offset of one bin looks like a packet one chip later, so this is right to a bin or two; the filter does not need more.
static int weak_retune(void) {
    if (weak_track.n < 16) return 0;
    const float off = weak_track.cfo + (weak_sf == 6 ? 1.f : 0); return fabsf(off) < 3 ? 0 : (int)lrintf((elrs_mirror ? -off : off) * (float)(832 >> weak_sf));
}
#ifdef ESP_PLATFORM
#define WEAK_NOW() esp_timer_get_time()
#else
#define WEAK_NOW() 0
#endif
// The whole decoder. The samples may be changed. t_fix: where the first fixed chirp should start, narrow and wide: how far off it
// may be; now: us; until: no error correction is started after this time (0: none at all). Returns 0: nothing, 1: decoded like any packet, 2: with error correction, 3: also
// with half-bytes swapped.
static WEAK_HOT int weak_decode(const weak_rec_t *rec, const elrs_lora_cfg_t *cfg, int t_fix, int narrow, int wide, uint16_t expect, uint16_t sync, int64_t now, int64_t until, elrs_lora_decode_t *d) {
    const int sf = cfg->sf, cr = cfg->cr, need = (64 + sf - 1) / sf, ns = (16 * cr + sf - 1) / sf, N = 2 << sf; weak_out_t o[2]; float k[2], pw[2], *const y = rec->iq; const int ny = rec->ny; int got = 0;
    if (!weak_syn[0]) for (int i = 0; i < 64; i++) { uint8_t e[8] = {0}; e[(i & 15) / 2] = (uint8_t)(1 << (i / 16 + 4 * (i & 1))); weak_syn[i] = weak_check(e, 0); }
    weak_setup(sf); memset(d, 0, sizeof *d); o[0].n = o[1].n = 0;
    const bool ready = weak_track.n >= 16, deep = ready && until && now - weak_plain < 100000;      // error correction only while packets keep arriving: noise must not become control data
    weak_swap = now - weak_plain < WEAK_SWAP_US;
    int looks = 0, first = 0;
    for (int clean = 0; ready && clean < 2 && !got; clean++) {
        if (clean && !(deep && weak_on & 2 && weak_blank(y, ny) + (rec->ny2 ? weak_blank(y + 2 * ny, rec->ny2) : 0))) break;
        weak_tone(y, ny, t_fix, sf, narrow / 2, wide / 2, k, pw);
        looks = fabsf(k[1] - k[0]) < .7f ? 1 : 2; first = pw[1] > 1.5f * pw[0];      // the transmitter is late now and then; most packets are where they should be
        for (int l = 0; l < looks && !got; l++) { const int i = l ^ first; o[i].slip = 0; o[i].power = o[i].noise = 1;
            weak_data(rec, sf, rec->ny2 ? need + 5 : need, (float)t_fix - 2 * k[i], false, &o[i]);      // two parts: most of the message is in the gap
            if (rec->ny2 || o[i].n < need) continue;
            weak_bytes(o[i].v, sf, o[i].p); if (weak_fits(o[i].p, expect, sync)) { got = 1; o[0] = o[i]; weak_track.cfo -= o[0].slip / 32; weak_count[i + 2 * clean]++; } }
    }
    if (!got && deep && weak_on & 1) {
        int16_t known[64]; weak_known(weak_last, known);
        for (int l = 0; l < looks && !got && WEAK_NOW() < until; l++) { weak_out_t *q = &o[l ^ first]; if (q->n < 4) continue;
            const float off = q->slip; weak_data(rec, sf, ns, q->t - 2 * off, true, q); const int s = weak_soft(sf, cr, q->have, expect, known, q->p);
            if (s >= 0) { got = s ? 3 : 2; if (!s) weak_track.cfo -= off / 64; o[0] = *q; weak_count[4 + (s > 0)]++; } }
    }
    if (got) { memcpy(d->payload, o[0].p, 8); d->have_payload = true; d->t_sfd = (int)lrintf(o[0].t) - 9 * N / 4; d->nsym = o[0].n; }
    else if (!ready || (!deep && !(++weak_track.missed & 7))) {      // not learned yet, or to see whether what was learned is still right
        for (int pass = 0; pass < 2 && !got; pass++) got = elrs_lora_decode_timed_ch(y, ny, 0, cfg, t_fix, pass ? wide : narrow, d) == 1 && d->have_payload && weak_fits(d->payload, expect, sync);
        if (got && ready && ++weak_track.bad > 8) weak_reset();
        if (got && !ready && weak_track.wait) weak_track.wait--;
        else if (got && !ready) { weak_tone(y, ny, d->t_sfd + 9 * N / 4, sf, 24, 24, k, pw); weak_track.cfo += k[0] / (float)++weak_track.n; }
        if (got) weak_count[6]++;
    }
    // Two corrected packets within 100 ms count as ordinary: by chance that happens once in millions of tries.
    if (got == 1 || (got == 2 && now - weak_full < 100000)) weak_plain = now;
    weak_open = weak_track.n >= 16 && now - weak_plain < 100000;
    if (got == 1) weak_track.bad = 0;
    if (got == 2) weak_full = now;
    if (got && !(d->payload[0] & 3)) memcpy(weak_last, d->payload, 8);
    return got;
}
