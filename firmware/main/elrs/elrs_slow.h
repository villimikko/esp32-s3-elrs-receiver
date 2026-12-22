// SPDX-License-Identifier: GPL-3.0-or-later
// Decoder for whole ELRS LoRa packets of any rate: SF5-SF8, 8 or 13 bytes, long interleaving 4/6 or 4/8.
// SF5/SF6 packets have two fixed up-chirps before the data. SF7/SF8 have none; there the first 8 symbols carry 2 bits fewer (rule and bit order
// from the LoRa-Long-Interleaver project), and the two sync chirps before the SFD (values 8 and 16) serve as reference.
// Input: int16 I/Q at 1.625 MS/s (2 samples per chip) from the fixed up-chirps (SF7/8: the sync chirps) to the last data symbol. Always uses the error correction:
// every symbol gives soft bits, every codeword takes the best of its 16 candidates. Also builds on a PC (ELRS_SLOW_HOST) for tests.
#pragma once
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#define SLOW_NMAX 512                                   // samples per SF8 symbol
#ifdef ELRS_SLOW_HOST
static void slow_fft(int16_t *x, int n) {               // like the S3's: natural order in, bit-reversed out, halved per stage
    static double tw[2][SLOW_NMAX]; if (!tw[0][0]) for (int k = 0; k < SLOW_NMAX; k++) { tw[0][k] = cos(-2 * M_PI * k / SLOW_NMAX); tw[1][k] = sin(-2 * M_PI * k / SLOW_NMAX); }
    for (int L = n; L >= 2; L >>= 1) for (int i = 0; i < n; i += L) for (int k = 0; k < L / 2; k++) {
        const double c = tw[0][k * (SLOW_NMAX / L)], s = tw[1][k * (SLOW_NMAX / L)]; const int a = i + k, b = a + L / 2;
        const double ar = x[2*a], ai = x[2*a+1], br = x[2*b], bi = x[2*b+1], dr = ar - br, di = ai - bi;
        x[2*a] = (int16_t)lrint((ar + br) / 2); x[2*a+1] = (int16_t)lrint((ai + bi) / 2);
        x[2*b] = (int16_t)lrint((dr * c - di * s) / 2); x[2*b+1] = (int16_t)lrint((dr * s + di * c) / 2);
    }
}
#define SLOW_HOT
#else
#include "dsps_fft2r.h"
int s3_fft2r_sc16_rnd(int16_t *data, int N, int16_t *w);
static int16_t *slow_w;
#define slow_fft(x, n) s3_fft2r_sc16_rnd((x), (n), slow_w)
#define SLOW_HOT IRAM_ATTR
#endif
typedef struct { int sf, cr, nb; } slow_fmt_t;          // spreading factor, coding 4/cr, packet bytes
typedef struct { int t_fix, kfix, nsym; bool sure; float score; uint8_t p[16]; } slow_out_t;       // score: mean peak over mean power per symbol
static inline int slow_symbols(const slow_fmt_t *f) {                                   // data symbols
    const int bits = f->cr * 2 * f->nb; return f->sf < 7 ? (bits + f->sf - 1) / f->sf : 8 + (bits - 8 * (f->sf - 2) + f->sf - 1) / f->sf;
}
static inline int slow_fixed(int sf) { return sf < 7 ? 2 : 0; }

static inline uint32_t slow_rev(uint32_t v) {
    v = (v >> 1 & 0x55555555u) | (v & 0x55555555u) << 1; v = (v >> 2 & 0x33333333u) | (v & 0x33333333u) << 2;
    v = (v >> 4 & 0x0f0f0f0fu) | (v & 0x0f0f0f0fu) << 4; return __builtin_bswap32(v);
}
// Work memory, 7 KB: down-chirp Q14, symbol, folded power, FFT table, bit-reversed bin numbers. On the S3 it shares SRAM with the chirp table
// of the replies (SLOW_MEM), so slow_sf must be cleared when that table is rebuilt.
static int16_t *slow_ref, *slow_buf; static int32_t *slow_pw; static uint16_t *slow_rv; static int slow_sf, slow_sh = 14;
#ifndef ELRS_SLOW_HOST
// d = q * r >> shift, 4 complex values at a time; conj: with the conjugate of r. q may be unaligned.
static __attribute__((noinline)) void IRAM_ATTR slow_mul(const int16_t *q, const int16_t *r, int16_t *d, int n4, int shift, bool conj) {
#define SLOW_MUL(a, b) __asm__ volatile("wsr.sar %4\n ee.ld.128.usar.ip q0, %0, 16\n loopnez %3, 1f\n" \
        " ee.ld.128.usar.ip q1, %0, 16\n ee.src.q q2, q0, q1\n ee.vld.128.ip q3, %1, 16\n" \
        " ee.cmul.s16 q4, q2, q3, " a "\n ee.cmul.s16 q4, q2, q3, " b "\n ee.vst.128.ip q4, %2, 16\n ee.orq q0, q1, q1\n1:\n" \
        : "+r"(q), "+r"(r), "+r"(d), "+r"(n4) : "r"(shift) : "memory")
    if (conj) SLOW_MUL("2", "3"); else SLOW_MUL("0", "1");
}
// Bit 0: plain product as in C; bits 1 and 2: the conjugate version gives q * conj(r) or its mirror image (as good for finding energy).
static int slow_ok = -1;
static void slow_check(void) {
    static int16_t t[2*20] __attribute__((aligned(16))), o[2*16] __attribute__((aligned(16))); int ok = 7;
    for (int k = 0; k < 40; k++) t[k] = (int16_t)(((k * 7919 + 4001) & 0x3fff) - 8192);
    for (int c = 0; c < 2; c++) {
        slow_mul(t + 2, slow_ref, o, 4, 14, c);
        for (int n = 0; n < 16; n++) {
            const int32_t ar = t[2*n+2], ai = t[2*n+3], br = slow_ref[2*n], bi = c ? -slow_ref[2*n+1] : slow_ref[2*n+1];
            const int re = (ar * br - ai * bi) >> 14, im = (ar * bi + ai * br) >> 14, e = abs(o[2*n] - re), f = abs(o[2*n+1] - im), g = abs(o[2*n+1] + im);
            if (!c && (e > 2 || f > 2)) ok &= ~1;
            if (c && (e > 2 || f > 2)) ok &= ~2;
            if (c && (e > 2 || g > 2)) ok &= ~4;
        }
    }
    slow_ok = ok;
}
#endif
static bool slow_init(int sf) {
    if (slow_sf == sf) return true;
#ifdef ELRS_SLOW_HOST
    static int16_t mem[7 * SLOW_NMAX] __attribute__((aligned(16)));
#else
    int16_t *const mem = (int16_t *)SLOW_MEM;
#endif
    const int M = 1 << sf, N = 2 * M;
    slow_ref = mem; slow_buf = mem + 2 * SLOW_NMAX; slow_pw = (int32_t *)(void *)(mem + 4 * SLOW_NMAX); slow_rv = (uint16_t *)(mem + 5 * SLOW_NMAX);
#ifndef ELRS_SLOW_HOST
    slow_w = mem + 6 * SLOW_NMAX; dsps_gen_w_r2_sc16(slow_w, SLOW_NMAX); dsps_bit_rev_sc16_ansi(slow_w, SLOW_NMAX >> 1);
#endif
    for (int n = 0; n < N; n++) {
        const float u = n * .5f, ph = 2 * (float)M_PI * (u * u / (2.0f * M) - u * .5f);
        slow_ref[2*n] = (int16_t)lrintf(16383 * cosf(ph)); slow_ref[2*n+1] = (int16_t)lrintf(-16383 * sinf(ph));
    }
    for (int k = 0; k < M; k++) { slow_rv[2*k] = (uint16_t)(2 * (slow_rev((uint32_t)k) >> (31 - sf))); slow_rv[2*k+1] = (uint16_t)(2 * (slow_rev((uint32_t)(N - M + k)) >> (31 - sf))); }
#ifndef ELRS_SLOW_HOST
    slow_check();
#endif
    slow_sf = sf; return true;
}
// How far the products are shifted: as little as the average level allows, weak signals would drown in rounding. Not by the strongest
// sample: one Wi-Fi burst would push everything else to zero.
static void slow_level(const int16_t *q, int ny) {
    int sum = 0, n = 0; for (int k = 0; k < 2 * ny; k += 7, n++) { const int a = q[k] < 0 ? -q[k] : q[k]; sum += a > 4000 ? 4000 : a; }
    const int top = 6 * (sum / (n + 1)) + 1;
    slow_sh = 14; while (slow_sh > 2 && top << (15 - slow_sh) < 22000) slow_sh--;
}
// Power per chip bin of one symbol at q[start]; up: look for up-chirps, otherwise down-chirps. Returns the best bin, -1 outside the buffer.
static SLOW_HOT int slow_sym(const int16_t *q, int ny, int start, int sf, bool up, float *ratio) {
    const int M = 1 << sf, N = 2 * M; int16_t *const b = slow_buf;
    *ratio = 0;
    if (start < 0 || start + N > ny) return -1;
    q += 2 * start;
#ifdef ELRS_SLOW_HOST
    const int16_t *r = slow_ref; const int s = up ? 1 : -1;
    for (int n = 0; n < N; n++) {
        const int32_t ar = q[2*n], ai = q[2*n+1], br = r[2*n], bi = s * r[2*n+1];
        b[2*n] = (int16_t)((ar * br - ai * bi) >> slow_sh); b[2*n+1] = (int16_t)((ar * bi + ai * br) >> slow_sh);
    }
#else
    slow_mul(q, slow_ref, b, N / 4, slow_sh, !up);
#endif
    slow_fft(b, N);
    uint32_t sum = 0; int32_t best = -1; int bk = 0; const uint16_t *v = slow_rv; int32_t *pw = slow_pw;
    for (int k = 0; k < M; k++, v += 2) {
        const int16_t *x = b + v[0], *y = b + v[1]; const int32_t a = x[0], c = x[1], d = y[0], e = y[1];
        const int32_t p = (int32_t)(((uint32_t)(a * a) + (uint32_t)(c * c)) >> 2) + (int32_t)(((uint32_t)(d * d) + (uint32_t)(e * e)) >> 2);
        pw[k] = p; sum += (uint32_t)p >> 4; if (p > best) { best = p; bk = k; }
    }
    *ratio = (float)best * (float)M / ((float)sum * 16 + 16 * M)      /* with the rounding noise */;
    return bk;
}
// Energy at a trial start t (first symbol after the SFD). SF5/6: the second fixed up-chirp and some data; SF7/8: sync chirps and SFD.
static float slow_metric(const int16_t *q, int ny, int t, int sf, int more) {
    float m = 0, r; const int N = 2 << sf;
    if (sf >= 7) for (int j = 0; j < 4; j++) { slow_sym(q, ny, t - 17 * N / 4 + j * N, sf, j < 2, &r); m += r; }
    for (int j = 1; j <= more; j++) { slow_sym(q, ny, t + j * N, sf, true, &r); m += r; }
    return m;
}
static bool slow_decode(const int16_t *q, int ny, const slow_fmt_t *f, int t_fix, int win, slow_out_t *o) {
    static const uint8_t cw[16] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17, 0xe8, 0x39, 0x9a, 0x4b, 0x5c, 0x8d, 0x2e, 0xff};
    const int sf = f->sf, M = 1 << sf, N = 2 * M, st = sf < 7 && win >= N / 2 ? N / 8 : N / 16, nib = 2 * f->nb, total = f->cr * nib;
    if (!slow_init(sf)) return false;
    slow_level(q, ny);
    // coarse scan, then a triangle through the best three points: the energy falls off linearly with the timing error
    float m[48]; int n = 0, bi = 0; const int half = (sf < 7 && win > N / 2 ? N / 2 : win) / st;       // SF5/6: the energy repeats with every symbol, see below
    for (int k = -half; k <= half && n < 48; k++, n++) { m[n] = slow_metric(q, ny, t_fix + k * st, sf, sf >= 7 ? 0 : win > 2 * st ? 2 : 3); if (m[n] > m[bi]) bi = n; }
    int t = t_fix + (bi - half) * st;
    if (bi > 0 && bi < n - 1) {
        const float l = m[bi-1], c = m[bi], r = m[bi+1], slope = c - (l < r ? l : r);
        if (slope > 0) t += (int)lrintf(.5f * st * (r - l) / slope);
    }
    // one more point on each side with more symbols; not once the time is known well
    if (sf < 7 || win > st) { const int d = st / 4 > 1 ? st / 4 : 1; const float a = slow_metric(q, ny, t - d, sf, sf >= 7 ? 1 : 5), b = slow_metric(q, ny, t, sf, sf >= 7 ? 1 : 5), c = slow_metric(q, ny, t + d, sf, sf >= 7 ? 1 : 5);
      const float slope = b - (a < c ? a : c); if (a > b && a > c) t -= d; else if (c > b) t += d; else if (slope > 0) t += (int)lrintf(.5f * d * (c - a) / slope); }
    // one sample moves the tone by half a bin: take the start where the reference chirps sit on a bin, not between two
    const int ra = sf >= 7 ? -17 * N / 4 : 0, step = sf >= 7 ? 8 : 0;         // first reference chirp; the second one's value is this much higher
    // SF5/6: which symbol is the first? The one that starts a pair with the same value, clear both times.
    if (sf < 7 && win > N / 2) {
        float pb = -1; int go = 0;
        for (int u = -1; u <= 1; u++) {
            const int a = t + u * N; if (a < t_fix - win || a > t_fix + win) continue;
            float x, y; const int j = slow_sym(q, ny, a, sf, true, &x), k = slow_sym(q, ny, a + N, sf, true, &y), d = (j - k) & (M - 1);
            const float v = j < 0 || k < 0 ? 0 : (x < y ? x : y) * (d < 2 || d == M - 1 ? 3 : 1);
            if (v > pb) { pb = v; go = u; }
        }
        t += go * N;
    }
    float r1 = 0, r2 = 0, rb = -1; int k1 = -1, k2 = -1; const int tc = t;
    for (int d = -1; d <= 1; d++) {
        float a, b; const int x = slow_sym(q, ny, tc + d + ra, sf, true, &a), y = slow_sym(q, ny, tc + d + ra + N, sf, true, &b);
        if (y >= 0 && a + b > rb) { rb = a + b; r1 = a; r2 = b; k1 = x; k2 = y; t = tc + d; }
    }
    if (k2 < 0) return false;
    const int kfix = ((r2 >= r1 ? k2 - step : k1) - (sf >= 7 ? 7 : 0)) & (M - 1);          // bin of the value 1
    o->sure = ((k1 + step - k2 + 1) & (M - 1)) <= 2 && r1 > 2.2f * (.69f * sf + .6f) && r2 > 2.2f * (.69f * sf + .6f);
    float soft[8][26]; memset(soft, 0, sizeof soft);
    const int ns = slow_symbols(f); float score = 0; int used = 0;
    for (int j = 0, first = 0; j < ns; j++) {
        float r; if (slow_sym(q, ny, t + (slow_fixed(sf) + j) * N, sf, true, &r) < 0) break;
        score += r; used++;
        const int w = sf >= 7 && j < 8 ? sf - 2 : sf, L = 1 << w;       // bits in this symbol
        int32_t *const v = (int32_t *)(void *)slow_buf; float sum = 0;  // power by transmitted (Gray-coded) value
        for (int g = 0; g < L; g++) {
            int z = w < sf ? g << 2 | (__builtin_popcount((unsigned)g) & 1) << 1 : g; z ^= z >> 1; z ^= z >> 2; z ^= z >> 4;
            v[g] = slow_pw[(z + kfix) & (M - 1)]; if (w < sf) v[g] += (slow_pw[(z + kfix + 1) & (M - 1)] >> 1) + (slow_pw[(z + kfix - 1) & (M - 1)] >> 1);
            sum += (float)v[g];
        }
        const float s = 1.0f / sqrtf(sum + 1);
        for (int b = 0, len = L; b < w; b++, len >>= 1) {               // strongest bin with this bit 0 and 1, then merge pairs for the next bit
            int32_t m0 = 0, m1 = 0;
            for (int k = 0; k < len; k += 2) { const int32_t x = v[k], y = v[k+1]; if (x > m0) m0 = x; if (y > m1) m1 = y; v[k/2] = x > y ? x : y; }
            int i = first + b; if (i >= total) i -= total - 1;
            soft[i / nib][i % nib] += (sqrtf((float)m1) - sqrtf((float)m0)) * s;
        }
        first += w;
    }
    uint8_t w = 255; memset(o->p, 0, sizeof o->p);
    for (int k = 0; k < nib; k++) {
        // Signs that already form a codeword: no other can score higher. Bits 0-3 of a codeword are its number.
        float best = -1e9f; int bc = 0; unsigned hard = 0; for (int i = 0; i < f->cr; i++) hard |= (unsigned)(soft[i][k] > 0) << i;
        if (hard == (cw[hard & 15] & ((1u << f->cr) - 1))) bc = hard & 15;
        else for (int c = 0; c < 16; c++) { float a = 0; for (int i = 0; i < f->cr; i++) a += cw[c] >> i & 1 ? soft[i][k] : -soft[i][k]; if (a > best) { best = a; bc = c; } }
        o->p[k / 2] |= (uint8_t)(bc << (k & 1 ? 4 : 0));
    }
    for (int j = 0; j < f->nb; j++) { o->p[j] ^= w; w = (uint8_t)(w << 1 | (((w >> 7) ^ (w >> 5) ^ (w >> 4) ^ (w >> 3)) & 1)); }
    o->t_fix = t; o->kfix = kfix; o->nsym = used; o->score = used ? score / used : 0;
    return used == ns;
}
// Twice the frequency offset in bins, from a down-chirp's and an up-chirp's bin: a timing error moves them in opposite directions.
static int slow_offset(int down, int up, int sf) {
    const int M = 1 << sf;
#ifndef ELRS_SLOW_HOST
    if (slow_ok & 4) down = M - down;                   // the vector version gives the mirror image
#endif
    const int d = (down + up) & (M - 1); return d >= M / 2 ? d - M : d;
}
static int slow_off2; static float slow_quiet, slow_clear;       // of the last packet start
static void slow_quiet_update(const int16_t *q, int ny) {       // the lowest level seen lately
    float low = 1e9f;
    for (int k = 0; k + 256 <= ny; k += 256) { int e = 0; for (int n = 0; n < 512; n += 5) e += abs(q[2*k+n]); const float m = e / 103.0f; if (m < low) low = m; }
    slow_quiet = slow_quiet == 0 || low < slow_quiet ? low : slow_quiet + (low - slow_quiet) * .02f;
}
// A strong transmitter is also heard one channel away, but there the filter cuts pieces out of every chirp: loud, yet unclear.
// Compares the clarity (score) with what this loudness should give. Measured: own channel 1.0-1.6, leaked 0.4.
static bool slow_own(const int16_t *q, int from, int to, int sf, float score) {
    int e = 0, n = 0; for (int k = 2 * (from < 0 ? 0 : from); k < 2 * to; k += 5, n++) e += abs(q[k]);
    const float lev = (float)e / (n + 1), x = slow_quiet / (lev + 1), full = .57f * (1 << sf) * (1 - x * x);
    slow_clear = full > 0 ? score / full : 1;
    return slow_clear > .6f || lev < 2.5f * slow_quiet;
}
// Look for a packet start (2.25 down-chirps, then 2 up-chirps) anywhere in the buffer. Returns the start of the first down-chirp or -1.
static int slow_find(const int16_t *q, int ny, int sf, float *score) {
    if (!slow_init(sf)) return -1;
    slow_level(q, ny);
    const int N = 2 << sf, st = N / 4; float r, best = 0; int bt = -1; *score = 0;
    float any = 0; for (int t = 0; t + N <= ny; t += N) { slow_sym(q, ny, t, sf, true, &r); if (r > any) any = r; }       // quick look first
    const float noise = .69f * sf + .6f; if (any < 2.2f * noise) return -1;
    // SF5/6: 2 up-chirps after the SFD with equal values. SF7/8: 2 before it, 8 apart.
    const int up = sf >= 7 ? -2 * N : 9 * N / 4, apart = sf >= 7 ? 8 : 0, mask = (1 << sf) - 1;
    for (int t = sf >= 7 ? 2 * N : 0; t + (sf >= 7 ? 2 * N : 17 * N / 4) <= ny; t += st) {
        // each pair must be strong on its own and have the right distance
        float a, b, c, d; int x = slow_sym(q, ny, t, sf, false, &a); if (a < 1.6f * noise) continue;
        x -= slow_sym(q, ny, t + N, sf, false, &b); if (b < 1.6f * noise || ((x + 1) & mask) > 2) continue;
        int y = slow_sym(q, ny, t + up, sf, true, &c); if (c < 1.6f * noise) continue;
        y -= slow_sym(q, ny, t + up + N, sf, true, &d); if (d < 1.6f * noise || ((y + apart + 1) & mask) > 2) continue;
        r = a + b + c + d; if (r > best) { best = r; bt = t; }
    }
    if (bt < 0 || best < 8 * noise) return -1;
    int c0 = bt; float bs = 0;
    for (int k = -4; k <= 4; k++) {
        const int t = c0 + k * st / 4; float d = 0;
        slow_sym(q, ny, t, sf, false, &r); d += r; slow_sym(q, ny, t + N, sf, false, &r); d += r;
        slow_sym(q, ny, t + up, sf, true, &r); d += r; slow_sym(q, ny, t + up + N, sf, true, &r); d += r;
        if (d > bs) { bs = d; bt = t; }
    }
    *score = bs / 4;
    slow_quiet_update(q, ny); const bool own = slow_own(q, bt + (sf >= 7 ? -2 * N : 0), bt + 2 * N, sf, *score);
    { const int x = slow_sym(q, ny, bt, sf, false, &r), y = slow_sym(q, ny, bt + up, sf, true, &r) - (sf >= 7 ? 8 : 1); slow_off2 = slow_offset(x, y, sf); }
    return own ? bt : -2;
}
// CRC-16 of the 13-byte packets (polynomial 0x3D65); returns the start value that makes the packet valid.
static uint16_t slow_crc16(const uint8_t *d, int n, uint16_t c) {
    while (n--) { c ^= (uint16_t)(*d++ << 8); for (int b = 0; b < 8; b++) c = (uint16_t)(c << 1 ^ (c & 0x8000 ? 0x3D65 : 0)); }
    return c;
}
static uint16_t slow_crc16_init(const uint8_t p[13]) {
    static const uint8_t zero[11] = {0};
    static uint16_t inv[16]; static bool ready;
    if (!ready) {
        uint16_t col[16];
        for (int i = 0; i < 16; i++) { col[i] = slow_crc16(zero, 11, (uint16_t)(1u << i)); inv[i] = (uint16_t)(1u << i); }
        for (int bit = 0; bit < 16; bit++) {
            int k = bit; while (k < 16 && !(col[k] >> bit & 1)) k++;
            if (k == 16) continue;
            uint16_t x = col[k]; col[k] = col[bit]; col[bit] = x; x = inv[k]; inv[k] = inv[bit]; inv[bit] = x;
            for (int i = 0; i < 16; i++) if (i != bit && col[i] >> bit & 1) { col[i] ^= col[bit]; inv[i] ^= inv[bit]; }
        }
        ready = true;
    }
    const uint16_t t = (uint16_t)((p[11] | p[12] << 8) ^ slow_crc16(p, 11, 0)); uint16_t v = 0;
    for (int j = 0; j < 16; j++) if (t >> j & 1) v ^= inv[j];
    return v;
}
