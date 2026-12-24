// SPDX-License-Identifier: GPL-3.0-or-later
// Weak-signal decoder for packets whose time and frequency offset are known (integers only; also runs on a PC). c3lora.h finds the link, this file
// follows it. What makes it better: sums over exactly half a chip, laid at the packet's own time, so the parts of a chirp before and after its jump
// add up in phase; the receiver's constant offset is taken out; and all 22 symbols with error correction when the first 11 are not enough.
// Time unit: 1/13 sample at 16 MS/s; half a chip = 128 units.
#pragma once
#include "c3lora.h"
enum { HALF = 128, NSYM = 22 };
typedef struct {                                                  // one packet: one recording, or two with a gap between them
    const uint32_t *w[2]; int32_t from[2], len[2];                // samples; `from`: first sample's number, counted from the start of the first recording
    int32_t t; int cfo;                                           // expected start of the first fixed chirp, frequency offset in 1/16 bin
    uint32_t dci, dcq, flip; int level;                                // found here: the receiver's constant offset (sums of 10 samples), mean power of a sample
    int rot, shift, err, q;                                       // offset taken out in 1/8 bin and in whole bins, error of t in 1/16 chip (+: packet earlier), clearness 0 ... 256
    uint32_t power;                                               // of the packet's own signal, full scale 4096 * 4096
} fine_t;
typedef struct {
    uint32_t half[11 * 2 * 64 + 2]; uint16_t p[NSYM][64], noise[NSYM], top[NSYM]; uint8_t sh[NSYM], hard[NSYM], met[NSYM][64]; int16_t in[NSYM * 6 + 4], prior[NSYM * 6 + 4];
    uint32_t tone[4 * 64 + 2], sum[64]; int32_t re[2][64], im[2][64];      // work space
    fine_t f; lora_pkt_t last; int cr, seed, slot, step, tries, clear;      // the packet that error correction is working on
} fine_mem_t;
static fine_mem_t *FM;                                            // 13 KB

static void HOT fine_open(fine_t *f) {                            // constant offset and level, from every 16th sample
    enum { N = 512 }; const uint32_t *x = f->w[0]; const uint32_t flip = f->flip = 0x80200u | (x[0] & 0x7f00000u); uint32_t a = 0, b = 0, e = 0;
    for (const uint32_t *const end = x + 16 * N; x < end; x += 64) {
        uint32_t y = x[0] ^ flip, z = y & 0x3ffu; const int32_t i = (int32_t)z - 512, q = (int32_t)(y >> 10 & 0x3ffu) - 512; e += (uint32_t)(i * i + q * q);
        a += y & 0xfffffu; b += z; y = x[16] ^ flip; a += y & 0xfffffu; b += y & 0x3ffu; y = x[32] ^ flip; a += y & 0xfffffu; b += y & 0x3ffu; y = x[48] ^ flip; a += y & 0xfffffu; b += y & 0x3ffu;
    }
    const uint32_t s = b, q = (a - b) >> 10; const int32_t i = (int32_t)s - 512 * N, j = (int32_t)q - 512 * N;
    f->dci = (s * 10 + N / 2) / N; f->dcq = (q * 10 + N / 2) / N << 10; f->level = (int)(e / (N / 4)) - (int)(((int64_t)i * i + (int64_t)j * j) / (N * N));
    f->rot = ((f->cfo + 1) & 15) >> 1; f->shift = (f->cfo - 2 * f->rot + 8) >> 4;
}
// Half-chip sums from time t on, I in the high half and Q in the low one: plain sums and differences of such words are right for both.
// Exact way: two sums of 10 samples, of the whole words and of their low 10 bits; the difference holds the other value. `flip` clears the gain number above it.
// Weak signals take 27 % less time: one sum of whole words. Its low 10 bits are the first value's sum as long as that stays within +-512, that is +-51 per sample.
#define TEN(ADD) ADD(0) ADD(1) ADD(2) ADD(3) ADD(4) ADD(5) ADD(6) ADD(7) ADD(8) ADD(9)
#define ADD2(j) y = x[j] ^ flip; a += y; y &= 0x3ffu; b += y;
#define ADD1(j) y = x[j] ^ flip; a += y;
#ifdef C3_SWAP
#define FINE_PAIR(a, b) (((a) << 6) + (uint32_t)(b))               // a: Q * 1024 with other things from bit 27 on, b: I
#else
#define FINE_PAIR(a, b) (((uint32_t)(b) << 16) + (uint32_t)((int32_t)((a) << 6) >> 16))
#endif
#define FINE_EXACT(x) uint32_t a = 0, b = 0, y; TEN(ADD2) a -= b + dcq; b -= dci;
#define FINE_QUICK(x) uint32_t a = 0, y; TEN(ADD1) a -= dc; const int32_t b = (int32_t)(a << 22) >> 22; a -= (uint32_t)b;
static void HOT fine_box(const fine_t *f, int32_t t, int n, uint32_t *out) {
    for (; t < 0 && n; n--, t += HALF) *out++ = 0;                // before the recording
    int i = t / 13, ph = t % 13; const uint32_t dci = f->dci, dcq = f->dcq, dc = dci + dcq, flip = f->flip; const bool weak = f->level < 1600;
    for (int r = 0; r < 2; r++) {
        const uint32_t *x = f->w[r] + (i - f->from[r]); if (i < f->from[r] || i + n * HALF / 13 + 11 > f->from[r] + f->len[r]) continue;
#define ALL(SUM) for (const uint32_t *const end = out + n; out < end;) { SUM(x) *out++ = FINE_PAIR(a, b); x += 9; ph += 11; if (ph >= 13) { ph -= 13; x++; } }      // 128 / 13 samples
        if (weak) ALL(FINE_QUICK) else ALL(FINE_EXACT)             // all of it is in one recording
#undef ALL
        return;
    }
    for (int k = 0; k < n; k++) {                                 // over the gap or the end: zeros there
        const int r = f->len[1] && i >= f->from[1]; const uint32_t *const x = f->w[r] + (i - f->from[r]);
        if (i + 10 > f->from[r] + f->len[r]) out[k] = 0; else { FINE_EXACT(x) out[k] = FINE_PAIR(a, b); }
        i += 9; ph += 11; if (ph >= 13) { ph -= 13; i++; }
    }
}
static uint32_t F_top, F_all;                                     // power of the strongest tone and of all, scaled like p
static int F_share;                                               // of the energy in the strongest tone, 0 ... 256; noise alone: about 18 with 64 tones, 31 with 32
static int32_t F_z[2 * 64];                                       // the last spectrum
// Two stages of the Fourier transform at once, on groups of `h`; st: step in the table.
static inline __attribute__((always_inline)) void fine_stage(const int h, const int st, const int N) {
    for (int j = 0; j < h; j++) {
        const int32_t a1 = L_TW[j * st][0], b1 = L_TW[j * st][1], a2 = L_TW[2 * j * st][0], b2 = L_TW[2 * j * st][1], a3 = L_TW[3 * j * st][0], b3 = L_TW[3 * j * st][1];
        for (int32_t *z = F_z + 2 * j; z < F_z + 2 * N; z += 8 * h) {
#define MUL(r, i, k, a, b) const int32_t x##r = z[2 * k * h], y##r = z[2 * k * h + 1], r = (x##r * a - y##r * b) >> 12, i = (x##r * b + y##r * a) >> 12;
            MUL(br, bi, 1, a2, b2) MUL(cr, ci, 2, a1, b1) MUL(dr, di, 3, a3, b3)
#undef MUL
            const int32_t s0 = z[0] + br, t0 = z[1] + bi, s1 = z[0] - br, t1 = z[1] - bi, u0 = cr + dr, v0 = ci + di, u1 = cr - dr, v1 = ci - di;
            z[0] = s0 + u0; z[1] = t0 + v0; z[4 * h] = s0 - u0; z[4 * h + 1] = t0 - v0; z[2 * h] = s1 + v1; z[2 * h + 1] = t1 - u1; z[6 * h] = s1 - v1; z[6 * h + 1] = t1 + u1;
        }
    }
}
// One symbol: h = its half chips from one before its start on. Leaves the powers of all tones in p, scaled down by 1 << *sh, and returns the strongest one.
static int HOT fine_symbol(const uint32_t *h, bool up, int rot, uint16_t *p, uint8_t *sh) {
    const int N = L_N, m = L_mirror ? -1 : 1, su = up ? 1 : -1; const int16_t *ref = N == 64 ? L_UP64[rot][0] : L_UP32[rot][0]; const uint8_t *rev = N == 64 ? L_REV64 : L_REV32; uint32_t e = 0, h0 = h[0], h1 = h[1]; h += 2;
    for (const uint8_t *const end = rev + N; rev < end; h += 2, ref += 2) {
        const uint32_t h2 = h[0], h3 = h[1], y = 2 * (h1 + h2) + h0 + h3; h0 = h2; h1 = h3;      // from half chips to chips; at full scale it just fits 16 bits
        const int32_t a = (int32_t)(y + 0x8000) >> 16, b = m * (int16_t)y, c = ref[0], s = su * ref[1]; int32_t *const z = F_z + 2 * *rev++;
        e += (uint32_t)(a * a + b * b) >> 8; z[0] = (a * c - b * s) >> 14; z[1] = (a * s + b * c) >> 14;
    }
    for (int32_t *z = F_z; z < F_z + 2 * N; z += 8) {
        const int32_t ar = z[0] + z[2], ai = z[1] + z[3], br = z[0] - z[2], bi = z[1] - z[3], cr = z[4] + z[6], ci = z[5] + z[7], dr = z[4] - z[6], di = z[5] - z[7];
        z[0] = ar + cr; z[1] = ai + ci; z[4] = ar - cr; z[5] = ai - ci; z[2] = br + di; z[3] = bi - dr; z[6] = br - di; z[7] = bi + dr;
    }
    fine_stage(4, 4, N);
    if (N == 64) fine_stage(16, 1, 64);
    else for (int j = 0; j < 16; j++) {
        int32_t *const z = F_z + 2 * j; const int32_t a = L_TW[2 * j][0], b = L_TW[2 * j][1], x = z[32], y = z[33], r = (x * a - y * b) >> 12, i = (x * b + y * a) >> 12;
        z[32] = z[0] - r; z[33] = z[1] - i; z[0] += r; z[1] += i;
    }
    // the strongest tone cannot have more than N * e * 256 / 16 (Parseval): scale so that it stays below 65536
    const int bits = 32 - __builtin_clz(e | 1) + L_SF + 4 - 16, sp = bits > 0 ? (bits + 1) / 2 : 0; uint32_t top = 0; const uint16_t *best = p, *const p0 = p; *sh = (uint8_t)(2 * sp);
    for (const int32_t *z = F_z; z < F_z + 2 * N; z += 2) { const int32_t x = z[0] >> sp, y = z[1] >> sp; const uint32_t v = (uint32_t)(x * x + y * y); *p = (uint16_t)v; if (v > top) { top = v; best = p; } p++; }
    const int k = L_SF + 4 - 2 * sp; F_top = top; F_all = k >= 0 ? e << k : e >> -k; F_share = (int)((top << 8) / (F_all | 1)); if (F_share > 256) F_share = 256;
    return (int)(best - p0);
}
// Tone of n equal chirps (1 or 2) from time t on, in 1/16 bin from where it is expected (`want`, whole bins). *q: how clear, 0 ... 256; noise alone: about 15 (SF6), 25 (SF5).
static int HOT fine_tone(const fine_t *f, int32_t t, int n, bool up, int rot, int want, int *q) {
    uint32_t *const h = FM->tone, *const sum = FM->sum; int32_t (*const re)[64] = FM->re, (*const im)[64] = FM->im; uint16_t p[64]; const int N = L_N; uint8_t sh; uint32_t all = 0;
    fine_box(f, t - 2 * HALF, n * 2 * N + 2, h); memset(sum, 0, sizeof FM->sum);
    for (int s = 0; s < n; s++) {
        (void)fine_symbol(h + 2 * N * s, up, rot, p, &sh);
        for (int k = 0; k < N; k++) { sum[k] += p[k]; all += p[k]; re[s][k] = F_z[2 * k] >> sh / 2; im[s][k] = F_z[2 * k + 1] >> sh / 2; }
    }
    int b = 0, d = 0; for (int k = 0; k < N; k++) { const int e = (k - want + 2) & (N - 1); uint32_t v = sum[k]; if (e <= 4) v += v / 2; if (v > (uint32_t)d) { d = (int)v; b = k; } }      // most packets are in time
    *q = (int)(sum[b] * 128 / (all / 2 + 1)); int64_t num = 0, den = 1; const int u = (b + 1) & (N - 1); d = (b - 1) & (N - 1);
    for (int s = 0; s < n; s++) {                                 // between the tones: Jacobsen's formula, times 1.56 as the filter weakens a chirp's ends
        const int32_t dr = re[s][d] - re[s][u], di = im[s][d] - im[s][u], er = 2 * re[s][b] - re[s][d] - re[s][u], ei = 2 * im[s][b] - im[s][d] - im[s][u];
        num += (int64_t)dr * er + (int64_t)di * ei; den += (int64_t)er * er + (int64_t)ei * ei;
    }
    while (den > 0x1ffffff) { den >>= 4; num >>= 4; }
    int part = ((int)num * 50 / (int)den + 51) / 2 - 25; if (part > 9) part = 9; if (part < -9) part = -9;
    const int late = 11 * N; return ((16 * (b - want) + part + late) & (16 * N - 1)) - late;      // late packets are common, early ones are not recorded: 11/16 symbol late to 5/16 early
}
// Exact time from the two fixed up-chirps (code 1). A chirp that starts late looks like one with a frequency offset, and that one is known.
static void HOT fine_time(fine_t *f) {
    f->err = 0;
    for (int pass = 0; pass < 2; pass++) {
        int e = fine_tone(f, f->t + pass * 2 * L_N * HALF, 2 - pass, true, f->rot, f->shift + 1, &f->q) + 2 * f->rot + 16 * f->shift - f->cfo;
        if (f->q < (L_N == 64 ? 16 : 24)) e = 0;                  // hidden by a burst: trust the expected time
        f->t -= 16 * e; f->err += e; if (e < 32 && e > -32) break;      // else they were partly outside the window: measure the second one again
    }
}
// Error of the frequency offset in 1/16 bin, from the two down-chirps before (they must be in the recording): their tone moves the other way.
static bool HOT fine_offset(const fine_t *f, int *e) {
    int q; const int want = (f->cfo + 8) >> 4; *e = (fine_tone(f, f->t - 9 * L_N * HALF / 2, 2, false, 0, want, &q) + 16 * want - f->cfo) / 2;
    return q > 50 && f->q > 50 && *e > -24 && *e < 24;
}
static void HOT fine_values(const fine_t *f, const uint32_t *h, int j) {
    const int b = fine_symbol(h, true, f->rot, FM->p[j], &FM->sh[j]); FM->hard[j] = (uint8_t)((b - f->shift - 1) & (L_N - 1));
    FM->top[j] = (uint16_t)F_top; FM->noise[j] = (uint16_t)(F_all > F_top ? (F_all - F_top) / (uint32_t)(L_N - 1) + 1 : 1);      // per tone
}
static int32_t fine_at(const fine_t *f, int j) { return f->t + (2 + j) * 2 * L_N * HALF - 2 * HALF; }
static int fine_symbols(int cr) { return (16 * cr + L_SF - 1) / L_SF; }
// Normal packets have the slot number in the CRC start value, SYNC packets do not. Noise passes once in 16384.
static bool fine_check(const lora_pkt_t *o, int seed, int slot) { return o->init == ((o->p[0] & 3) == 2 ? seed : (seed ^ (slot & 255))); }
// The symbols with the message bits, no error correction. The tones must also stand out clearly, which noise never does (6 sigma).
static bool HOT fine_quick(fine_t *f, int seed, int slot, lora_pkt_t *o) {
    uint32_t h[2 * 64 + 2], power = 0; int share = 0; const int nd = NDATA;
    for (int j = 0; j < nd; j++) { fine_box(f, fine_at(f, j), 2 * L_N + 2, h); fine_values(f, h, j); share += F_share; const int s = FM->sh[j] - 8; power += (s < 0 ? F_top >> -s : F_top << s) / (uint32_t)nd; }
    f->power = L_N == 64 ? power * 2 / 39 : power * 8 / 39;        // measured: what the filters and the Fourier transform make of it
    lora_bits(FM->hard, nd, o); return share >= nd * (L_N == 64 ? 28 : 44) && fine_check(o, seed, slot);
}
// Error correction, in small steps so that it can run while the next packet is recorded. First the half chips of the other symbols are kept, as the
// recording is overwritten soon. Then: what the code words say about their bits goes back into the symbols, where it rules out values, and so on.
static void HOT fine_keep(const fine_t *f, int cr, int seed, int slot) {
    const int nd = NDATA; fine_mem_t *const m = FM; fine_box(f, fine_at(f, nd), (fine_symbols(cr) - nd) * 2 * L_N + 2, m->half);
    m->f = *f; m->cr = cr; m->seed = seed; m->slot = slot; m->step = nd; m->tries = m->clear = 0; memset(m->last.p, 0, 8);
}
static C3TAB const uint8_t F_CW[8] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17};      // the other 8 of the 16 code words are these inverted
static C3TAB const uint8_t F_MASK[8] = {1, 2, 4, 0, 7, 6, 3, 5};
static void HOT fine_metric(int ns) {                             // log-likelihood of every value of every symbol
    fine_mem_t *const m = FM; const int N = L_N; uint32_t mean = 0, n2 = 0, amp = 0; int clean = 0, used = 0; const uint16_t *const top = m->top; uint8_t base = 32; memset(m->prior, 0, sizeof m->prior);
    for (int j = 0; j < ns; j++) if (top[j] && m->sh[j] < base) base = m->sh[j];
#define ABS(v, j) ((uint32_t)(v) << (m->sh[j] - base > 14 ? 14 : m->sh[j] - base))
    for (int j = 0; j < ns; j++) if (top[j]) { mean += ABS(m->noise[j], j) / 32; used++; }
    for (int j = 0; j < ns; j++) if (top[j] && ABS(m->noise[j], j) / 32 <= mean * 3 / 2 / (uint32_t)used + 1) { n2 += ABS(m->noise[j], j) / 32; amp += ABS(top[j], j) / 32; clean++; }
    const float n = ((float)n2 + .5f) / (float)(clean ? clean : 1); float a = (float)amp / (float)(clean ? clean : 1) - n; if (a < n) a = n;
    uint8_t gray[64]; for (int k = 0; k < N; k++) { const unsigned v = (unsigned)(k - m->f.shift - 1) & (unsigned)(N - 1); gray[k] = (uint8_t)(v ^ v >> 1); }
    const uint32_t loud = (uint32_t)(1.5f * n); uint32_t usual = 0, w = 0; int e0 = 0, e = 0;
    for (int j = 0; j < ns; j++) {                                // ln I0(sqrt(t)), t = 4 * amplitude^2 * power / noise^2; a symbol with a burst of interference counts by its own noise
        if (!top[j]) { memset(m->met[j], 0, 64); continue; }
        const uint32_t own = ABS(m->noise[j], j) / 32;
        if (own > loud || !usual) {
            float z = own > loud ? (float)own : n; if (z < a / 8) z = a / 8;
            union { float f; uint32_t u; } x = {4 * a / (z * z) / 32}; w = ((x.u & 0x7fffffu) | 0x800000u) >> 8; e = 15 + 127 - (int)(x.u >> 23);      // power * x = t, as an integer product and a shift
            if (own <= loud) { usual = w; e0 = e; }
        } else { w = usual; e = e0; }
        int shift = e - (m->sh[j] - base); shift = shift < 0 ? 0 : shift > 31 ? 31 : shift; const uint16_t *p = m->p[j]; uint8_t *const met = m->met[j];
        for (const uint8_t *g = gray; g < gray + N; g++) { uint32_t t = *p++ * w >> shift; if (t > 255) t = 255; met[*g] = L_LN[t]; }
    }
#undef ABS
}
static bool HOT fine_round(int ns, lora_pkt_t *o) {
    fine_mem_t *const m = FM; const int N = L_N, sf = L_SF, planes = m->cr, total = 16 * planes, tail = ns * sf - total; int16_t *const in = m->in, *const prior = m->prior;
    for (int j = 0; j < ns; j++) {                                // symbols -> bits
        const int16_t *const pr = prior + j * sf; const uint8_t *const met = m->met[j]; int a[64], n = N;
        if (m->step == ns + 2) for (int k = 0; k < N; k++) a[k] = met[k];      // first round: the bits know nothing yet
        else {
            a[0] = 0; for (int b = 0; b < sf; b++) { const int e = pr[b]; int *const x = a, *const y = a + (1 << b); for (int k = 0; k < 1 << b; k++) y[k] = x[k] + e; }
            for (int k = 0; k < N; k++) a[k] += met[k];
        }
        for (int b = sf - 1; b >= 0; b--) {                       // halve the list each time, keeping the better of two
            n >>= 1; int m0 = -99999, m1 = m0; for (int *x = a, *const end = a + n; x < end; x++) { const int u = *x, v = x[n]; if (u > m0) m0 = u; if (v > m1) m1 = v; if (v > u) *x = v; }
            in[j * sf + b] = (int16_t)(m1 - m0 - pr[b]);
        }
    }
    int16_t again[4], once[4]; for (int i = 0; i < tail; i++) { once[i] = in[1 + i]; again[i] = in[total + i]; in[1 + i] = (int16_t)(once[i] + again[i]); }      // the last symbol repeats the first bits
    uint16_t pl[8] = {0};
    for (int k = 0; k < 16; k++) {                                // code words of 4 message bits
        // How well the 8 words with bit 3 clear fit (the other 8 are their inverse, with the opposite sign): bit i is the parity of F_MASK[i] & word.
        int x[8] = {0}, best = -1, c = 0; for (int i = 0; i < planes; i++) x[F_MASK[i]] = -in[16 * i + k];
        for (int h = 1; h < 8; h *= 2) for (int i = 0; i < 8; i++) if (!(i & h)) { const int a = x[i], b = x[i + h]; x[i] = a + b; x[i + h] = a - b; }
        for (int i = 0; i < 8; i++) if (abs(x[i]) > best) { best = abs(x[i]); c = i; }
        const unsigned word = x[c] >= 0 ? F_CW[c] : F_CW[c] ^ 255u;
        for (int i = 0; i < planes; i++) {                        // best word with the bit set against the best one with it clear
            int hi = -99999, lo = 99999; for (int w = 0; w < 8; w++) { const int v = F_CW[w] >> i & 1 ? x[w] : -x[w]; if (v > hi) hi = v; if (v < lo) lo = v; }
            prior[16 * i + k] = (int16_t)(((hi + lo) / 2 - in[16 * i + k]) * 21 >> 5);
        }
        for (int i = 0; i < 8; i++) pl[i] |= (uint16_t)((word >> i & 1u) << k);
    }
    for (int i = 0; i < tail; i++) { const int e = prior[1 + i]; prior[1 + i] = (int16_t)(e + (again[i] * 21 >> 5)); prior[total + i] = (int16_t)(e + (once[i] * 21 >> 5)); }
    lora_bytes(pl, o); if (!memcmp(o->p, m->last.p, 8)) return false;
    m->last = *o; m->tries++; int clear = 0, used = 0;
    for (int j = 0; j < ns; j++) {                                // how far the tones of this message stand out of the noise
        unsigned v = 0; for (int b = 0; b < sf; b++) { int bit = sf * j + b; if (bit >= total) bit -= total - 1; v |= (unsigned)(pl[bit / 16] >> bit % 16 & 1) << b; }
        v ^= v >> 1; v ^= v >> 2; v ^= v >> 4; const int r = m->p[j][(v + (unsigned)m->f.shift + 1) & (unsigned)(N - 1)] * 16 / m->noise[j]; if (m->noise[j] > 1) { clear += r > 192 ? 192 : r; used++; }
    }
    m->clear = used ? clear / used : 0; return true;
}
enum { ROUNDS = 3 };
// Returns 0 when there is more to do, 1 for a good packet, -1 for a lost one. At most ROUNDS + 1 checks, each passed by noise once in 16384; and the message's
// tones must have 5 times the power of the noise on average: noise alone: 4.3 once in 1000 (simulated), real packets: 5 or more down to -9 dB.
static int HOT fine_step(lora_pkt_t *o) {
    fine_mem_t *const m = FM; const int ns = fine_symbols(m->cr), nd = NDATA, s = m->step++;
    if (s < ns) { fine_values(&m->f, m->half + (s - nd) * 2 * L_N, s); return 0; }
    if (s == ns) { fine_metric(ns); return 0; }
    if (fine_round(ns, o) && m->clear >= 80 && fine_check(o, m->seed, m->slot)) return 1;
    return s - ns > ROUNDS ? -1 : 0;
}
