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
    uint32_t dc; int level;                                       // found here: the receiver's constant offset (sum of 10 samples), mean power of a sample
    int rot, shift, err, q;                                       // offset taken out in 1/8 bin and in whole bins, error of t in 1/16 chip (+: packet earlier), clearness 0 ... 256
} fine_t;
typedef struct {
    uint32_t half[11 * 2 * 64 + 2]; uint16_t p[NSYM][64], noise[NSYM]; uint8_t sh[NSYM], hard[NSYM], met[NSYM][64]; int16_t in[NSYM * 6 + 4], prior[NSYM * 6 + 4];
    fine_t f; lora_pkt_t last; int cr, seed, slot, step, tries, clear;      // the packet that error correction is working on
} fine_mem_t;
static fine_mem_t *FM;                                            // 11 KB

static void HOT fine_open(fine_t *f) {                            // constant offset and level, from every 16th sample
    enum { N = 512 }; uint32_t s = 0, q = 0, e = 0; const uint32_t *x = f->w[0];
    for (int k = 0; k < N; k++, x += 16) { const uint32_t y = x[k & 15] ^ 0x80200u, a = y & 0x3ffu, b = y >> 10 & 0x3ffu; s += a; q += b; e += (a - 512) * (a - 512) + (b - 512) * (b - 512); }
    const int32_t i = (int32_t)s - 512 * N, j = (int32_t)q - 512 * N; f->dc = C3_PAIR((s * 10 + N / 2) / N, (q * 10 + N / 2) / N); f->level = (int)(e / N) - (int)(((int64_t)i * i + (int64_t)j * j) / (N * N));
    f->rot = ((f->cfo + 1) & 15) >> 1; f->shift = (f->cfo - 2 * f->rot + 8) >> 4;
}
// Half-chip sums from time t on, I in the high half and Q in the low one: plain sums and differences of such words are right for both.
static void HOT fine_box(const fine_t *f, int32_t t, int n, uint32_t *out) {
    for (; t < 0 && n; n--, t += HALF) *out++ = 0;                // before the recording
    int i = t / 13, ph = t % 13; const uint32_t dc = f->dc; const int r = i >= f->from[1] - 5 && f->len[1] ? 1 : 0;
    const uint32_t *x = f->w[r] + (i - f->from[r]); int left = f->from[r] + f->len[r] - i;
    for (int k = 0; k < n; k++) {
        if (left < 10 || (r && x < f->w[1])) {                    // the gap between the recordings, or the end
            if (!r && f->len[1] && i >= f->from[1]) { fine_box(f, 13 * i + ph, n - k, out + k); return; }
            out[k] = 0;
        } else {
            uint32_t s = 0, q = 0, y;
#define ADD(j) y = x[j] ^ 0x80200u; s += y & 0x3ffu; q += y & 0xffc00u;
            ADD(0) ADD(1) ADD(2) ADD(3) ADD(4) ADD(5) ADD(6) ADD(7) ADD(8) ADD(9)
#undef ADD
            out[k] = C3_PAIR(s, q >> 10) - dc;
        }
        int d = 9; ph += 11; if (ph >= 13) { ph -= 13; d = 10; }   // 128 / 13 samples
        x += d; i += d; left -= d;
    }
}
static int F_share;                                               // of the energy in the strongest tone, 0 ... 256; noise alone: about 18 with 64 tones, 31 with 32
#define FIR(h) (2 * (h[1] + h[2]) + h[0] + h[3])                   // from half chips to chips; at full scale it just fits 16 bits
// One symbol: h = its half chips from one before its start on. Leaves the powers of all tones in p, scaled down by 1 << *sh, and returns the strongest one.
static int HOT fine_symbol(const uint32_t *h, bool up, int rot, uint16_t *p, uint8_t *sh) {
    const int N = L_N; const int16_t (*ref)[2] = N == 64 ? L_UP64[rot] : L_UP32[rot]; const uint8_t *rev = N == 64 ? L_REV64 : L_REV32; uint32_t e = 0; const int m = L_mirror ? -1 : 1;
    for (int k = 0; k < N; k++, h += 2) {
        const uint32_t y = FIR(h); const int32_t a = (int32_t)(y + 0x8000) >> 16, b = m * (int16_t)y, c = ref[k][0], s = up ? ref[k][1] : -ref[k][1]; const int r = rev[k];
        e += (uint32_t)(a * a + b * b) >> 8;
        L_re[r] = (a * c - b * s) >> 14; L_im[r] = (a * s + b * c) >> 14;
    }
    for (int i = 0; i < N; i += 4) {
        const int32_t ar = L_re[i] + L_re[i+1], ai = L_im[i] + L_im[i+1], br = L_re[i] - L_re[i+1], bi = L_im[i] - L_im[i+1];
        const int32_t cr = L_re[i+2] + L_re[i+3], ci = L_im[i+2] + L_im[i+3], dr = L_re[i+2] - L_re[i+3], di = L_im[i+2] - L_im[i+3];
        L_re[i] = ar + cr; L_im[i] = ai + ci; L_re[i+2] = ar - cr; L_im[i+2] = ai - ci;
        L_re[i+1] = br + di; L_im[i+1] = bi - dr; L_re[i+3] = br - di; L_im[i+3] = bi + dr;
    }
    int n4 = 4;
#define MUL(r, i, x, w) const int32_t r = (L_re[x] * w[0] - L_im[x] * w[1]) >> 12, i = (L_re[x] * w[1] + L_im[x] * w[0]) >> 12;
    for (; 4 * n4 <= N; n4 *= 4) for (int j = 0, st = 16 / n4; j < n4; j++) {      // two stages at once
        const int16_t *w1 = L_TW[j * st], *w2 = L_TW[2 * j * st], *w3 = L_TW[3 * j * st];
        for (int i = j; i < N; i += 4 * n4) {
            MUL(br, bi, i + n4, w2) MUL(cr, ci, i + 2 * n4, w1) MUL(dr, di, i + 3 * n4, w3)
            const int32_t s0 = L_re[i] + br, t0 = L_im[i] + bi, s1 = L_re[i] - br, t1 = L_im[i] - bi, u0 = cr + dr, v0 = ci + di, u1 = cr - dr, v1 = ci - di;
            L_re[i] = s0 + u0; L_im[i] = t0 + v0; L_re[i + 2 * n4] = s0 - u0; L_im[i + 2 * n4] = t0 - v0;
            L_re[i + n4] = s1 + v1; L_im[i + n4] = t1 - u1; L_re[i + 3 * n4] = s1 - v1; L_im[i + 3 * n4] = t1 + u1;
        }
    }
    if (n4 < N) for (int j = 0; j < 16; j++) { MUL(r, i, j + 16, L_TW[2 * j]) L_re[j + 16] = L_re[j] - r; L_im[j + 16] = L_im[j] - i; L_re[j] += r; L_im[j] += i; }
#undef MUL
    // the strongest tone cannot have more than N * e * 256 / 16 (Parseval): scale so that it stays below 65536
    int bits = 32 - __builtin_clz(e | 1) + L_SF + 4 - 16, sp = bits > 0 ? (bits + 1) / 2 : 0; uint32_t top = 0; int best = 0; *sh = 2 * sp;
    for (int k = 0; k < N; k++) { const int32_t x = L_re[k] >> sp, y = L_im[k] >> sp; uint32_t v = (uint32_t)(x * x + y * y); if (v > 65535) v = 65535; p[k] = v; if (v > top) { top = v; best = k; } }
    const int up2 = L_SF + 4 - 2 * sp; const uint32_t all = up2 >= 0 ? e << up2 : e >> -up2; F_share = (int)((top << 8) / (all | 1)); if (F_share > 256) F_share = 256;
    return best;
}
// Tone of two equal chirps from time t on, in 1/16 bin from where it is expected (`want`, whole bins). *q: how clear, 0 ... 256; noise alone: about 15 (SF6), 25 (SF5).
static int HOT fine_tone(const fine_t *f, int32_t t, bool up, int rot, int want, int *q) {
    static uint32_t h[4 * 64 + 2], sum[64]; static int32_t re[2][64], im[2][64]; static uint16_t p[64]; const int N = L_N; uint8_t sh; uint32_t all = 0;
    fine_box(f, t - 2 * HALF, 4 * N + 2, h); memset(sum, 0, sizeof sum);
    for (int s = 0; s < 2; s++) {
        (void)fine_symbol(h + 2 * N * s, up, rot, p, &sh);
        for (int k = 0; k < N; k++) { sum[k] += p[k]; all += p[k]; re[s][k] = L_re[k] >> sh / 2; im[s][k] = L_im[k] >> sh / 2; }
    }
    int b = 0, d = 0; for (int k = 0; k < N; k++) { const int e = (k - want + 2) & (N - 1); uint32_t v = sum[k]; if (e <= 4) v += v / 2; if (v > (uint32_t)d) { d = (int)v; b = k; } }      // most packets are in time
    *q = (int)(sum[b] * 128 / (all / 2 + 1)); int64_t num = 0, den = 1; const int u = (b + 1) & (N - 1); d = (b - 1) & (N - 1);
    for (int s = 0; s < 2; s++) {                                 // between the tones: Jacobsen's formula, times 1.56 as the filter weakens a chirp's ends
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
        int e = fine_tone(f, f->t, true, f->rot, f->shift + 1, &f->q) + 2 * f->rot + 16 * f->shift - f->cfo;
        if (f->q < (L_N == 64 ? 16 : 24)) e = 0;                  // hidden by a burst: trust the expected time
        f->t -= 16 * e; f->err += e; if (e < 32 && e > -32) break;      // else it was partly outside the window: measure again
    }
}
// Error of the frequency offset in 1/16 bin, from the two down-chirps before (they must be in the recording): their tone moves the other way.
static bool HOT fine_offset(const fine_t *f, int *e) {
    int q; const int want = (f->cfo + 8) >> 4; *e = (fine_tone(f, f->t - 9 * L_N * HALF / 2, false, 0, want, &q) + 16 * want - f->cfo) / 2;
    return q > 50 && f->q > 50 && *e > -24 && *e < 24;
}
static void HOT fine_values(const fine_t *f, const uint32_t *h, int j) {
    const int b = fine_symbol(h, true, f->rot, FM->p[j], &FM->sh[j]); FM->hard[j] = (uint8_t)((b - f->shift - 1) & (L_N - 1));
}
static int32_t fine_at(const fine_t *f, int j) { return f->t + (2 + j) * 2 * L_N * HALF - 2 * HALF; }
static int fine_symbols(int cr) { return (16 * cr + L_SF - 1) / L_SF; }
// Normal packets have the slot number in the CRC start value, SYNC packets do not. Noise passes once in 16384.
static bool fine_check(const lora_pkt_t *o, int seed, int slot) { return o->init == ((o->p[0] & 3) == 2 ? seed : (seed ^ (slot & 255))); }
// The symbols with the message bits, no error correction. The tones must also stand out clearly, which noise never does (6 sigma).
static bool HOT fine_quick(const fine_t *f, int seed, int slot, lora_pkt_t *o) {
    uint32_t h[2 * 64 + 2]; int share = 0; const int nd = NDATA;
    for (int j = 0; j < nd; j++) { fine_box(f, fine_at(f, j), 2 * L_N + 2, h); fine_values(f, h, j); share += F_share; }
    lora_bits(FM->hard, nd, o); return share >= nd * (L_N == 64 ? 28 : 44) && fine_check(o, seed, slot);
}
// Error correction, in small steps so that it can run while the next packet is recorded. First the half chips of the other symbols are kept, as the
// recording is overwritten soon. Then: what the code words say about their bits goes back into the symbols, where it rules out values, and so on.
static void HOT fine_keep(const fine_t *f, int cr, int seed, int slot) {
    const int nd = NDATA; fine_mem_t *const m = FM; fine_box(f, fine_at(f, nd), (fine_symbols(cr) - nd) * 2 * L_N + 2, m->half);
    m->f = *f; m->cr = cr; m->seed = seed; m->slot = slot; m->step = nd; m->tries = m->clear = 0; memset(m->last.p, 0, 8);
}
static C3TAB const uint8_t F_CW[8] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17};      // the other 8 of the 16 code words are these inverted
static void HOT fine_metric(int ns) {                             // log-likelihood of every value of every symbol
    fine_mem_t *const m = FM; const int N = L_N; uint32_t mean = 0, n2 = 0, amp = 0; int clean = 0, used = 0; uint16_t top[NSYM]; uint8_t base = 32; memset(m->prior, 0, sizeof m->prior);
    for (int j = 0; j < ns; j++) {
        uint32_t s = 0, t = 0; for (int k = 0; k < N; k++) { const uint32_t v = m->p[j][k]; s += v; if (v > t) t = v; }
        top[j] = (uint16_t)t; m->noise[j] = (uint16_t)((s - t) / (uint32_t)(N - 1) + 1); if (s && m->sh[j] < base) base = m->sh[j]; if (!s) top[j] = 0;
    }
#define ABS(v, j) ((uint32_t)(v) << (m->sh[j] - base > 14 ? 14 : m->sh[j] - base))
    for (int j = 0; j < ns; j++) if (top[j]) { mean += ABS(m->noise[j], j) / 32; used++; }
    for (int j = 0; j < ns; j++) if (top[j] && ABS(m->noise[j], j) / 32 <= mean * 3 / 2 / (uint32_t)used + 1) { n2 += ABS(m->noise[j], j) / 32; amp += ABS(top[j], j) / 32; clean++; }
    const float n = ((float)n2 + .5f) / (float)(clean ? clean : 1); float a = (float)amp / (float)(clean ? clean : 1) - n; if (a < n) a = n;
    for (int j = 0; j < ns; j++) {                                // ln I0(sqrt(t)), t = 4 * amplitude^2 * power / noise^2; a symbol with a burst of interference counts by its own noise
        if (!top[j]) { memset(m->met[j], 0, 64); continue; }
        const float own = (float)ABS(m->noise[j], j) / 32; float z = own > 1.5f * n ? own : n; if (z < a / 8) z = a / 8;
        z = 4 * a / (z * z) * (float)ABS(2048, j); const uint32_t w = z > 4e9f ? 4000000000u : (uint32_t)z;
        for (int k = 0; k < N; k++) { const unsigned v = (unsigned)(k - m->f.shift - 1) & (unsigned)(N - 1); const uint32_t t = (uint32_t)(((uint64_t)m->p[j][k] * w) >> 16); m->met[j][v ^ v >> 1] = L_LN[t > 255 ? 255 : t]; }
    }
#undef ABS
}
static bool HOT fine_round(int ns, lora_pkt_t *o) {
    fine_mem_t *const m = FM; const int N = L_N, sf = L_SF, planes = m->cr, total = 16 * planes, tail = ns * sf - total; int16_t *const in = m->in, *const prior = m->prior;
    for (int j = 0; j < ns; j++) {                                // symbols -> bits
        const int16_t *const pr = prior + j * sf; int a[64], n = N; a[0] = 0;
        for (int b = 0; b < sf; b++) for (int k = 0; k < 1 << b; k++) a[k + (1 << b)] = a[k] + pr[b];
        for (int k = 0; k < N; k++) a[k] += m->met[j][k];
        for (int b = sf - 1; b >= 0; b--) {                       // halve the list each time, keeping the better of two
            n >>= 1; int m0 = -99999, m1 = m0; for (int k = 0; k < n; k++) { const int x = a[k], y = a[k + n]; if (x > m0) m0 = x; if (y > m1) m1 = y; a[k] = x > y ? x : y; }
            in[j * sf + b] = (int16_t)(m1 - m0 - pr[b]);
        }
    }
    int16_t again[4], once[4]; for (int i = 0; i < tail; i++) { once[i] = in[1 + i]; again[i] = in[total + i]; in[1 + i] = (int16_t)(once[i] + again[i]); }      // the last symbol repeats the first bits
    uint16_t pl[8] = {0};
    for (int k = 0; k < 16; k++) {                                // code words of 4 message bits
        int s[8], best = -1; unsigned word = 0;
        for (int c = 0; c < 8; c++) { int v = 0; for (int i = 0; i < planes; i++) v += F_CW[c] >> i & 1 ? in[16 * i + k] : -in[16 * i + k]; s[c] = v; if (v > best) { best = v; word = F_CW[c]; } if (-v > best) { best = -v; word = F_CW[c] ^ 255u; } }
        for (int i = 0; i < planes; i++) {
            int m1 = -99999, m0 = m1; for (int c = 0; c < 8; c++) { const int v = F_CW[c] >> i & 1 ? s[c] : -s[c]; if (v > m1) m1 = v; if (-v > m0) m0 = -v; }
            prior[16 * i + k] = (int16_t)(((m1 - m0) / 2 - in[16 * i + k]) * 21 >> 5);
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
