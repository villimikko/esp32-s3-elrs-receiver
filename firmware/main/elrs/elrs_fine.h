// SPDX-License-Identifier: GPL-3.0-or-later
// Second part of the LoRa decoder: exact time from the reference chirps, then all data symbols with a reference made for this packet.
// An up-chirp that starts late looks like one with a frequency offset. The energy says little about the time (it is nearly flat), but the
// frequency difference of the two crystals hardly changes: with it known, the tone of the reference chirps gives the time to a tenth of a chip.
// Then both parts of a chirp (before and after its jump) can be added with the right phase instead of as powers.
#pragma once
#ifdef ESP_PLATFORM         // code in fast memory: from flash it took about three times as long
#include "esp_attr.h"
#define FINE_HOT __attribute__((noinline)) IRAM_ATTR
#define FINE_DATA DRAM_ATTR
#else
#define FINE_HOT
#define FINE_DATA
#endif
#pragma GCC push_options
#ifdef FINE_FAST
#pragma GCC optimize("O2")       // the loops that matter are in s3_fine.S; small code misses the flash cache less often
#else
#pragma GCC optimize("O3")
#endif
typedef struct { float cfo, dt; int n, trials; float e[3]; } fine_track_t;      // offset in bins (812.5 kHz >> sf) at the present rate; packets it was learned from
typedef struct { int16_t *ref, *buf; int32_t *pw; const uint16_t *rv; void (*fft)(int16_t *, int); void (*mul)(const int16_t *, const int16_t *, int16_t *, int, int); int16_t *sp; } fine_mem_t;      // sp: strength of every value in every data symbol, (1 << sf) per symbol, for fine_again; NULL: not kept
typedef struct { float t, kappa, late, slip, energy, clear; int nsym; uint8_t p[16], q2[26]; float marg[26]; uint8_t w[16], ps[26]; bool kept; } fine_out_t;      // w: strongest tone per symbol, from the quick look
#ifndef FINE_COS
static int16_t fine_cos_mem[256];
#define FINE_COS fine_cos_mem
#endif
static int16_t *const fine_cos = FINE_COS; static bool fine_cos_ok;
#ifndef FINE_SETS
#define FINE_SETS 4              // reference chirps: 2 are enough for SF5 and SF6
#endif
                             // quarter turn is enough, a full turn is simpler
static FINE_HOT void fine_ref(int16_t *r, int sf, float late, float cfo, bool down) {      // conjugate up-chirp (or down-chirp), sample 0 is `late` chips after the symbol's start
    if (!fine_cos_ok) { fine_cos_ok = true; for (int k = 0; k < 256; k++) fine_cos[k] = (int16_t)lrintf(16383 * cosf(6.2831853f * k / 256)); }
    const int M = 1 << sf, N = 2 * M; const float S = 4294967296.0f;       // phase in turns: u*u/2M - u/2 + cfo*u/M, u = n/2 + late
    if (down) cfo = -cfo;
    const float a = 1.f / (2 * M), p0 = late * late * a - late * .5f + cfo * late / M, d0 = .25f * a + late * a - .25f + cfo * .5f / M;
    uint32_t ph = (uint32_t)(int64_t)(p0 * S), d = (uint32_t)(int64_t)(d0 * S); const uint32_t dd = (uint32_t)(int64_t)(.5f * a * S);
    for (int n = 0; n < N; n++, ph += d, d += dd) { const uint32_t x = ph + (1u << 23); r[2*n] = fine_cos[x >> 24]; const int y = fine_cos[((x >> 24) + 192) & 255]; r[2*n+1] = (int16_t)(down ? y : -y); }
}
#ifdef FINE_FAST
#define FINE_STEP 53
#else
#define FINE_STEP 13
#endif
static FINE_HOT int fine_level(const int16_t *q, int ny) {
    int sum = 0, n = 0; for (int k = 0; k < 2 * ny; k += FINE_STEP, n++) { const int a = q[k] < 0 ? -q[k] : q[k]; sum += a > 8000 ? 8000 : a; }
    const int top = 6 * (sum / (n + 1)) + 1; int sh = 14; while (sh > 2 && top << (15 - sh) < 22000) sh--;
    return sh;
}
#ifdef FINE_FAST
// SF5, SF6 with the vector kernels in s3_fine.S. The data symbols are mixed one bin lower, so a tone is the transmitted value itself, and its position in the
// FFT's bit-reversed output holds the bits of the value in reverse order: the search and the soft bits need no lookup.
#ifdef FINE_HOST
static int fine_scan(const int16_t *x, int n8, int shift, int16_t *w, const int16_t *rot) {      // the same results as s3_fine.S
    int best = 0;
    for (int p = 0; p < 8 * n8; p++, x += 4) { int64_t e;
        if (rot) { const int16_t c = (int16_t)((x[2] * rot[0] - x[3] * rot[1]) >> 14), d = (int16_t)((x[2] * rot[1] + x[3] * rot[0]) >> 14); int a = x[0] + c, b = x[1] + d;
            a = a > 32767 ? 32767 : a < -32768 ? -32768 : a; b = b > 32767 ? 32767 : b < -32768 ? -32768 : b; e = (int64_t)a * a + (int64_t)b * b; }
        else e = (int64_t)x[0] * x[0] + (int64_t)x[1] * x[1] + (int64_t)x[2] * x[2] + (int64_t)x[3] * x[3];
        e >>= shift; w[64 + p] = (int16_t)(e > 32767 ? 32767 : e); }
    int lane[8] = {0}; for (int p = 0; p < 8 * n8; p++) if (w[64 + p] > lane[p & 7] >> 16) lane[p & 7] = w[64 + p] << 16 | p;
    for (int l = 0; l < 8; l++) if (lane[l] > best) best = lane[l];
    return best;
}
static int fine_maxima(const int16_t *pw, int sf, int16_t *o) {
    int sum = 0; memset(o, 0, 32); const int M = 1 << sf;
    for (int p = 0; p < M; p++) { int z = 0; for (int b = 0; b < sf; b++) z |= (p >> b & 1) << (sf - 1 - b);
        const int g = z ^ (z >> 1), v = pw[p]; sum += v; const int c = (g & 1) << 1 | (sf == 6 ? g >> 1 & 1 : 0);
        if (v > o[c]) o[c] = o[c + 4] = (int16_t)v; if (sf == 5 && v > o[c + 1]) o[c + 1] = o[c + 5] = (int16_t)v;
        for (int k = 0; k < 4; k++) { int16_t *const q = o + 8 + 2 * k + !(g >> (sf - 4 + k) & 1); if (v > *q) *q = (int16_t)v; } }
    return sum;
}
#else
int fine_scan(const int16_t *x, int n8, int shift, int16_t *work, const int16_t *rot);
int fine_maxima(const int16_t *pw, int sf, int16_t *out);
#endif
static int fine_ps;             // shift of the powers, from the reference chirps
static float fine_turn, fine_time = -1e9f;    // phase between the two parts (turns, for sample 0) and time of the last quick look
static inline int fine_peak(const int16_t *x, int M, int16_t *work, const int16_t *rot) {
    int r = fine_scan(x, M / 8, fine_ps, work, rot);
    if (r >> 16 == 32767) { fine_ps += 2; r = fine_scan(x, M / 8, fine_ps, work, rot); }
    else if (r >> 16 < 512 && fine_ps > 2) { fine_ps -= 3; r = fine_scan(x, M / 8, fine_ps, work, rot); }
    return r;
}
static inline int fine_value(int p, int sf) { int z = 0; for (int b = 0; b < sf; b++, p >>= 1) z = z << 1 | (p & 1); return z; }
static inline float fine_root(int p) { union { float f; uint32_t u; } a, b; a.f = (float)p + .01f; b.u = 0x5f375a86u - (a.u >> 1); return a.f * b.f * (1.5f - .5f * a.f * b.f * b.f); }      // to 0.2 %
#endif
// Tone of the reference chirps at window start t, relative to where it should be; within +-w bins. SF5/6: the two fixed up-chirps.
// SF7/8: what was recorded of the two sync chirps and the two down-chirps after them (their tone moves the other way).
static FINE_HOT float fine_tone(const fine_mem_t *m, const int16_t *q, int ny, int t, int sf, int sh, int w, float late, float cfo, int which) {      // which: 1 up-chirps, 2 down-chirps, 3 both
    enum { W = 38 }; const int N = 2 << sf, n = FINE_SETS == 2 || sf < 7 || which == 1 ? 2 : 4; int16_t c[FINE_SETS][2 * (2 * W + 3)]; bool have[FINE_SETS]; int32_t pw[2 * W + 3] = {0}, best = -1; int bk = 0;
    if (w > W) w = W;
    for (int s = which == 2 ? 2 : 0; s < n; s++) {
        const bool down = s >= 2; const int a = t + (sf < 7 ? s * N : -17 * N / 4 + s * N), v = sf < 7 ? 1 : down ? 0 : 8 + 8 * s; have[s] = a >= 0 && a + N <= ny;
        if (s == 0 || s == 2) fine_ref(m->ref, sf, late, cfo, down);
        if (!have[s]) continue;
        m->mul(q + 2 * a, m->ref, m->buf, N / 4, sh); m->fft(m->buf, N);
        for (int k = -w - 1; k <= w + 1; k++) { const int i = (down ? -k : v + k) & (N - 1);       // the part before the jump, not folded
            const int16_t *x = m->buf + (i >= N / 2 ? m->rv[2 * (i - N / 2) + 1] : m->rv[2 * i]); int16_t *y = c[s] + 2 * (k + w + 1); y[0] = x[0]; y[1] = x[1]; pw[k+w+1] += (x[0] * x[0] + x[1] * x[1]) >> 2; }
    }
    for (int k = 1; k <= 2 * w + 1; k++) if (pw[k] > best) { best = pw[k]; bk = k; }
#ifdef FINE_FAST
    { int n1 = 0; for (int s = 0; s < n; s++) n1 += have[s]; fine_ps = 32 - __builtin_clz((unsigned)(best / (n1 > 1 ? 2 : 1) | 1)) + 2 - 13; if (fine_ps < 0) fine_ps = 0; }
#endif
    float num = 0, den = 1;                                  // between the bins (Jacobsen's formula)
    for (int s = which == 2 ? 2 : 0; s < n; s++) if (have[s]) {
        const int16_t *x = c[s] + 2 * bk; const float dr = x[-2] - x[2], di = x[-1] - x[3], er = 2 * x[0] - x[-2] - x[2], ei = 2 * x[1] - x[-1] - x[3]; num += dr * er + di * ei; den += er * er + ei * ei; }
    const float d = num / den; return bk - w - 1 + (d > .6f ? .6f : d < -.6f ? -.6f : d);
}
static FINE_DATA const uint8_t fine_cw[16] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17, 0xe8, 0x39, 0x9a, 0x4b, 0x5c, 0x8d, 0x2e, 0xff};
#ifndef FINE_LOOK
#define FINE_LOOK 12
#endif
static int fine_flags = 11;       // tests: 1 add both parts in phase, 2 second look at the reference chirps
// Message bytes from the tones of the quick look, all moved by `shift`.
static FINE_HOT void fine_words(fine_out_t *o, int sf, int nb, int shift) {
    const int M = 1 << sf, bits = 8 * nb, nib = 2 * nb; uint32_t pl[4] = {0};
    for (int j = 0, i = 0; i < bits && j < o->nsym; j++) { const int z = (o->w[j] + shift - 1) & (M - 1), g = z ^ (z >> 1); for (int b = 0; b < sf && i < bits; b++, i++) pl[i / nib] |= (uint32_t)(g >> b & 1) << (i % nib); }
    uint8_t wh = 255;
    for (int j = 0; j < nb; j++) { int v = 0; for (int b = 0; b < 4; b++) v |= (int)(pl[b] >> (2 * j) & 1) << b | (int)(pl[b] >> (2 * j + 1) & 1) << (4 + b);
        o->p[j] = (uint8_t)(v ^ wh); wh = (uint8_t)(wh << 1 | (((wh >> 7) ^ (wh >> 5) ^ (wh >> 4) ^ (wh >> 3)) & 1)); }
}
// A strong packet needs only the symbols with the message bits (11 of 22 at 250 Hz) and no error correction. The caller checks the CRC.
static FINE_HOT void fine_quick(const fine_mem_t *m, const int16_t *q, int ny, int sf, int nb, int s0, float late, int sh, fine_out_t *o) {
    const int M = 1 << sf, N = 2 * M, bits = 8 * nb; float cx = 0, cy = 0, all = 1; o->nsym = 0; o->energy = 0;
    for (int j = 0; j * sf < bits; j++) {
        const int a = s0 + (2 + j) * N; if (a < 0 || a + N - ny > N / 4) break;
        m->mul(q + 2 * a, m->ref, m->buf, N / 4, sh); m->fft(m->buf, N); o->nsym++; uint32_t sum = 0;
#ifdef FINE_FAST
        if (sf < 7) { int16_t mx[16] __attribute__((aligned(16)));
            const int r = fine_peak(m->buf, M, (int16_t *)(void *)m->pw, 0), p = r & 255; const int16_t *x = m->buf + 4 * p, *y = x + 2;
            cx += (float)(x[0] * y[0] + x[1] * y[1]); cy += (float)(x[1] * y[0] - x[0] * y[1]); o->w[j] = (uint8_t)(fine_value(p, sf) + 1); o->energy += (float)(r >> 16 << fine_ps);
            all += (float)fine_maxima((int16_t *)(void *)m->pw + 64, sf, mx) * (float)(1 << fine_ps); continue; }
#endif
        const uint16_t *v = m->rv; int32_t top = -1; int tk = 0;
        for (int k = 0; k < M; k++, v += 2) { const int16_t *x = m->buf + v[0], *y = m->buf + v[1]; const int32_t p = ((x[0] * x[0] + x[1] * x[1]) >> 1) + ((y[0] * y[0] + y[1] * y[1]) >> 1); sum += (uint32_t)p >> 8; if (p > top) { top = p; tk = k; } }
        { const int16_t *x = m->buf + m->rv[2 * tk], *y = m->buf + m->rv[2 * tk + 1]; cx += (float)(x[0] * y[0] + x[1] * y[1]); cy += (float)(x[1] * y[0] - x[0] * y[1]); }
        o->w[j] = (uint8_t)tk; o->energy += (float)top; all += (float)sum * 256;
    }
    fine_words(o, sf, nb, 0); o->clear = o->energy * (float)M / all;
    const float x = atan2f(cy, cx) - 6.2831853f * late; o->slip = (x - 6.2831853f * rintf(x / 6.2831853f)) * (1 / 6.2831853f); o->late = late;
#ifdef FINE_FAST
    fine_turn = o->slip + late - .5f * s0;      // the part's phase belongs to the first sample used, not to the estimated time
#endif
}
// The three least certain half-bytes, least certain first; try n (1..7) swaps some of them for their runner-up.
static FINE_HOT void fine_try(const fine_out_t *o, int nib, int n, uint8_t *p) {
    int w[3] = {-1, -1, -1};
    for (int i = 0; i < 3; i++) for (int k = 0; k < nib; k++) if (k != w[0] && k != w[1] && (w[i] < 0 || o->marg[k] < o->marg[w[i]])) w[i] = k;
    memcpy(p, o->p, (size_t)nib / 2);
    for (int i = 0; i < 3; i++) if (n >> i & 1) p[w[i] / 2] ^= (uint8_t)(o->q2[w[i]] << (w[i] & 1 ? 4 : 0));
}
#ifdef FINE_FAST
// All data symbols, both parts of a chirp added in phase, soft bits, error correction.
static FINE_HOT void fine_full(const fine_mem_t *m, const int16_t *q, int ny, int sf, int cr, int nib, int ns, int s0, float late, int sh, float T, fine_out_t *o) {
    const int M = 1 << sf, N = 2 * M, total = cr * nib; int16_t *const work = (int16_t *)(void *)m->pw; float cx = 0, cy = 0, turn;
    if (fine_flags & 256 && fabsf(T - fine_time) < 1.5f) { const float x = fine_turn + .5f * s0 - .25f * (T - fine_time); /* last part: from simulation */ turn = 6.2831853f * (x - rintf(x)); }       // measured by the quick look
    else {
        for (int j = 0; j < FINE_LOOK && j < ns; j++) {
            const int a = s0 + (2 + j) * N; if (a < 0 || a + N > ny) break;
            m->mul(q + 2 * a, m->ref, m->buf, N / 4, sh); m->fft(m->buf, N);
            const int16_t *x = m->buf + 4 * (fine_peak(m->buf, M, work, 0) & 255), *y = x + 2; cx += (float)(x[0] * y[0] + x[1] * y[1]); cy += (float)(x[1] * y[0] - x[0] * y[1]);
        }
        turn = cx || cy ? atan2f(cy, cx) : 6.2831853f * late;
    }
    const int16_t rot[2] __attribute__((aligned(4))) = {(int16_t)lrintf(16384 * cosf(turn) * .9999f), (int16_t)lrintf(16384 * sinf(turn) * .9999f)};
    float soft[208]; memset(soft, 0, sizeof soft); int used = 0; int16_t mx[16] __attribute__((aligned(16))); cx = cy = 0;
    for (int j = 0, first = 0; j < ns; j++, first += sf) {
        const int a = s0 + (2 + j) * N; if (a < 0 || a + N - ny > N / 4) break;
        m->mul(q + 2 * a, m->ref, m->buf, N / 4, sh); m->fft(m->buf, N); used++;
        const int p = fine_peak(m->buf, M, work, rot) & 255; const int16_t *x = m->buf + 4 * p, *y = x + 2;
        const float r = (float)((y[0] * rot[0] - y[1] * rot[1]) >> 14), i = (float)((y[0] * rot[1] + y[1] * rot[0]) >> 14); cx += x[0] * r + x[1] * i; cy += x[1] * r - x[0] * i;
        if (m->sp) { memcpy(m->sp + (j << sf), work + 64, (size_t)M * 2); o->ps[j] = (uint8_t)fine_ps; }
        const float s = 1.0f / fine_root(fine_maxima(work + 64, sf, mx) + 1); const int16_t *const h = mx;
#define FINE_MAX(a, b) ((a) > (b) ? (a) : (b))
        for (int b = 0; b < sf; b++) {
            const int k = b - (sf - 4), m1 = k >= 0 ? h[8 + 2 * k] : b ? FINE_MAX(h[1], h[3]) : FINE_MAX(h[2], h[3]), m0 = k >= 0 ? h[9 + 2 * k] : b ? FINE_MAX(h[0], h[2]) : FINE_MAX(h[0], h[1]);
            int at = first + b; if (at >= total) at -= total - 1;
            soft[at] += (fine_root(m1) - fine_root(m0)) * s; }
    }
    uint8_t wh = 255; memset(o->p, 0, sizeof o->p);
    for (int k = 0; k < nib; k++) {      // codeword 15 - c is the opposite of c: eight sums give all sixteen
        float best = -1e9f, sec = -1e9f; int bc = 0, b2 = 0;
        for (int c = 0; c < 8; c++) { float a = 0; for (int i = 0; i < cr; i++) { const float v = soft[i * nib + k]; if (fine_cw[c] >> i & 1) a += v; else a -= v; }
            const int d = a < 0 ? 15 - c : c; const float e = fabsf(a), f = -e;
            if (e > best) { sec = best; b2 = bc; best = e; bc = d; } else if (e > sec) { sec = e; b2 = d; } if (f > sec) { sec = f; b2 = 15 - d; } }
        o->p[k / 2] |= (uint8_t)(bc << (k & 1 ? 4 : 0)); o->q2[k] = (uint8_t)(bc ^ b2); o->marg[k] = best - sec; }
    for (int j = 0; j < nib / 2; j++) { o->p[j] ^= wh; wh = (uint8_t)(wh << 1 | (((wh >> 7) ^ (wh >> 5) ^ (wh >> 4) ^ (wh >> 3)) & 1)); }
    { float x = atan2f(cy, cx) + turn - 6.2831853f * late; o->slip = (x - 6.2831853f * rintf(x / 6.2831853f)) * (1 / 6.2831853f); } o->t = T; o->late = late; o->nsym = used;
}
#endif
// t: expected start of the first symbol after the SFD, w: how far off it may be (samples).
static FINE_HOT bool fine_decode(const fine_mem_t *m, const int16_t *q, int ny, int sf, int cr, int nb, int t, int w, float cfo, fine_out_t *o) {      // flags 256: right after a quick look with the same t and w
    const int M = 1 << sf, N = 2 * M, nib = 2 * nb, total = cr * nib, bits = total, ns = sf < 7 ? (bits + sf - 1) / sf : 8 + (bits - 8 * (sf - 2) + sf - 1) / sf;
    const int sh = fine_level(q, ny); float T = t;
    if (fine_flags & 4) { const float u = fine_tone(m, q, ny, t, sf, sh, w / 2 + 1, 0, cfo, 1);      // learning. SF5/6: t comes from the energy; else both directions tell
        o->kappa = sf < 7 ? u : .5f * (u - fine_tone(m, q, ny, t, sf, sh, w / 2 + 1, 0, cfo, 2)); return false; }
    if (fine_flags & 128) o->kappa = 0;      // the reference chirps are lost: trust the predicted time
#ifdef FINE_FAST
    else if (fine_flags & 256 && sf < 7) { T = fine_time; const int s = (int)lrintf(T); if (fine_flags & 2) T -= 2 * fine_tone(m, q, ny, s, sf, sh, 3, .5f * (s - T), cfo, 3); }
#endif
    else for (int pass = 0; pass < (fine_flags & 2 && !(fine_flags & 32) ? 2 : 1); pass++) {
        const int s = (int)lrintf(T);
        if (pass && sf >= 7 && fine_flags & 16) {       // up- and down-chirps apart: they also tell how far the frequency is off this time
            const float u = fine_tone(m, q, ny, s, sf, sh, 3, .5f * (s - T), cfo, 1), d = fine_tone(m, q, ny, s, sf, sh, 3, .5f * (s - T), cfo, 2); T -= u + d; cfo += .5f * (u - d); o->slip = .5f * (u - d); break; }
        const float k = fine_tone(m, q, ny, s, sf, sh, pass ? 3 : w / 2 + 1, .5f * (s - T), cfo, 3);
        if (!pass) o->kappa = k;
        T -= 2 * k;
    }
    const int s0 = (int)ceilf(T); const float late = .5f * (s0 - T); o->kept = false;
#ifdef FINE_FAST
    fine_ref(m->ref, sf, late, sf < 7 ? cfo + 1 : cfo, false);
    if (fine_flags & 32) fine_time = T;
#else
    fine_ref(m->ref, sf, late, cfo, false);
#endif
    if (fine_flags & 32) { fine_quick(m, q, ny, sf, nb, s0, late, sh, o); o->t = T; return true; }
    // The phase between the two parts of a chirp follows from the time to a small part of a chip: too fine to know beforehand. Measure it on the first data symbols.
#ifdef FINE_FAST
    if (sf < 7) { fine_full(m, q, ny, sf, cr, nib, ns, s0, late, sh, T, o); return o->nsym == ns; }
#endif
    float cx = 0, cy = 0;
    if (fine_flags & 8) for (int j = 0; j < FINE_LOOK && j < ns; j++) {
        const int a = s0 + ((sf < 7 ? 2 : 0) + j) * N; if (a < 0 || a + N > ny) break;
        m->mul(q + 2 * a, m->ref, m->buf, N / 4, sh); m->fft(m->buf, N);
        const uint16_t *v = m->rv; int32_t top = -1; const int16_t *bx = m->buf, *by = bx;
        for (int k = 0; k < M; k++, v += 2) { const int16_t *x = m->buf + v[0], *y = m->buf + v[1]; const int32_t p = ((x[0] * x[0] + x[1] * x[1]) >> 1) + ((y[0] * y[0] + y[1] * y[1]) >> 1); if (p > top) { top = p; bx = x; by = y; } }
        cx += (float)(bx[0] * by[0] + bx[1] * by[1]); cy += (float)(bx[1] * by[0] - bx[0] * by[1]);
    }
    const float turn = cx || cy ? atan2f(cy, cx) : 6.2831853f * late;
    const int cr_ = (int)lrintf(256 * cosf(turn)), ci = (int)lrintf(256 * sinf(turn));
    float soft[8][26]; memset(soft, 0, sizeof soft); int used = 0; cx = 1; cy = 0;
    for (int j = 0, first = 0; j < ns; j++) {
        const int a = s0 + ((sf < 7 ? 2 : 0) + j) * N; if (a < 0 || a + N > ny) { if (a + N - ny > N / 4 || a < 0) break; }
        m->mul(q + 2 * a, m->ref, m->buf, N / 4, sh); m->fft(m->buf, N); used++;
        const uint16_t *v = m->rv; int32_t *pw = m->pw, top = -1; int tk = 0; int16_t mag[1 << sf];
        for (int k = 0; k < M; k++, v += 2) { const int16_t *x = m->buf + v[0], *y = m->buf + v[1];
            if (fine_flags & 1) { const int32_t r = x[0] + ((y[0] * cr_ - y[1] * ci) >> 8), i = x[1] + ((y[0] * ci + y[1] * cr_) >> 8); pw[k] = (int32_t)(((uint32_t)(r * r) >> 1) + ((uint32_t)(i * i) >> 1)); const int p = r < 0 ? -r : r, q_ = i < 0 ? -i : i, l = p > q_ ? p + (3 * q_ >> 3) : q_ + (3 * p >> 3); mag[k] = (int16_t)(l > 32767 ? 32767 : l); }
            else pw[k] = ((x[0] * x[0] + x[1] * x[1]) >> 1) + ((y[0] * y[0] + y[1] * y[1]) >> 1);
            if (pw[k] > top) { top = pw[k]; tk = k; } }
        { const int16_t *x = m->buf + m->rv[2 * tk], *y = m->buf + m->rv[2 * tk + 1]; const float r = y[0] * cr_ - y[1] * ci, i = y[0] * ci + y[1] * cr_; cx += x[0] * r + x[1] * i; cy += x[1] * r - x[0] * i; }     // phase between the two parts
        const int wd = sf >= 7 && j < 8 ? sf - 2 : sf, L = 1 << wd; int32_t *const u = (int32_t *)(void *)m->buf; float sum = 0;
        for (int g = 0; g < L; g++) { int z = wd < sf ? g << 2 | (__builtin_popcount((unsigned)g) & 1) << 1 : g; z ^= z >> 1; z ^= z >> 2; z ^= z >> 4; u[g] = pw[(z + 1) & (M - 1)]; sum += (float)u[g]; if (m->sp) m->sp[(j << sf) + g] = mag[(z + 1) & (M - 1)]; }
        const float s = 1.0f / sqrtf(sum + 1);
        for (int b = 0, len = L; b < wd; b++, len >>= 1) { int32_t m0 = 0, m1 = 0;
            for (int k = 0; k < len; k += 2) { const int32_t x = u[k], y = u[k+1]; if (x > m0) m0 = x; if (y > m1) m1 = y; u[k/2] = x > y ? x : y; }
            int i = first + b; if (i >= total) i -= total - 1;
            soft[i / nib][i % nib] += (sqrtf((float)m1) - sqrtf((float)m0)) * s; }
        first += wd;
    }
    uint8_t wh = 255; memset(o->p, 0, sizeof o->p);
    for (int k = 0; k < nib; k++) { float best = -1e9f, sec = -1e9f; int bc = 0, b2 = 0;
        for (int c = 0; c < 16; c++) { float a = 0; for (int i = 0; i < cr; i++) a += fine_cw[c] >> i & 1 ? soft[i][k] : -soft[i][k]; if (a > best) { sec = best; b2 = bc; best = a; bc = c; } else if (a > sec) { sec = a; b2 = c; } }
        o->p[k / 2] |= (uint8_t)(bc << (k & 1 ? 4 : 0)); o->q2[k] = (uint8_t)(bc ^ b2); o->marg[k] = best - sec; }
    for (int j = 0; j < nb; j++) { o->p[j] ^= wh; wh = (uint8_t)(wh << 1 | (((wh >> 7) ^ (wh >> 5) ^ (wh >> 4) ^ (wh >> 3)) & 1)); }
    { float x = atan2f(cy, cx) + turn - 6.2831853f * late; o->slip = (x - 6.2831853f * rintf(x / 6.2831853f)) * (1 / 6.2831853f); } o->t = T; o->late = late; o->nsym = used; return used == ns;
}
#ifdef FINE_FAST
// The vector code keeps powers in the order of the FFT's output: make them strengths in the order of the symbols' values. Only when needed.
static FINE_HOT void fine_strengths(const fine_mem_t *m, int sf, fine_out_t *o) {
    if (o->kept || sf > 6) return;
    const int M = 1 << sf; uint8_t at[64]; int16_t t[64]; o->kept = true;
    for (int p = 0; p < M; p++) { const int z = fine_value(p, sf); at[p] = (uint8_t)(z ^ (z >> 1)); }
    for (int j = 0; j < o->nsym; j++) { int16_t *const s = m->sp + (j << sf); const float f = .5f * sqrtf((float)(1 << o->ps[j])); memcpy(t, s, (size_t)M * 2); for (int p = 0; p < M; p++) s[at[p]] = (int16_t)(f * fine_root(t[p])); }
}
#else
#define fine_strengths(m, sf, o) ((void)0)
#endif
// Once more from the kept strengths: what the 16 candidates of every half-byte say about their bits goes back into the symbols, where it rules out
// values, and so on. A symbol whose strongest value is noise is put right by the 5 other half-bytes that share it. No new transforms.
// Half the packets that fail before succeed after 3 rounds. The result replaces p, q2 and marg; the caller checks the CRC once.
static FINE_HOT void fine_again(const fine_mem_t *m, int sf, int cr, int nb, int rounds, fine_out_t *o) {
    const int nib = 2 * nb, total = cr * nib, ns = o->nsym; int32_t tops = 0, sum = 0, cnt = 0;
    for (int j = 0; j < ns; j++) { const int16_t *s = m->sp + (j << sf); const int L = 1 << (sf >= 7 && j < 8 ? sf - 2 : sf); int t = 0; for (int g = 0; g < L; g++) { sum += s[g]; if (s[g] > t) t = s[g]; } tops += t; sum -= t; cnt += L - 1; }
    if (!ns || !cnt) return;
    // amplitude a over noise n (one direction): the log-likelihood of a value grows by a/n^2 per unit of strength. In 1/16.
    const float n = (float)sum / (float)cnt * .798f + 1, a0 = (float)tops / (float)ns, a = a0 * a0 > 3 * n * n ? sqrtf(a0 * a0 - n * n) : 1.4f * n;
    const int gain = (int)lrintf(16 * 256 * a / (n * n)); int16_t in[8][26], pr[8][26]; memset(pr, 0, sizeof pr); memset(in, 0, sizeof in);
    int32_t *const u = (int32_t *)(void *)m->buf; uint8_t nibs[26];
    for (int round = 0; round <= rounds; round++) {
        for (int j = 0, first = 0; j < ns; j++) {
            const int wd = sf >= 7 && j < 8 ? sf - 2 : sf, L = 1 << wd; const int16_t *s = m->sp + (j << sf); int at[8], add[8];
            for (int b = 0; b < wd; b++) { int i = first + b; if (i >= total) i -= total - 1; at[b] = i; add[b] = pr[i / nib][i % nib]; }
            for (int g = 0; g < L; g++) u[g] = s[g] * gain >> 8;
            if (round) for (int b = 0, st = 1; b < wd; b++, st <<= 1) for (int k = st; k < L; k += 2 * st) for (int g = 0; g < st; g++) u[k + g] += add[b];
            for (int b = 0, len = L; b < wd; b++, len >>= 1) { int32_t m0 = -1000000, m1 = m0;
                for (int k = 0; k < len; k += 2) { const int32_t x = u[k], y = u[k+1]; if (x > m0) m0 = x; if (y > m1) m1 = y; u[k/2] = x > y ? x : y; }
                int d = (int)(m1 - m0) - add[b]; in[at[b] / nib][at[b] % nib] = (int16_t)(d > 4000 ? 4000 : d < -4000 ? -4000 : d); }
            first += wd;
        }
        for (int k = 0; k < nib; k++) { int32_t c[16], best = -1000000, sec = best; int bc = 0, b2 = 0;
            for (int x = 0; x < 16; x++) { int32_t v = 0; for (int i = 0; i < cr; i++) if (fine_cw[x] >> i & 1) v += in[i][k]; c[x] = v; if (v > best) { sec = best; b2 = bc; best = v; bc = x; } else if (v > sec) { sec = v; b2 = x; } }
            nibs[k] = (uint8_t)bc; o->q2[k] = (uint8_t)(bc ^ b2); o->marg[k] = (float)(best - sec);
            if (round < rounds) for (int i = 0; i < cr; i++) { int32_t m0 = -1000000, m1 = m0; for (int x = 0; x < 16; x++) if (fine_cw[x] >> i & 1) { if (c[x] > m1) m1 = c[x]; } else if (c[x] > m0) m0 = c[x];
                pr[i][k] = (int16_t)(3 * (m1 - m0 - in[i][k]) >> 2); } }
    }
    uint8_t wh = 255;
    for (int j = 0; j < nb; j++) { o->p[j] = (uint8_t)((nibs[2 * j] | nibs[2 * j + 1] << 4) ^ wh); wh = (uint8_t)(wh << 1 | (((wh >> 7) ^ (wh >> 5) ^ (wh >> 4) ^ (wh >> 3)) & 1)); }
}
// How strong the values of this message are in the kept symbols, compared with the average of all values. Simulated: noise 1.8 +- 0.17 (SF5), 1.5 +- 0.19 (SF6),
// at most 2.32 in 20000 noise recordings; packets that only just decode 2.4 to 3.5. Tells noise that fits the CRC by chance from a real packet.
static FINE_HOT float fine_clear(const fine_mem_t *m, int sf, int cr, int nb, int ns, const uint8_t *p) {
    const int nib = 2 * nb, total = cr * nib; uint8_t code[26], wh = 255; int32_t hit = 0, sum = 1, cnt = 0;
    for (int j = 0; j < nb; j++) { const int v = p[j] ^ wh; code[2*j] = fine_cw[v & 15]; code[2*j+1] = fine_cw[v >> 4]; wh = (uint8_t)(wh << 1 | (((wh >> 7) ^ (wh >> 5) ^ (wh >> 4) ^ (wh >> 3)) & 1)); }
    for (int j = 0, first = 0; j < ns; j++) { const int wd = sf >= 7 && j < 8 ? sf - 2 : sf; const int16_t *s = m->sp + (j << sf); int v = 0;
        for (int b = 0; b < wd; b++) { int i = first + b; if (i >= total) i -= total - 1; v |= (code[i % nib] >> (i / nib) & 1) << b; }
        hit += s[v]; for (int g = 0; g < 1 << wd; g++) sum += s[g]; cnt += 1 << wd; first += wd; }
    return (float)hit * (float)cnt / ((float)sum * (float)ns);
}
#pragma GCC pop_options
