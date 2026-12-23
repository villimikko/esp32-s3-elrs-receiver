// SPDX-License-Identifier: GPL-3.0-or-later
// Second part of the LoRa decoder: exact time from the reference chirps, then all data symbols with a reference made for this packet.
// An up-chirp that starts late looks like one with a frequency offset. The energy says little about the time (it is nearly flat), but the
// frequency difference of the two crystals hardly changes: with it known, the tone of the reference chirps gives the time to a tenth of a chip.
// Then both parts of a chirp (before and after its jump) can be added with the right phase instead of as powers.
#pragma once
#pragma GCC push_options
#pragma GCC optimize("O3")
typedef struct { float cfo, dt; int n, trials; float e[3]; } fine_track_t;      // offset in bins (812.5 kHz >> sf) at the present rate; packets it was learned from
typedef struct { int16_t *ref, *buf; int32_t *pw; const uint16_t *rv; void (*fft)(int16_t *, int); void (*mul)(const int16_t *, const int16_t *, int16_t *, int, int); } fine_mem_t;
typedef struct { float t, kappa, late, slip, energy; int nsym; uint8_t p[16], q2[26]; float marg[26]; uint8_t w[16]; } fine_out_t;      // w: strongest tone per symbol, from the quick look
#ifndef FINE_COS
static int16_t fine_cos_mem[256];
#define FINE_COS fine_cos_mem
#endif
static int16_t *const fine_cos = FINE_COS; static bool fine_cos_ok;
#ifndef FINE_SETS
#define FINE_SETS 4              // reference chirps: 2 are enough for SF5 and SF6
#endif
                             // quarter turn is enough, a full turn is simpler
static void fine_ref(int16_t *r, int sf, float late, float cfo, bool down) {      // conjugate up-chirp (or down-chirp), sample 0 is `late` chips after the symbol's start
    if (!fine_cos_ok) { fine_cos_ok = true; for (int k = 0; k < 256; k++) fine_cos[k] = (int16_t)lrintf(16383 * cosf(6.2831853f * k / 256)); }
    const int M = 1 << sf, N = 2 * M; const float S = 4294967296.0f;       // phase in turns: u*u/2M - u/2 + cfo*u/M, u = n/2 + late
    if (down) cfo = -cfo;
    const float a = 1.f / (2 * M), p0 = late * late * a - late * .5f + cfo * late / M, d0 = .25f * a + late * a - .25f + cfo * .5f / M;
    uint32_t ph = (uint32_t)(int64_t)(p0 * S), d = (uint32_t)(int64_t)(d0 * S); const uint32_t dd = (uint32_t)(int64_t)(.5f * a * S);
    for (int n = 0; n < N; n++, ph += d, d += dd) { const uint32_t x = ph + (1u << 23); r[2*n] = fine_cos[x >> 24]; const int y = fine_cos[((x >> 24) + 192) & 255]; r[2*n+1] = (int16_t)(down ? y : -y); }
}
static int fine_level(const int16_t *q, int ny) {
    int sum = 0, n = 0; for (int k = 0; k < 2 * ny; k += 13, n++) { const int a = q[k] < 0 ? -q[k] : q[k]; sum += a > 8000 ? 8000 : a; }
    const int top = 6 * (sum / (n + 1)) + 1; int sh = 14; while (sh > 2 && top << (15 - sh) < 22000) sh--;
    return sh;
}
// Tone of the reference chirps at window start t, relative to where it should be; within +-w bins. SF5/6: the two fixed up-chirps.
// SF7/8: what was recorded of the two sync chirps and the two down-chirps after them (their tone moves the other way).
static float fine_tone(const fine_mem_t *m, const int16_t *q, int ny, int t, int sf, int sh, int w, float late, float cfo, int which) {      // which: 1 up-chirps, 2 down-chirps, 3 both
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
    float num = 0, den = 1;                                  // between the bins (Jacobsen's formula)
    for (int s = which == 2 ? 2 : 0; s < n; s++) if (have[s]) {
        const int16_t *x = c[s] + 2 * bk; const float dr = x[-2] - x[2], di = x[-1] - x[3], er = 2 * x[0] - x[-2] - x[2], ei = 2 * x[1] - x[-1] - x[3]; num += dr * er + di * ei; den += er * er + ei * ei; }
    const float d = num / den; return bk - w - 1 + (d > .6f ? .6f : d < -.6f ? -.6f : d);
}
static const uint8_t fine_cw[16] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17, 0xe8, 0x39, 0x9a, 0x4b, 0x5c, 0x8d, 0x2e, 0xff};
#ifndef FINE_LOOK
#define FINE_LOOK 12
#endif
static int fine_flags = 11;       // tests: 1 add both parts in phase, 2 second look at the reference chirps
// Message bytes from the tones of the quick look, all moved by `shift`.
static void fine_words(fine_out_t *o, int sf, int nb, int shift) {
    const int M = 1 << sf, bits = 8 * nb, nib = 2 * nb; uint32_t pl[4] = {0};
    for (int j = 0, i = 0; i < bits && j < o->nsym; j++) { const int z = (o->w[j] + shift - 1) & (M - 1), g = z ^ (z >> 1); for (int b = 0; b < sf && i < bits; b++, i++) pl[i / nib] |= (uint32_t)(g >> b & 1) << (i % nib); }
    uint8_t wh = 255;
    for (int j = 0; j < nb; j++) { int v = 0; for (int b = 0; b < 4; b++) v |= (int)(pl[b] >> (2 * j) & 1) << b | (int)(pl[b] >> (2 * j + 1) & 1) << (4 + b);
        o->p[j] = (uint8_t)(v ^ wh); wh = (uint8_t)(wh << 1 | (((wh >> 7) ^ (wh >> 5) ^ (wh >> 4) ^ (wh >> 3)) & 1)); }
}
// A strong packet needs only the symbols with the message bits (11 of 22 at 250 Hz) and no error correction. The caller checks the CRC.
static void fine_quick(const fine_mem_t *m, const int16_t *q, int ny, int sf, int nb, int s0, float late, int sh, fine_out_t *o) {
    const int M = 1 << sf, N = 2 * M, bits = 8 * nb; float cx = 0, cy = 0; o->nsym = 0; o->energy = 0;
    for (int j = 0; j * sf < bits; j++) {
        const int a = s0 + (2 + j) * N; if (a < 0 || a + N - ny > N / 4) break;
        m->mul(q + 2 * a, m->ref, m->buf, N / 4, sh); m->fft(m->buf, N); o->nsym++;
        const uint16_t *v = m->rv; int32_t top = -1; int tk = 0;
        for (int k = 0; k < M; k++, v += 2) { const int16_t *x = m->buf + v[0], *y = m->buf + v[1]; const int32_t p = ((x[0] * x[0] + x[1] * x[1]) >> 1) + ((y[0] * y[0] + y[1] * y[1]) >> 1); if (p > top) { top = p; tk = k; } }
        { const int16_t *x = m->buf + m->rv[2 * tk], *y = m->buf + m->rv[2 * tk + 1]; cx += (float)(x[0] * y[0] + x[1] * y[1]); cy += (float)(x[1] * y[0] - x[0] * y[1]); }
        o->w[j] = (uint8_t)tk; o->energy += (float)top;
    }
    fine_words(o, sf, nb, 0);
    const float x = atan2f(cy, cx) - 6.2831853f * late; o->slip = (x - 6.2831853f * rintf(x / 6.2831853f)) * (1 / 6.2831853f); o->late = late;
}
// The three least certain half-bytes, least certain first; try n (1..7) swaps some of them for their runner-up.
static void fine_try(const fine_out_t *o, int nib, int n, uint8_t *p) {
    int w[3] = {-1, -1, -1};
    for (int i = 0; i < 3; i++) for (int k = 0; k < nib; k++) if (k != w[0] && k != w[1] && (w[i] < 0 || o->marg[k] < o->marg[w[i]])) w[i] = k;
    memcpy(p, o->p, (size_t)nib / 2);
    for (int i = 0; i < 3; i++) if (n >> i & 1) p[w[i] / 2] ^= (uint8_t)(o->q2[w[i]] << (w[i] & 1 ? 4 : 0));
}
// t: expected start of the first symbol after the SFD, w: how far off it may be (samples).
static bool fine_decode(const fine_mem_t *m, const int16_t *q, int ny, int sf, int cr, int nb, int t, int w, float cfo, fine_out_t *o) {
    const int M = 1 << sf, N = 2 * M, nib = 2 * nb, total = cr * nib, bits = total, ns = sf < 7 ? (bits + sf - 1) / sf : 8 + (bits - 8 * (sf - 2) + sf - 1) / sf;
    const int sh = fine_level(q, ny); float T = t;
    if (fine_flags & 4) { const float u = fine_tone(m, q, ny, t, sf, sh, w / 2 + 1, 0, cfo, 1);      // learning. SF5/6: t comes from the energy; else both directions tell
        o->kappa = sf < 7 ? u : .5f * (u - fine_tone(m, q, ny, t, sf, sh, w / 2 + 1, 0, cfo, 2)); return false; }
    if (fine_flags & 128) o->kappa = 0;      // the reference chirps are lost: trust the predicted time
    else for (int pass = 0; pass < (fine_flags & 2 && !(fine_flags & 32) ? 2 : 1); pass++) {
        const int s = (int)lrintf(T);
        if (pass && sf >= 7 && fine_flags & 16) {       // up- and down-chirps apart: they also tell how far the frequency is off this time
            const float u = fine_tone(m, q, ny, s, sf, sh, 3, .5f * (s - T), cfo, 1), d = fine_tone(m, q, ny, s, sf, sh, 3, .5f * (s - T), cfo, 2); T -= u + d; cfo += .5f * (u - d); o->slip = .5f * (u - d); break; }
        const float k = fine_tone(m, q, ny, s, sf, sh, pass ? 3 : w / 2 + 1, .5f * (s - T), cfo, 3);
        if (!pass) o->kappa = k;
        T -= 2 * k;
    }
    const int s0 = (int)ceilf(T); const float late = .5f * (s0 - T); fine_ref(m->ref, sf, late, cfo, false);
    if (fine_flags & 32) { fine_quick(m, q, ny, sf, nb, s0, late, sh, o); o->t = T; return true; }
    // The phase between the two parts of a chirp follows from the time to a small part of a chip: too fine to know beforehand. Measure it on the first data symbols.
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
        const uint16_t *v = m->rv; int32_t *pw = m->pw, top = -1; int tk = 0;
        for (int k = 0; k < M; k++, v += 2) { const int16_t *x = m->buf + v[0], *y = m->buf + v[1];
            if (fine_flags & 1) { const int32_t r = x[0] + ((y[0] * cr_ - y[1] * ci) >> 8), i = x[1] + ((y[0] * ci + y[1] * cr_) >> 8); pw[k] = (int32_t)(((uint32_t)(r * r) >> 1) + ((uint32_t)(i * i) >> 1)); }
            else pw[k] = ((x[0] * x[0] + x[1] * x[1]) >> 1) + ((y[0] * y[0] + y[1] * y[1]) >> 1);
            if (pw[k] > top) { top = pw[k]; tk = k; } }
        { const int16_t *x = m->buf + m->rv[2 * tk], *y = m->buf + m->rv[2 * tk + 1]; const float r = y[0] * cr_ - y[1] * ci, i = y[0] * ci + y[1] * cr_; cx += x[0] * r + x[1] * i; cy += x[1] * r - x[0] * i; }     // phase between the two parts
        const int wd = sf >= 7 && j < 8 ? sf - 2 : sf, L = 1 << wd; int32_t *const u = (int32_t *)(void *)m->buf; float sum = 0;
        for (int g = 0; g < L; g++) { int z = wd < sf ? g << 2 | (__builtin_popcount((unsigned)g) & 1) << 1 : g; z ^= z >> 1; z ^= z >> 2; z ^= z >> 4; u[g] = pw[(z + 1) & (M - 1)]; sum += (float)u[g]; }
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
#pragma GCC pop_options
