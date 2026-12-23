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
#include "dsps_fft2r.h"
#define WEAK_HOT IRAM_ATTR __attribute__((noinline))
#define WEAK_DATA DRAM_ATTR
#else
#define WEAK_HOT
#define WEAK_DATA
#endif
enum { WEAK_SYMS = 22 };
static WEAK_DATA const uint8_t weak_cw[16] = {0x00, 0xd1, 0x72, 0xa3, 0xb4, 0x65, 0xc6, 0x17, 0xe8, 0x39, 0x9a, 0x4b, 0x5c, 0x8d, 0x2e, 0xff};
static struct { float cfo; int n, bad; unsigned missed; } weak_track;      // offset in bins (812.5 kHz >> sf), packets it was learned from, times only the search found a packet
static unsigned weak_count[7];                               // packets by: quick look, wide one, the same two after clearing bursts, error correction, a swapped half-byte, the search
static int weak_on = 3;                                      // 1 error correction, 2 clear bursts, 4: only the search, as before
static int64_t weak_plain, weak_full;                        // time of the last ordinary packet and of the last corrected one
static uint8_t weak_last[8];                                 // the last packet with stick values
static int weak_sf; static uint8_t weak_rev[64], weak_gray[64];     // place of value v in the transform's output / 2; value's bits
static float weak_ref[2 * 128], weak_buf[2 * 128], weak_cos[256];
static int16_t weak_met[WEAK_SYMS][64];                      // log-likelihood of every value of every symbol, 1/16
typedef struct { float t, slip, power, noise; int n; uint8_t v[WEAK_SYMS], p[8]; } weak_out_t;
enum { WEAK_MOVE = 16, WEAK_SURE = 48, WEAK_ROUNDS = 4, WEAK_ALTS = 10, WEAK_COST = 88 };
#ifndef WEAK_LIMIT
#define WEAK_LIMIT 60
#endif
static void weak_reset(void) { memset(&weak_track, 0, sizeof weak_track); weak_plain = weak_full = -1000000; }
static void weak_setup(int sf) {
    if (weak_sf == sf) return;
#ifdef ESP_PLATFORM
    dsps_fft2r_init_fc32(NULL, 128);
#endif
    for (int k = 0; k < 256; k++) weak_cos[k] = cosf(6.2831853f * (float)k / 256);
    for (int v = 0; v < 1 << sf; v++) { int r = 0; for (int b = 0; b < sf; b++) r |= (v >> b & 1) << (sf - 1 - b); weak_rev[v] = (uint8_t)r; weak_gray[v] = (uint8_t)(v ^ v >> 1); }
    weak_sf = sf; weak_reset();
}
#ifdef ESP_PLATFORM
#define weak_fft(x, n) dsps_fft2r_fc32((x), (n))
#else
static void weak_fft(float *x, int n) {                      // output in bit-reversed order, as the chip's library leaves it
    for (int h = n / 2; h; h /= 2) for (int g = 0; g < n; g += 2 * h) for (int k = 0; k < h; k++) {
        float *a = x + 2 * (g + k), *b = a + 2 * h; const float c = cosf((float)M_PI * (float)k / (float)h), s = -sinf((float)M_PI * (float)k / (float)h), r = a[0] - b[0], i = a[1] - b[1];
        a[0] += b[0]; a[1] += b[1]; b[0] = r * c - i * s; b[1] = r * s + i * c; }
}
#endif
static inline float weak_sqrt(float p) { union { float f; uint32_t u; } a, b; a.f = p; b.u = 0x5f375a86u - (a.u >> 1); const float r = p * b.f; return r * (1.5f - .5f * r * b.f); }     // to 0.2 %
// Conjugate up-chirp, moved by cfo bins; its first sample is `late` chips after the symbol's start.
static WEAK_HOT void weak_chirp(int sf, float late, float cfo) {
    const int M = 1 << sf; const float a = .5f / (float)M, S = 4294967296.f;
    uint32_t ph = (uint32_t)(int64_t)((late * late * a - late * .5f + cfo * late * 2 * a) * S), d = (uint32_t)(int64_t)((.25f * a + late * a - .25f + cfo * a) * S); const uint32_t dd = (uint32_t)(int64_t)(.5f * a * S);
    for (float *r = weak_ref, *e = r + 4 * M; r < e; r += 2, ph += d, d += dd) { const uint32_t x = (ph + (1u << 23)) >> 24; r[0] = weak_cos[x]; r[1] = -weak_cos[(x + 192) & 255]; }
}
// Spectrum of the symbol that starts at sample a. Up to a quarter of it may be outside the recording.
static WEAK_HOT bool weak_symbol(const float *y, int ny, int a, int N) {
    int n = N, k = 0; if (a < 0) { k = -a; } if (a + N > ny) n = ny - a;
    if (n - k < N - N / 4) return false;
    float *b = weak_buf; const float *r = weak_ref + 2 * k, *x = y + 2 * (a + k); for (; b < weak_buf + 2 * k; b += 2) b[0] = b[1] = 0;
    for (const float *e = weak_buf + 2 * n; b < e; b += 2, x += 2, r += 2) { const float p = x[0], q = x[1], c = r[0], s = r[1]; b[0] = p * c - q * s; b[1] = p * s + q * c; }
    for (; b < weak_buf + 2 * N; b += 2) b[0] = b[1] = 0;
    weak_fft(weak_buf, N); return true;
}
// Tone of the fixed chirp when the packet starts at t: how many bins off, within +-w. *power: its strength.
static WEAK_HOT float weak_tone(const float *y, int ny, int t, int sf, int w, float late, float cfo, float *power) {
    const int M = 1 << sf, N = 2 * M; float c[2][2 * 81], pw[81]; int sets = 0, bk = 1; if (w > 39) w = 39;
    memset(pw, 0, sizeof pw); weak_chirp(sf, late, cfo + 1);
    for (int s = 0; s < 2; s++) { if (!weak_symbol(y, ny, t + s * N, N)) continue;
        for (int k = -w - 1; k <= w + 1; k++) { const int i = k & (N - 1), r = 2 * weak_rev[i & (M - 1)] + (i >= M); const float *x = weak_buf + 2 * r; float *o = c[sets] + 2 * (k + w + 1); o[0] = x[0]; o[1] = x[1]; pw[k + w + 1] += x[0] * x[0] + x[1] * x[1]; }
        sets++; }
    for (int k = 1; k <= 2 * w + 1; k++) if (pw[k] > pw[bk]) bk = k;
    float num = 0, den = 1e-9f;                              // between the bins (Jacobsen's formula)
    for (int s = 0; s < sets; s++) { const float *x = c[s] + 2 * bk, dr = x[-2] - x[2], di = x[-1] - x[3], er = 2 * x[0] - x[-2] - x[2], ei = 2 * x[1] - x[-1] - x[3]; num += dr * er + di * ei; den += er * er + ei * ei; }
    const float d = num / den; *power = pw[bk]; return (float)(bk - w - 1) + (d > .6f ? .6f : d < -.6f ? -.6f : d);
}
static WEAK_HOT void weak_bytes(const uint8_t *v, int sf, uint8_t *p) {      // message bytes from the values of the first symbols
    uint32_t pl[2] = {0}; uint8_t wh = 255;                  // 4 planes of 16 bits
    for (int i = 0, j = 0; i < 64; i += sf, j++) for (int b = 0; b < sf && i + b < 64; b++) pl[(i + b) >> 5] |= (uint32_t)(weak_gray[v[j]] >> b & 1) << ((i + b) & 31);
    for (int j = 0; j < 8; j++) { int x = 0; for (int b = 0; b < 4; b++) { const uint32_t q = pl[b >> 1] >> (16 * (b & 1) + 2 * j); x |= (int)(q & 1) << b | (int)(q >> 1 & 1) << (4 + b); }
        p[j] = (uint8_t)(x ^ wh); wh = (uint8_t)(wh << 1 | ((wh >> 7 ^ wh >> 5 ^ wh >> 4 ^ wh >> 3) & 1)); }
}
// Data symbols of a packet that starts at T. mix: both parts of a chirp are added with the phase o->turn and the likelihood of all values is kept in
// weak_met. Otherwise a quick look: only as many symbols as hold the message, the parts added as powers.
static WEAK_HOT void weak_data(const float *y, int ny, int sf, int ns, float T, bool mix, weak_out_t *o) {
    const int M = 1 << sf, N = 2 * M, s0 = (int)ceilf(T); const float late = .5f * ((float)s0 - T), turn = 6.2831853f * (o->slip + late), rc = cosf(turn), rs = sinf(turn);
    const float usual = o->noise, amp = o->power; float cx = 0, cy = 0, all = 0, tops = 0; int n = 0;
    weak_chirp(sf, late, weak_track.cfo + 1);                // one bin more: the values on the air start at 1, so a tone is the value itself
    for (int j = 0; j < ns; j++) {
        if (mix) memset(weak_met[j], 0, sizeof weak_met[j]);
        if (!weak_symbol(y, ny, s0 + (2 + j) * N, N)) { if (mix) continue; break; }
        float top = -1, sum = 0, pw[64]; int at = 0; const float *x = weak_buf;
        if (mix) for (int r = 0; r < M; r++, x += 4) { const float a = x[0] + x[2] * rc - x[3] * rs, b = x[1] + x[2] * rs + x[3] * rc, p = a * a + b * b; pw[r] = p; sum += p; if (p > top) { top = p; at = r; } }
        else for (int r = 0; r < M; r++, x += 4) { const float p = x[0] * x[0] + x[1] * x[1] + x[2] * x[2] + x[3] * x[3]; sum += p; if (p > top) { top = p; at = r; } }
        x = weak_buf + 4 * at; cx += x[0] * x[2] + x[1] * x[3]; cy += x[1] * x[2] - x[0] * x[3];
        o->v[j] = weak_rev[at]; n++; const float rest = (sum - top) / (float)(M - 1); all += rest; tops += top;
        if (mix) {                                           // ln I0(x) is about sqrt(4 + x*x) - 2; a symbol with a burst of interference counts by its own noise
            const float no = rest > 1.5f * usual ? rest : usual, c = 4 * amp / (no * no);
            for (int r = 0; r < M; r++) { const float l = weak_sqrt(4 + c * pw[r]) - 2; weak_met[j][weak_gray[weak_rev[r]]] = (int16_t)(l > 500 ? 8000 : (int)(16 * l)); }
        }
    }
    o->n = n; o->t = T; if (!n) return;
    const float a = atan2f(cy, cx) * .15915494f - late; o->slip = a - rintf(a);      // how far the time is off, in chips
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
static WEAK_HOT int weak_soft(int sf, int cr, int ns, uint16_t expect, const int16_t *known, uint8_t *p) {
    const int M = 1 << sf, total = 16 * cr; int16_t in[8 * 16 + 8], prior[8 * 16 + 8]; int code[16][16];
    memset(prior, 0, sizeof prior); memcpy(prior, known, 64 * 2);
    for (int round = 0; ; round++) {
        memset(in, 0, sizeof in);
        for (int j = 0; j < ns; j++) {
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
                prior[16 * i + k] = (int16_t)((m1 - m0 - in[16 * i + k]) * 3 >> 2); } }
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
// The whole decoder. y: ny samples (pairs) at 1.625 MS/s, may be changed; t_fix: where the first fixed chirp should start, narrow and wide: how far off it
// may be; now: us. Returns 0: nothing, 1: decoded like any packet, 2: with error correction, 3: also with a half-byte swapped.
static WEAK_HOT int weak_decode(float *y, int ny, const elrs_lora_cfg_t *cfg, int t_fix, int narrow, int wide, uint16_t expect, uint16_t sync, int64_t now, elrs_lora_decode_t *d) {
    const int sf = cfg->sf, cr = cfg->cr, need = (64 + sf - 1) / sf, ns = (16 * cr + sf - 1) / sf, N = 2 << sf; weak_out_t o[2]; float pw; int got = 0;
    if (!weak_syn[0]) for (int i = 0; i < 64; i++) { uint8_t e[8] = {0}; e[(i & 15) / 2] = (uint8_t)(1 << (i / 16 + 4 * (i & 1))); weak_syn[i] = weak_check(e, 0); }
    weak_setup(sf); memset(d, 0, sizeof *d);
    const bool ready = weak_track.n >= 16, deep = ready && now - weak_plain < 100000;      // error correction only while packets keep arriving: noise must not become control data
    for (int clean = 0; ready && clean < 2 && !got; clean++) {
        if (clean && !(deep && weak_on & 2 && weak_blank(y, ny))) break;
        for (int look = 0; look < 2 && !got; look++) {
            const float k = weak_tone(y, ny, t_fix, sf, (look ? wide : narrow) / 2, 0, weak_track.cfo, &pw);
            o[look].slip = 0; o[look].power = o[look].noise = 1; weak_data(y, ny, sf, need, (float)t_fix - 2 * k, false, &o[look]);
            if (o[look].n < need) continue;
            weak_bytes(o[look].v, sf, o[look].p); if (weak_fits(o[look].p, expect, sync)) { got = 1; o[0] = o[look]; weak_track.cfo -= o[0].slip / 32; weak_count[look + 2 * clean]++; }
        }
    }
    if (!got && deep && weak_on & 1) {
        int16_t known[64]; weak_known(weak_last, known);
        for (int i = 0; i < 2 && !got; i++) { weak_out_t *q = &o[i]; if (q->n < need || (i && fabsf(o[0].t - o[1].t) < 1.5f)) continue;
            weak_data(y, ny, sf, ns, q->t - 2 * q->slip, true, q); const int s = weak_soft(sf, cr, ns, expect, known, q->p);
            if (s >= 0) { got = s ? 3 : 2; o[0] = *q; weak_count[4 + (s > 0)]++; } }
    }
    if (got) { memcpy(d->payload, o[0].p, 8); d->have_payload = true; d->t_sfd = (int)lrintf(o[0].t) - 9 * N / 4; d->nsym = o[0].n; }
    else if (!ready || !(++weak_track.missed & 7)) {         // not learned yet, or to see whether what was learned is still right
        for (int pass = 0; pass < 2 && !got; pass++) got = elrs_lora_decode_timed_ch(y, ny, 0, cfg, t_fix, pass ? wide : narrow, d) == 1 && d->have_payload && weak_fits(d->payload, expect, sync);
        if (got && ready && ++weak_track.bad > 8) weak_reset();
        if (got && !ready) { const float k = weak_tone(y, ny, d->t_sfd + 9 * N / 4, sf, 24, 0, weak_track.cfo, &pw); weak_track.cfo += k / (float)++weak_track.n; }
        if (got) weak_count[6]++;
    }
    // Two corrected packets within 100 ms count as ordinary: by chance that happens once in millions of tries.
    if (got == 1 || (got == 2 && now - weak_full < 100000)) weak_plain = now;
    if (got == 1) weak_track.bad = 0;
    if (got == 2) weak_full = now;
    if (got && !(d->payload[0] & 3)) memcpy(weak_last, d->payload, 8);
    return got;
}
