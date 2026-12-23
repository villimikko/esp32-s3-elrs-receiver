// SPDX-License-Identifier: GPL-3.0-or-later
// PC measurement of the ESP32-C3 decoders on made-up raw samples (16 MS/s, 10 bits) as the chip records them: share of packets received against the
// signal-to-noise ratio in 812.5 kHz, old decoder (sums of 8, message symbols only, 15 repair tries) and new one (c3fine.h). Not part of run.sh.
// gcc -O2 -I../firmware-c3/main/targets/esp32c3 c3_bench.c -o c3_bench -lm; ./c3_bench 250|500 packets [key=value ...]
#include <math.h>
#include <stdio.h>
#include "c3fine.h"
#include "telemetry.h"
static double opt(int c, char **v, const char *k, double d) { const size_t n = strlen(k); for (int i = 3; i < c; i++) if (!strncmp(v[i], k, n) && v[i][n] == '=') return atof(v[i] + n + 1); return d; }
static uint64_t rs = 88172645463325252ull;
static double uni(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return (double)(rs >> 11) / 9007199254740992.0; }
static float nt[1 << 16]; static inline float gauss(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return nt[rs >> 48]; }
enum { FS = 16000000, MAXS = 40000 }; static float re[MAXS], im[MAXS]; static uint32_t w[MAXS], box[4000];
// LoRa symbols from time t0 (s); code 200: down-chirp, 201: quarter of one
static void chirps(const uint8_t *code, int n, int sf, int sign, double offset, double amp, double t0, float *r, float *q) {
    const double T = (1 << sf) / 812500.0; double t = t0, ph = 2 * M_PI * uni(); int k = 0;
    for (int s = 0; s < n; s++) {
        const double len = code[s] == 201 ? T / 4 : T, at = code[s] >= 200 ? 0 : (double)code[s] / (1 << sf);
        for (; k < MAXS && k / (double)FS < t + len; k++) {
            if (k / (double)FS < t) continue;
            const double x = (k / (double)FS - t) / T + at, f = 812500 * (x - floor(x) - .5) * (code[s] >= 200 ? -1 : 1);
            ph += 2 * M_PI * (sign * f + offset) / FS; r[k] += (float)(amp * cosf((float)fmod(ph, 2 * M_PI))); q[k] += (float)(amp * sinf((float)fmod(ph, 2 * M_PI)));
        }
        t += len;
    }
}
// the box filter of the old decoder, which kept the receiver's constant offset
static void old_box(const uint32_t *x, uint32_t *out, int nout, int step) {
    for (int k = 0; k < nout; k++, x += 8) { int a = 0, b = 0; for (int j = 0; j < 8; j += step) { a += (int32_t)(x[j] << 22) >> 22; b += (int32_t)(x[j] << 12) >> 22; } out[k] = (uint32_t)(a * step) << 16 | ((uint32_t)(b * step) & 0xffffu); }
}
int main(int argc, char **argv) {
    const int rate = atoi(argv[1]), count = atoi(argv[2]), sf = rate == 500 ? 5 : 6, cr = rate == 500 ? 6 : 8; L_SF = sf; L_N = 1 << sf; FM = calloc(1, sizeof *FM);
    const double T = (1 << sf) / 812500.0, sigma2 = opt(argc, argv, "noise", 32), dc = sqrt(opt(argc, argv, "dc", 2)), cferr = opt(argc, argv, "cferr", 1), late = opt(argc, argv, "late", .16);
    const double bdb = opt(argc, argv, "burst", -99), bus = opt(argc, argv, "burstus", 200), ndb = opt(argc, argv, "near", -99), noff = opt(argc, argv, "nearhz", 2e6), jit = opt(argc, argv, "jit", .3);
    const double from = opt(argc, argv, "from", -14), to = opt(argc, argv, "to", 2), stepdb = opt(argc, argv, "step", 2); const int show = (int)opt(argc, argv, "show", 0), empty = (int)opt(argc, argv, "empty", 0);
    for (int i = 0; i < 1 << 16; i++) nt[i] = (float)(sqrt(-2 * log((uni() + 1e-12))) * cos(2 * M_PI * uni()));
    double last[3] = {0}, p50[3], p90[3], ldb = 0; for (int i = 0; i < 3; i++) p50[i] = p90[i] = 99;
    for (double db = from; db <= to + .01; db += stepdb) {
        int ok[3] = {0}, wrong[3] = {0}, ntry = 0; double es = 0, es2 = 0; int en = 0;
        for (int k = 0; k < count; k++) {
            uint8_t p[8]; for (int i = 0; i < 8; i++) p[i] = (uint8_t)(uni() * 256); p[0] &= 0xfc;
            const int mirror = k & 1, sign = mirror ? 1 : -1; const double cfo = (uni() - .5) * 8, amp = empty ? 0 : sqrt(sigma2 * 812.5 / 16000 * pow(10, db / 10)), late_s = uni() < late ? 17e-6 : 0, jitter = (uni() - .5) * 2 * jit / 812500;
            uint8_t code[80]; int n = 0; code[n++] = 200; code[n++] = 200; code[n++] = 201; code[n++] = 1; code[n++] = 1; n += encode_li_any(p, code + n, sf, cr);
            const double t0 = 24e-6 - 2.25 * T; const float s1 = (float)sqrt(sigma2 / 2);        // recording starts 24 us before the first fixed chirp
            for (int i = 0; i < MAXS; i++) { re[i] = s1 * gauss() + (float)(dc * .8); im[i] = s1 * gauss() - (float)(dc * .6); }
            chirps(code, n, sf, -sign, cfo * 812500 / (1 << sf), amp, t0 + late_s + jitter, re, im);
            if (bdb > -90) { const int a = (int)(uni() * (2.25 + (n - 5) + 2) * T * FS), e = a + (int)(bus * 1e-6 * FS * (.5 + uni())); const float s2 = (float)(amp * pow(10, bdb / 20) * .7071); for (int i = a; i < e && i < MAXS; i++) { re[i] += s2 * gauss(); im[i] += s2 * gauss(); } }
            if (ndb > -90) { uint8_t c2[60]; for (int i = 0; i < 60; i++) c2[i] = (uint8_t)(uni() * (1 << sf)); chirps(c2, 60, sf, uni() < .5 ? 1 : -1, uni() < .5 ? noff : -noff, amp * pow(10, ndb / 20), -uni() * T, re, im); }
            for (int i = 0; i < MAXS; i++) { int a = (int)lrintf(re[i]), b = (int)lrintf(im[i]); a = a > 511 ? 511 : a < -512 ? -512 : a; b = b > 511 ? 511 : b < -512 ? -512 : b; w[i] = ((uint32_t)a & 1023u) | ((uint32_t)b & 1023u) << 10; }
            const int c16 = (int)lrint(16 * cfo * (mirror ? -1 : 1) + cferr * gauss()); const int expect = lora_init(p); L_mirror = mirror; lora_pkt_t o; int err;
            { const int s0 = (int)(T * FS), nr = rate == 500 ? 9600 : 16000; old_box(w + s0, box, nr / 8, rate == 500 ? 2 : 1); L_buf = box; L_n = nr / 8; L_rot = 0;
              const int32_t lead = 24 * 2 * 13 - 6; const bool r = lora_track(lead, c16, expect, &o, &err) && fine_check(&o, expect, 0); ok[0] += r && !memcmp(o.p, p, 8); wrong[0] += r && memcmp(o.p, p, 8) != 0; }
            { fine_t f = {0}; const int n1 = rate == 500 ? 15000 : 15600, gap = 80; f.w[0] = w; f.len[0] = n1; if (rate != 500) { f.w[1] = w + n1 + gap; f.from[1] = n1 + gap; f.len[1] = n1; }
              f.t = 24 * 16 * 13; f.cfo = c16; fine_open(&f); fine_time(&f); bool q = fine_quick(&f, expect, 0, &o); ok[1] += q && !memcmp(o.p, p, 8);
              if (!q) { int r; fine_keep(&f, cr, expect, 0); while (!(r = fine_step(&o))) {} q = r > 0; ntry += FM->tries; } ok[2] += q && !memcmp(o.p, p, 8); wrong[2] += q && memcmp(o.p, p, 8) != 0;
              const double e = f.err / 16. + (late_s + jitter) * 812500; es += e; es2 += e * e; en++; }
        }
        printf("%6.1f dB  old %5.1f %%  new, message only %5.1f %%  new %5.1f %%   wrong %d %d  tries %.2f/packet", db, 100. * ok[0] / count, 100. * ok[1] / count, 100. * ok[2] / count, wrong[0], wrong[2], (double)ntry / count); if (show) printf("  time error %.3f rms %.3f chips", es / en, sqrt(es2 / en)); printf("\n"); fflush(stdout);
        for (int i = 0; i < 3; i++) { const double r = (double)ok[i] / count; if (r >= .5 && last[i] < .5 && p50[i] > 90) p50[i] = db - stepdb * (r - .5) / (r - last[i]); if (r >= .9 && last[i] < .9 && p90[i] > 90) p90[i] = db - stepdb * (r - .9) / (r - last[i]); last[i] = r; }
    }
    (void)ldb; printf("50 %%: old %.1f, message only %.1f, new %.1f dB   90 %%: %.1f, %.1f, %.1f dB\n", p50[0], p50[1], p50[2], p90[0], p90[1], p90[2]); return 0;
}
