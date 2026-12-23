// SPDX-License-Identifier: GPL-3.0-or-later
// PC test for the decoders of the other chips: packets of both kinds of binding phrases (normal and mirrored signal), with noise and a frequency
// offset, at the chip's own sample rate. Built once per chip, see run.sh.
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#if defined CHIP_8266
#include "lora8266.h"
#define NAME "ESP8266"
enum { FS = 1250000 };
#elif defined CHIP_C3
#include "c3lora.h"
#define NAME "ESP32-C3"
enum { FS = 2000000 };
#else
#include "elrs_lora.h"
#include "fir_ddc.h"
#define NAME "classic ESP32"
enum { FS = 16000000 };
#endif
#include "telemetry.h"
#ifndef TRIES
#define TRIES 60
#endif
enum { MAXS = 120000 };
static double re[MAXS], im[MAXS];
static double noise(void) { const double u = (rand() + 1.) / (RAND_MAX + 2.), v = (rand() + 1.) / (RAND_MAX + 2.); return sqrt(-2 * log(u)) * cos(2 * M_PI * v); }
// A whole packet from time t0 (s) on. Returns the start of the down-chirps in seconds. sign -1: the mirrored kind. offset in Hz, never mirrored.
static double packet(const uint8_t *p, int sf, int cr, int preamble, int sign, double offset, double rms, double t0) {
    uint8_t code[80]; int n = 0; while (n < preamble) code[n++] = 0;
    code[n++] = 8; code[n++] = 16; code[n++] = 200; code[n++] = 200; code[n++] = 201; code[n++] = 1; code[n++] = 1; n += encode_li_any(p, code + n, sf, cr);
    const double T = (1 << sf) / 812500.0; double t = t0, ph = 0, sfd = 0; int k = 0;
    for (int i = 0; i < MAXS; i++) { re[i] = rms * noise(); im[i] = rms * noise(); }
    for (int s = 0; s < n; s++) {
        const double len = code[s] == 201 ? T / 4 : T, at = code[s] >= 200 ? 0 : (double)code[s] / (1 << sf); if (code[s] == 200 && !sfd) sfd = t;
        for (; k < MAXS && k / (double)FS < t + len; k++) {
            const double x = (k / (double)FS - t) / T + at, f = 812500 * (x - floor(x) - .5) * (code[s] >= 200 ? -1 : 1); if (k / (double)FS < t) continue;
            ph += 2 * M_PI * (sign * f + offset) / FS; re[k] += cos(ph); im[k] += sin(ph);
        }
        t += len;
    }
    return sfd;
}
static int run(int sf, int cr, bool mirrored, bool told, double offset, double *cfo) {
    int good = 0; *cfo = 0;
    for (int k = 0; k < TRIES; k++) {
        uint8_t p[8]; for (int i = 0; i < 8; i++) p[i] = (uint8_t)rand();
        const int sign = mirrored ? -1 : 1; const double T = (1 << sf) / 812500.0;
#if defined CHIP_8266
        static uint32_t w[5200]; (void)T; packet(p, sf, cr, 14, sign, offset, .1, 100e-6);
        for (int i = 0; i < 5200; i++) w[i] = (uint32_t)(int32_t)lrint(500 * re[i]) << 16 | ((uint32_t)(int32_t)lrint(500 * im[i]) & 0xffffu);
        L_buf = w; L_n = 5200; L_mirror = told; int32_t pos = 40; lora_pkt_t o; if (lora_find(&pos, &o) && !memcmp(o.p, p, 8)) { good++; *cfo += o.cfo16 / (double)TRIES; }
#elif defined CHIP_C3
        static uint32_t w[8000]; L_SF = sf; L_N = 1 << sf; L_mirror = told; const double sfd = packet(p, sf, cr, 12, sign, offset, .1, 100e-6);
        for (int i = 0; i < 8000; i++) w[i] = (uint32_t)(int32_t)lrint(500 * re[i]) << 16 | ((uint32_t)(int32_t)lrint(500 * im[i]) & 0xffffu);
        int32_t s; int c; lora_pkt_t o; int err; L_buf = w; L_n = 6000; L_rot = 0;
        if (!lora_sfd(&s, &c)) continue;
        *cfo += c / (double)TRIES; bool ok = false; for (int a = -1; a <= 1 && !ok; a++) ok = lora_track(s + a * SYM / 2 + 13 * SYM / 4, c, -1, &o, &err) && !memcmp(o.p, p, 8);
        good += ok; (void)T; (void)sfd;
#else
        static uint32_t w[16384]; static float ch[2 * 1700]; const double sfd = packet(p, sf, cr, 12, sign, offset, .3, 0); const int from = (int)((sfd + 2.75 * T) * FS);
        for (int i = 0; i < 16384; i++) { const int a = (int)lrint(60 * re[from + i]), b = (int)lrint(-60 * im[from + i]); w[i] = ((uint32_t)a & 255u) << 2 | ((uint32_t)b & 255u) << 12; }
        elrs_mirror = told; elrs_lora_cfg_t cfg = {(uint8_t)sf, (uint8_t)cr, 8, false, 0, 0, false}; elrs_lora_decode_t d; const int fix = (int)(-.5 * T * 1625000);
        const int8_t *iq; static int8_t b8[32768]; for (int i = 0; i < 16384; i++) { b8[2 * i] = (int8_t)(w[i] >> 2); b8[2 * i + 1] = (int8_t)(w[i] >> 12); } iq = b8;
        const bool plain = elrs_lora_decode_timed(iq, 16380, 0, &cfg, fix, 72, &d, NULL) && !memcmp(d.payload, p, 8);
        const bool words = elrs_lora_decode_timed_ch(ch, elrs_lora_channelise_words(w, 16380, 0, false, ch), 0, &cfg, fix, 72, &d) && !memcmp(d.payload, p, 8);
        packet(p, sf, cr, 12, sign, offset + 4e6, .3, 0);                // the fast filter takes a signal 4 MHz off, as the receiver tunes for it
        for (int i = 0; i < 16384; i++) { const int a = (int)lrint(60 * re[from + i]), b = (int)lrint(-60 * im[from + i]); w[i] = ((uint32_t)a & 1023u) | ((uint32_t)b & 1023u) << 10; }
        fir_prepare(w, 16384); const bool fast = elrs_lora_decode_timed_ch(ch, fir_run(w, 16380, ch, 1700), 0, &cfg, fix, 72, &d) && !memcmp(d.payload, p, 8);
        good += told == mirrored ? plain && words && fast : plain || words || fast;
#endif
    }
    return good;
}
int main(void) {
    int failed = 0;
#if defined CHIP_8266
    static const int mode[][2] = {{6, 8}};
#else
    static const int mode[][2] = {{6, 8}, {5, 6}};
#endif
    for (unsigned m = 0; m < sizeof mode / sizeof *mode; m++) {
        // A mirrored packet looks to the decoder like a normal one with the opposite frequency offset, so both must do equally well.
        const int sf = mode[m][0], cr = mode[m][1]; double c[3], x; int wrong = 0;
        for (int side = -1; side <= 1; side += 2) {
            const double off = side * 15e3; const int same = run(sf, cr, false, false, -off, &c[0]), b = run(sf, cr, true, true, off, &c[1]);
            wrong = run(sf, cr, true, false, off, &x) + run(sf, cr, false, true, off, &x);
            const bool ok = same >= TRIES * 85 / 100 && b >= TRIES * 85 / 100 && wrong == 0 && fabs(c[0] - c[1]) < 2; failed += !ok;
            printf("%s  %s, %d Hz, offset %+.0f kHz: normal %d, mirrored %d of %d packets, %d with the wrong setting\n", ok ? "ok    " : "FAILED", NAME, sf == 6 ? 250 : 500, off / 1000, same, b, TRIES, wrong);
        }
    }
    return failed != 0;
}
