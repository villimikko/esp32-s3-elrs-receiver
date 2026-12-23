// SPDX-License-Identifier: GPL-3.0-or-later
// How well does the classic ESP32's decoder hear weak packets? A stream of packets with noise, a frequency offset, 17 us late packets and Wi-Fi bursts
// goes through the real filter and decoder, with the receiver's own time tracking. Prints the packets decoded at each noise level and where 50 % and 90 %
// are reached. Signal-to-noise ratio in the 812.5 kHz of the channel.
// gcc -O2 -I../firmware-classic/main/elrs -I../firmware-classic/main/targets/esp32 weak_bench.c ../firmware-classic/main/elrs/elrs_lora.c -lm
// ./a.out 250|500 [packets per point] [old|new] [case] [limit: fails when 50 % needs more dB] [us of the first part of a recording in two parts]
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "elrs_lora.h"
#include "fir_ddc.h"
#include "rates.h"
#include "telemetry.h"
#include "elrs_weak.h"
static uint64_t rs = 88172645463325252ull; static float gauss[65536];
static inline uint64_t rnd(void) { rs ^= rs << 13; rs ^= rs >> 7; rs ^= rs << 17; return rs * 2685821657736338717ull; }
static double uni(void) { return (double)(rnd() >> 11) / 9007199254740992.0; }
static double normal(void) { return sqrt(-2 * log(uni() + 1e-300)) * cos(2 * M_PI * uni()); }
typedef struct { const char *name; double cfo, burst_p, burst_us, burst_db; int late, move, absent; } case_t;       // offset Hz; chance of a burst per packet, its length and level over the signal; one late packet in `late`; stick speed; no signal
static const case_t cases[] = {
    {"plain", 15e3, 0, 0, 0, 0, 6, 0}, {"offset -150 kHz", 150e3, 0, 0, 0, 0, 6, 0}, {"17 us late, 1 in 6", 15e3, 0, 0, 0, 6, 6, 0},
    {"bursts 40 us +15 dB", 15e3, .5, 40, 15, 6, 6, 0}, {"bursts 150 us +15 dB", 15e3, .5, 150, 15, 6, 6, 0}, {"fast sticks", 15e3, 0, 0, 0, 6, 120, 0}, {"no signal", 15e3, 0, 0, 0, 0, 6, 1} };
static uint32_t w[32768]; static float ch[2 * 2560]; static int parts, two;      // two: first part, us, of a recording in two parts, 0: one part
// Samples from time `from` (s, 0: start of the down-chirps) on, into the chip's memory format.
static void record(const uint8_t *code, int n, double from, int count, const case_t *k, double amp, double cfo, int sign, double shift) {
    const double T = (1 << rp->sf) / 812500.0; const float a = (float)amp;
    double b0 = 1e9, b1 = 1e9; float bl = 0; if (uni() < k->burst_p) { b0 = from + uni() * count / 16e6; b1 = b0 + k->burst_us * 1e-6; bl = (float)(amp * pow(10, k->burst_db / 20) / sqrt(2 * .05078)); }
    double ph = uni(); for (int i = 0; i < count; i++) {
        const double t = from + i / 16e6 - shift; double x = 0, y = 0;
        if (!k->absent && t >= 0) { double u, f; int s = (int)(t / T - 2.25);
            if (t < 2.25 * T) { u = t / T; u -= floor(u); f = .5 - u; } else if (s < n) { u = t / T - 2.25 - s + code[s] / (double)(1 << rp->sf); u -= floor(u); f = u - .5; } else f = 1e9;
            if (f < 1e8) { ph += (sign * f * 812500 + cfo + 4e6) / 16e6; x = a * cos(2 * M_PI * ph); y = a * sin(2 * M_PI * ph); } }
        const uint64_t r = rnd(); x += 40 * gauss[r & 65535]; y += 40 * gauss[r >> 16 & 65535];
        const double at = from + i / 16e6; if (at >= b0 && at < b1) { x += bl * gauss[r >> 32 & 65535]; y += bl * gauss[r >> 48]; }
        int p = (int)lrint(x), q = (int)lrint(-y); p = p > 511 ? 511 : p < -512 ? -512 : p; q = q > 511 ? 511 : q < -512 ? -512 : q;
        w[i] = ((uint32_t)p & 1023u) | ((uint32_t)q & 1023u) << 10; }
}
static bool crc_ok(const elrs_lora_decode_t *d, uint16_t expect) { return d->have_payload && elrs_ota4_solve_init(d->payload) == (int)expect; }
// The decoder as it was before elrs_weak.h, in the order of dual_worker.
static bool old_decode(int ny, const elrs_lora_cfg_t *cfg, uint16_t expect, elrs_lora_decode_t *d) {
    for (int pass = 0; pass < 2; pass++) {
        const int nd = elrs_lora_decode_timed_ch(ch, ny, 0, cfg, rp->tfix, pass ? rp->wide : rp->narrow, d);
        if (nd == 1 && !d->have_payload && elrs_ota4_fix_tail(d->payload, d->miss_bits, expect)) d->have_payload = true;
        if (nd == 1 && crc_ok(d, expect)) return true;
        if (pass && nd == 1) { elrs_lora_decode_t f = *d; if (elrs_lora_weak_fix(cfg, expect, &f)) { *d = f; return true; } }
    }
    return false;
}
static int noise_how[4];         // accepted noise: 1 plain, 2 corrected, 3 with a swap
static double run(const case_t *k, double snr, int packets, int sign, bool new, double *wrong) {
    int good = 0, bad = 0; const double amp = 40 * sqrt(2 * .05078) * pow(10, snr / 20); const elrs_lora_cfg_t cfg = {(uint8_t)rp->sf, (uint8_t)rp->cr, 8, false, 0, 0, false};
    double drift = 0, off = 0; int stick[4] = {500, 300, 512, 800}; const uint16_t base = (uint16_t)(rnd() & 0x3fff); weak_reset(); elrs_mirror = sign < 0;      // off: the receiver's error in the time of the next packet, us
    const int learn = 60;
    for (int i = -learn; i < packets; i++) {
        uint8_t p[8] = {0}; uint64_t v = 0; for (int c = 0; c < 4; c++) { stick[c] += (int)(normal() * k->move); if (stick[c] < 0) stick[c] = 0; if (stick[c] > 1023) stick[c] = 1023; v |= (uint64_t)stick[c] << (10 * c); }
        for (int b = 0; b < 5; b++) p[1 + b] = (uint8_t)(v >> (8 * b));
        p[6] = (uint8_t)rnd() & 127; const uint16_t expect = (uint16_t)((base ^ (unsigned)(i & 255)) & 0x3fff), crc = elrs_crc14(p, 7, expect); p[0] |= (uint8_t)(crc >> 8 << 2); p[7] = (uint8_t)crc;
        uint8_t code[40]; code[0] = code[1] = 1; const int n = 2 + encode_li_any(p, code + 2, rp->sf, rp->cr);
        const bool teach = i < 0; two = teach ? 0 : parts; const double late = k->late && !((i + learn) % k->late) ? 17 : 0; drift += .1 * normal() - .02 * drift;
        const double t0 = floor(off + uni()) + drift;            // the timer counts whole microseconds
        const case_t clean = {"", 0, 0, 0, 0, 0, 0, 0};
        record(code, n, (rp->aim + t0 - drift) * 1e-6, two ? 28640 : rp->ncap, teach ? &clean : k, teach ? 40 : amp, k->cfo, sign, late * 1e-6);
        fir_prepare(w, two ? 28640 : rp->ncap); elrs_lora_decode_t d = {0}; weak_rec_t rec = {ch, 0, 0, 0}; const int from = two * 40 + 1240;      // the second part starts when the first is filtered
        const int ny = rec.ny = fir_run(w, two ? two * 16 : rp->ncap, ch, 1700); if (two) { rec.gap = (float)from * 13 / 128; rec.ny2 = fir_run(w + from, 28640 - from > 16380 ? 16380 : 28640 - from, ch + 2 * ny, 1700); }
        for (int i = 0; i < 2 * (rec.ny + rec.ny2); i++) ch[i] *= 4;      // about the strongest signal the chip can have
        if (k->absent && !teach) weak_plain = (int64_t)(i + learn) * rp->us - 50000;          // always as if a packet had just been there: the first 100 ms after a loss
        const int how = new ? weak_decode(&rec, &cfg, rp->tfix, rp->narrow, rp->wide, expect, base, (int64_t)(i + learn) * rp->us, 1, &d) : old_decode(ny, &cfg, expect, &d); const bool got = how != 0;
        if (got) { const double e = d.t_sfd / 1.625 + rp->aim; off += (e < 0 ? ceil(e) : floor(e)) / 2; }
        if (!teach) { if (got && !memcmp(d.payload, p, 8)) good++; else if (got) { bad++; if (k->absent) noise_how[how]++; } }
    }
    *wrong += bad; return (double)good / packets;
}
int main(int argc, char **argv) {
    const int hz = argc > 1 ? atoi(argv[1]) : 250, packets = argc > 2 ? atoi(argv[2]) : 300, only = argc > 4 ? atoi(argv[4]) : -1; const bool new = argc > 3 && !strcmp(argv[3], "new");
    rp = &elrs_rates[hz == 500]; parts = argc > 6 ? atoi(argv[6]) : 0; for (int i = 0; i < 65536; i++) gauss[i] = (float)normal();
    const double limit = argc > 5 ? atof(argv[5]) : 99; double worst = -99;
    printf("%d Hz, %s decoder, %d packets per point\n", hz, new ? "new" : "old", packets);
    for (unsigned c = 0; c < sizeof cases / sizeof *cases; c++) { const case_t *k = &cases[c]; if (only >= 0 && only != (int)c) continue;
        for (int sign = 1; sign >= -1; sign -= 2) {
            printf("%-22s %s", k->name, sign > 0 ? "normal  " : "mirrored"); double wrong = 0, lost = 0, last = 0, x50 = 99, x90 = 99, ls = 0;
            if (k->absent) { const double g = run(k, 0, packets * 10, sign, new, &wrong); (void)g; printf("  accepted from noise: %.0f of %d (plain %d, corrected %d, swapped %d)\n", wrong, packets * 10, noise_how[1], noise_how[2], noise_how[3]); memset(noise_how, 0, sizeof noise_how); if (new && wrong > packets * 10 * .001) { printf("FAILED: too much noise accepted\n"); worst = 99; } continue; }
            for (double s = hz == 500 ? -8 : -12; s <= 4; s += 1) { const double r = run(k, s, packets, sign, new, &wrong); lost += (1 - r) * packets; printf(" %3.0f", 100 * r);
                if (last < .5 && r >= .5 && x50 > 50) x50 = ls + (.5 - last) / (r - last);
                if (last < .9 && r >= .9 && x90 > 50) x90 = ls + (.9 - last) / (r - last);
                last = r; ls = s; if (r > .995 && !k->burst_p) break; }
            printf("  | 50%% %.1f dB, 90%% %.1f dB, wrong %.0f of %.0f lost\n", x50, x90, wrong, lost);
            worst = x50 > worst ? x50 : worst;
            const double should = fabs(k->cfo) < 30e3 ? 0 : k->cfo * 1.024e-3; if (new && fabs(weak_retune() - should) > 40) { printf("FAILED: retune by %d, should be %.0f\n", weak_retune(), should); worst = 99; } }
    }
    return worst > limit;
}
