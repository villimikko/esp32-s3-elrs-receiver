// SPDX-License-Identifier: GPL-3.0-or-later
// PC test of the ESP32-C3 receiver loop (c3run.h) with a made-up radio: a transmitter hops through the channels, recordings are made from it with noise, and a
// clock runs on by what the chip needs for each step. Checks first lock, return after a loss, change of rate, failsafe, and that only sent values come out.
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#define NOTRACE __attribute__((no_instrument_function))
#include "c3lora.h"
#include "c3find.h"
#include "rcout.h"
#include "telemetry.h"
static uint64_t cycles;                                             // 160 MHz
static NOTRACE uint32_t CYC(void) { cycles += 20; return (uint32_t)cycles; }
static NOTRACE int64_t esp_timer_get_time(void) { return (int64_t)(cycles / 160); }
unsigned elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
static uint32_t bank[32768]; static uint32_t box[2048], c3_rec0; static int tuned;
#define IQ_BUFFER (bank + 16384)
static int gain_code; static uint32_t c3_power;
#include "c3work.h"
NOTRACE void __cyg_profile_func_enter(void *f, void *from) { (void)from; if (f == (void *)lora_fft) cycles += L_N == 64 ? 103 * 160 : 48 * 160; if (f == (void *)fine_symbol) cycles += L_N == 64 ? 85 * 160 : 40 * 160; if (f == (void *)fine_round) cycles += 330 * 160; if (f == (void *)find_energy) cycles += 80 * 160; }
NOTRACE void __cyg_profile_func_exit(void *f, void *from) { (void)f; (void)from; }
static void gain_apply(void) { cycles += 3200; }
static fine_mem_t fine_store;
static uint8_t c3_seq[240]; static int c3_seed; static uint8_t c3_u4 = 0x51, c3_u5;
static history_t H; static struct { int mode; uint32_t launch; } T; static bool c3_ours(int n) { (void)n; return false; } static bool c3_plan(int n) { (void)n; return false; } static void c3_turnaround(uint32_t t, int c) { (void)t; (void)c; }
#define UNIT(u) ((int32_t)((int64_t)(u) * 80 / 13))
#define HOME 50
static bool c3_good(const lora_pkt_t *o) { return (o->p[0] & 3) == 2 ? false : ((o->init ^ c3_seed) & 0x3f00) == 0; }
static void c3_hop(int ch) { tuned = ch; cycles += 70 * 160; }
static void c3_reply_reset(int rate) { memset(&H, 0, sizeof H); H.model = 255; H.sync_slot = H.rc_slot = H.last_slot = -1; rp = &elrs_rates[rate == 500]; }
static void c3_record(const uint8_t *p, int slot, int idx) { record_frame(&H, p, slot, esp_timer_get_time(), (unsigned)c3_seed, c3_u4, c3_u5, idx, -60, 20, 0); }
#define c3_box(in, out, n, step) (cycles += (uint64_t)(n) * 59, c3_box(in, out, n, step))
static void c3_filter(unsigned n, int step, int b) { uint32_t *const out = b ? box : IQ_BUFFER; c3_box(b ? IQ_BUFFER : IQ_BUFFER - 16384, out, (int)n / 8, step); L_buf = out; L_n = (int)n / 8; }

// The transmitter: packet k starts at t0 + k * interval; slot number and place in the hop sequence run on from n0, i0.
static struct { bool on; int rate, n0, i0, next; double t0, amp, offset, ghost; long sent; } X;
static double air_noise = 20; static float noise_tab[65536], sine[4096];
static double tx_interval(void) { return 160e6 / X.rate * (1 + 4e-6); }
static void tx_packet(long k, uint8_t *p, int *ch) {
    const long n = X.n0 + k, hop = (n >> 2) - (X.n0 >> 2); const int idx = (int)((X.i0 + hop) % 240); uint8_t b[7]; *ch = c3_seq[idx];
    const bool sync = *ch == 40 && (n & 3) == 1; memset(p, 0, 8);
    if (sync) { p[0] = 2; p[1] = (uint8_t)idx; p[2] = (uint8_t)n; p[3] = (uint8_t)((X.next ? X.next : X.rate) == 500 ? 29 : 27); p[4] = 1 << 1; p[5] = c3_u4; p[6] = c3_u5; }
    else { const uint64_t v = (uint64_t)((n & 63) + 400) * 0x40100401ull; for (int i = 0; i < 5; i++) p[1 + i] = (uint8_t)(v >> (8 * i)); p[6] = 0; }        // all sticks: 400 + slot number
    memcpy(b, p, 7); const unsigned c = elrs_crc14(b, 7, (unsigned)c3_seed ^ (sync ? 0u : (unsigned)n & 255u)); p[0] |= (uint8_t)((c >> 8) << 2); p[7] = (uint8_t)c;
}
static bool c3_rec(uint32_t t0, unsigned n, int b) {
    while ((int32_t)((uint32_t)cycles - t0) < 0) cycles += (uint32_t)(t0 - (uint32_t)cycles);
    c3_rec0 = (uint32_t)cycles; const double from = (double)cycles; const uint64_t done = cycles + n * 10u; uint32_t *w = bank + (b ? 16384 : 0); static float re[16400], im[16400]; unsigned z = (unsigned)rand();
    for (unsigned i = 0; i < n; i++) { z = z * 1664525u + 1013904223u; re[i] = noise_tab[z >> 16]; im[i] = noise_tab[z & 65535]; }
    if (X.on) for (long k = (long)floor((from - X.t0) / tx_interval()), e = k + 1; k <= e; k++) {
        if (k < 0) continue;
        uint8_t p[8], code[80]; int ch, m = 0; tx_packet(k, p, &ch); const int sf = X.rate == 500 ? 5 : 6; int away = ch - tuned; const bool ghost = abs(abs(away) - 16) <= 7; if (ghost) away -= away > 0 ? 16 : -16; if (abs(away) > 7) continue;       // sampling at 16 MS/s: also heard 16 channels away
        while (m < (sf == 6 ? 14 : 12)) code[m++] = 0;
        code[m++] = 8; code[m++] = 16; code[m++] = 200; code[m++] = 200; code[m++] = 201; code[m++] = 1; code[m++] = 1; m += encode_li_any(p, code + m, sf, sf == 6 ? 8 : 6);
        const double S = (1 << sf) / 812500.0 * 16e6; double t = (X.t0 + (double)k * tx_interval() - from) / 10, ph = 0;      // in samples
        for (int s = 0; s < m; s++) {
            const double len = code[s] == 201 ? S / 4 : S, at = code[s] >= 200 ? 0 : (double)code[s] / (1 << sf);
            for (long i = t < 0 ? 0 : (long)ceil(t); i < (long)n && i < t + len; i++) {
                const double x = ((double)i - t) / S + at, f = .8125 / 16 * (x - floor(x) - .5) * (code[s] >= 200 ? -1 : 1) * (L_mirror ? -1 : 1) + away / 16. + X.offset / 16e6; ph += f; ph -= floor(ph);
                const int a = (int)(ph * 4096) & 4095; re[i] += (float)(ghost ? X.amp * X.ghost : X.amp) * sine[(a + 1024) & 4095]; im[i] += (float)(ghost ? X.amp * X.ghost : X.amp) * sine[a];
            }
            t += len;
        }
    }
    for (unsigned i = 0; i < n; i++) { int a = (int)lrintf(re[i]), c = (int)lrintf(im[i]); a = a > 511 ? 511 : a < -511 ? -511 : a; c = c > 511 ? 511 : c < -511 ? -511 : c; w[i] = ((uint32_t)a & 1023u) | ((uint32_t)c & 1023u) << 10; }
    for (uint64_t was = 0; cycles < done && was != cycles;) { was = cycles; c3_work((int32_t)(done - cycles)); }        // error correction of the packet before
    if (cycles < done) cycles = done;
    cycles += 100; return true;
}
#include "c3run.h"
static unsigned wrong, last_sticks; static uint32_t stop_at, quiet_max, last_control;
static bool run_pump(void) {
    const uint32_t now = run_ms(); cycles += 3000; run_clock(now);
    if (R.sticks != last_sticks) {
        last_sticks = R.sticks; const long k = lround(((double)cycles - X.t0) / tx_interval()); bool good = false;
        for (long j = k - 3; j <= k; j++) { uint8_t p[8]; int ch; uint16_t c[16]; tx_packet(j, p, &ch); memcpy(c, R.chan, sizeof c); channels_unpack(p, 0, false, c); good |= !memcmp(c, R.chan, 8); }
        wrong += !good; if (now - last_control > quiet_max) quiet_max = now - last_control;
        last_control = now;
    }
    if ((int32_t)(now - stop_at) >= 0) R.stop = true;
    return !R.stop;
}
static void run_for(int ms) { stop_at = run_ms() + (uint32_t)ms; R.stop = false; while (!R.stop) run_turn(); R.stop = false; }
static bool until_lock(int ms) { const uint32_t end = run_ms() + (uint32_t)ms; const unsigned l = R.locks + R.back; while (R.locks + R.back == l && (int32_t)(run_ms() - end) < 0) { stop_at = run_ms() + 60000; if (R.state == 1) return true; run_turn(); } R.stop = false; return R.state == 1; }
static void tx_start(int rate, double snr) { X.on = true; X.rate = rate; X.next = 0; X.n0 = rand() & 255; X.i0 = rand() % 240; X.t0 = (double)cycles + rand() % 640000; X.amp = air_noise * sqrt(2 * .8125 / 16) * pow(10, snr / 20); X.offset = rand() % 60000 - 30000; }
static int failed; static void check(bool ok, const char *s) { printf("%s  ESP32-C3 receiver: %s\n", ok ? "ok    " : "FAILED", s); failed += !ok; }
static void link_number(void) {                                     // any link, both kinds; the hop sequence as ExpressLRS makes it has channel 40 at every 80th place
    c3_u5 = (uint8_t)rand(); L_mirror = !(c3_u5 & 1); c3_seed = (((int)c3_u4 << 8 | c3_u5) ^ 0x0400) & 0x3fff;
    for (int i = 0; i < 240; i++) c3_seq[i] = (uint8_t)(i % 80 == 0 ? 40 : i % 80 == 40 ? 0 : i % 80);
    for (int i = 0; i < 240; i++) if (i % 80) { const int j = i / 80 * 80 + rand() % 79 + 1; const uint8_t t = c3_seq[i]; c3_seq[i] = c3_seq[j]; c3_seq[j] = t; }
}
static void fresh(void) { memset(&R, 0, sizeof R); memset(find_floor, 0, sizeof find_floor); R.at.rate = 250; R.up_ms = R.since = R.last_ms = run_ms(); link_number(); last_sticks = 0; }
int main(void) {
    FM = &fine_store; c3_agc = true;
    X.ghost = getenv("GHOST") ? atof(getenv("GHOST")) : .1;       // 20 dB weaker
    char s[200]; srand(5); for (int i = 0; i < 65536; i++) { const double u = (rand() + 1.) / (RAND_MAX + 2.), v = (rand() + 1.) / (RAND_MAX + 2.); noise_tab[i] = (float)(air_noise * sqrt(-2 * log(u)) * cos(2 * M_PI * v)); }
    for (int i = 0; i < 4096; i++) sine[i] = (float)sin(2 * M_PI * i / 4096);
    static const struct { int rate; double snr; int limit; } first[] = {{250, 34, 400}, {500, 34, 400}, {250, 0, 2500}, {500, 2, 1500}, {250, -4, 12000}};
    for (unsigned m = 0; m < 5; m++) {
        int sum = 0, worst = 0, ok = 0, n = m < 2 ? 12 : 8;
        for (int k = 0; k < n; k++) { X.on = false; fresh(); run_for(30); const uint32_t t = run_ms(); tx_start(first[m].rate, first[m].snr); ok += until_lock(30000) && rp->hz == first[m].rate; const int d = (int)(run_ms() - t); sum += d; if (d > worst) worst = d; }
        snprintf(s, sizeof s, "first lock at %d Hz, %+.0f dB: %d of %d, mean %d ms, longest %d ms", first[m].rate, first[m].snr, ok, n, sum / n, worst); check(ok == n && sum / n < first[m].limit, s);
    }
    for (int rate = 250; rate <= 500; rate += 250) {
        int hold = 0, again = 0, worst = 0, worst2 = 0; unsigned got = 0, late = 0; wrong = 0; const int n = 6;
        for (int k = 0; k < n; k++) {
            X.on = false; fresh(); tx_start(rate, 15); if (!until_lock(20000)) { failed++; continue; }
            run_for(1500); const unsigned g = R.packets, l = R.late; run_for(1000); got += R.packets - g; late += R.late - l;
            const unsigned back = R.back, fs = R.failsafes; const double a = X.amp; X.amp = 0; run_for(2000 + 1500 * k); const bool safe = !R.ok && R.failsafes == fs + 1; X.amp = a;       // nothing for 2 to 9.5 s, then the old link
            uint32_t t = run_ms(); until_lock(3000); int d = (int)(run_ms() - t); hold += safe && R.back == back + 1; if (d > worst) worst = d;
            run_for(500); X.on = false; run_for(1000); t = run_ms(); tx_start(rate, 15); until_lock(5000); d = (int)(run_ms() - t); again += R.state == 1; if (d > worst2) worst2 = d;       // the transmitter restarts
            run_for(1500);
        }
        snprintf(s, sizeof s, "%d Hz: %u packets/s, %u late; back after a loss %d of %d in at most %d ms, after a restart %d of %d in at most %d ms, %u wrong values", rate, got / n, late, hold, n, worst, again, n, worst2, wrong);
        check(got / n >= (unsigned)rate * 93 / 100 && hold == n && again == n && worst < 150 && worst2 < 1500 && !wrong, s);
    }
    for (int from = 250; from <= 500; from += 250) {
        int ok = 0, worst = 0; const int n = 5; wrong = 0;
        for (int k = 0; k < n; k++) {
            X.on = false; fresh(); tx_start(from, 15); until_lock(20000); run_for(1500); X.next = 750 - from; run_for(1500);        // SYNC packets name the new rate while the old one goes on
            const bool stayed = R.state == 1 && rp->hz == from; const uint32_t t = run_ms(); tx_start(750 - from, 15); while (rp->hz == from && run_ms() - t < 5000) { stop_at = run_ms() + 200; run_turn(); R.stop = false; } until_lock(5000);
            const int d = (int)(run_ms() - t); ok += stayed && R.changes == 1 && R.state == 1 && rp->hz == 750 - from; if (d > worst) worst = d;
        }
        snprintf(s, sizeof s, "change from %d to %d Hz: %d of %d, at most %d ms", from, 750 - from, ok, n, worst); check(ok == n && worst < 1500 && !wrong, s);
    }
    X.on = false; fresh(); run_for(60000); snprintf(s, sizeof s, "60 s of noise: %u locks, %u control packets, %u recordings of a supposed packet", R.locks, R.sticks, R.catches); check(!R.locks && !R.sticks, s);
    // the gate alone: with the last packet in slot 0
    gate_t g = {.open = true, .have = true}; uint8_t p[8] = {0}, q[8] = {0, 0, 2}; bool ok = !gate_packet(&g, 6, false, p) && gate_packet(&g, 9, false, p) && gate_packet(&g, 10, true, p);
    ok &= !gate_packet(&g, 11, true, q) && !gate_packet(&g, 11, false, q) && gate_packet(&g, 12, false, q) && !gate_packet(&g, 13, false, p) && gate_packet(&g, 14, false, q);
    q[6] = 128; ok &= !gate_packet(&g, 15, true, q) && !gate_packet(&g, 15, false, q) && gate_packet(&g, 16, false, q) && !gate_packet(&g, 30, true, q); check(ok, "one packet after a loss, one jump and doubtful repairs do not count");
    unsigned passed = 0; for (int k = 0; k < 2000000; k++) { gate_t z = {.open = true, .have = true, .p = {0, 0, 2, 8, 32, 128}}; for (int i = 1; i < 8; i++) p[i] = (uint8_t)rand(); p[0] = 0; passed += gate_packet(&z, 1, false, p); }      // sticks in the middle
    snprintf(s, sizeof s, "random contents with a right checksum pass once in %u", passed ? 2000000 / passed : 0); check(passed && 2000000 / passed > 180, s);
    // serial frames
    uint8_t f[64]; uint16_t ch[16]; for (int k = 0; k < 16; k++) ch[k] = (uint16_t)(172 + 100 * k); const link_info_t l = {-73, 97, 8, 27, 3};
    ok = frame_channels(ch, &l, f) == 26 && f[0] == 0xC8 && f[1] == 24 && f[2] == 0x16 && crsf_crc8(f + 2, 24) == 0; for (int k = 0; k < 14; k++) { int v = 0; for (int b = 0; b < 11; b++) v |= (f[3 + (11 * k + b) / 8] >> ((11 * k + b) & 7) & 1) << b; ok &= v == ch[k]; }
    ok &= frame_link(&l, f) == 14 && f[2] == 0x14 && f[3] == 73 && f[5] == 97 && crsf_crc8(f + 2, 12) == 0 && frame_sbus(ch, true, f) == 25 && f[0] == 0x0F && f[23] == 4 && f[24] == 0; check(ok, "CRSF and SBUS frames");
    return failed != 0;
}
