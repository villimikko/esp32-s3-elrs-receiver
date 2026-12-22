// SPDX-License-Identifier: GPL-3.0-or-later
// PC tests: packets made with the transmit code (40 MS/s), brought to the receiver's 1.625 MS/s with noise, then decoded with the receive code.
#define ELRS_SLOW_HOST
#define ELRS_FLRC_WAVE
#include <stdio.h>
#include "elrs_flrc.h"
#include "elrs_wave.h"
#include "demo_text.h"
#include <complex.h>                    // last: its I would clash with a name in the decoder

enum { AIR = 2000000, OUT = 60000, LORA_TRIES = 20, FLRC_TRIES = 200 };
static uint32_t table[WAVE_TURN], wave[20000];
static double complex air[AIR];
static int16_t rx[2 * OUT];
static int failed;

static void check(bool ok, const char *what) { printf("%s  %s\n", ok ? "ok    " : "FAILED", what); failed += !ok; }
static double noise(void) {
    const double u = (rand() + 1.) / (RAND_MAX + 2.), v = (rand() + 1.) / (RAND_MAX + 2.);
    return sqrt(-2 * log(u)) * cos(2 * M_PI * v);
}
static double complex sample(uint32_t w) { const int i = (int32_t)(w << 22) >> 22, q = (int32_t)(w << 12) >> 22; return i + I * q; }
// 40 to 1.625 MS/s through a windowed sinc (0.55 MHz), with a frequency offset and noise. Returns the number of samples.
static int receive(int n, double offset, double rms) {
    int m = 0;
    for (double t = 0; t < n && m < OUT; t += 40 / 1.625, m++) {
        double complex sum = 0; double weight = 0;
        for (int k = -60; k <= 60; k++) {
            const int j = (int)t + k; const double x = (j - t) * 2 * .55 / 40;
            const double h = (x == 0 ? 1 : sin(M_PI * x) / (M_PI * x)) * (.5 + .5 * cos(M_PI * (j - t) / 61.5));
            weight += h; if (j >= 0 && j < n) sum += air[j] * h * cexp(2 * I * M_PI * offset * j / 40e6);
        }
        sum *= 60 / weight; rx[2 * m] = (int16_t)(creal(sum) + rms * noise()); rx[2 * m + 1] = (int16_t)(cimag(sum) + rms * noise());
    }
    return m;
}
// Puts the symbols on the air as slow_reply.h plays them: `play` samples of each symbol, then a gap. Returns the length; *start: first down-chirp.
static int send_lora(const uint8_t *p, int sf, int bytes, int play, int *start) {
    int16_t code[WAVE_CODES]; const int n = wave_codes(p, bytes, sf, 8, 12, code), period = wave_period(sf), lead = 20000;
    int quarters = 0; *start = 0; memset(air, 0, sizeof air);
    for (int k = 0; k < n; k++) {
        if (code[k] == WAVE_QUARTER) { quarters++; continue; }
        const int at = lead + (int)((double)quarters * (640 << sf) / 52), o = wave_offset(code[k]); quarters += 4;
        int a = (period + 4 - o) & ~7; if (a > play) a = play;
        int rest = (o + a - period + 2) & ~3; if (rest < 0) rest = 0;
        for (int i = 0; i < play; i++) {
            const double complex z = sample(wave[i < a ? o + i : rest + i - a]);
            air[at + i] = code[k] == WAVE_DOWN ? conj(z) : z;
        }
        if (code[k] == WAVE_DOWN && !*start) *start = at;
    }
    return lead + quarters * (640 << sf) / 52 + 4000;
}
static void test_lora(void) {
    static const struct { int sf, bytes, play; const char *name; } mode[] = {
        {5, 13, 800, "333 Hz Full (SF5, 13 bytes)"}, {7, 8, 4400, "150 Hz (SF7, 8 bytes)"},
        {7, 13, 4400, "100 Hz Full (SF7, 13 bytes)"}, {8, 8, 9600, "50 Hz (SF8, 8 bytes)"},
    };
    for (unsigned m = 0; m < sizeof mode / sizeof *mode; m++) {
        const int sf = mode[m].sf, bytes = mode[m].bytes; const slow_fmt_t format = {sf, 8, bytes}; int good = 0, wrong = 0;
        wave_chirp(wave, wave_period(sf) + 4, sf, table);
        for (int k = 0; k < LORA_TRIES; k++) {
            uint8_t p[13]; int start; for (int i = 0; i < 13; i++) p[i] = (uint8_t)rand();
            const int n = receive(send_lora(p, sf, bytes, mode[m].play, &start), -150e3, 150);
            slow_out_t o; const int first = (int)(start / 40. * 1.625) + 9 * (2 << sf) / 4;       // first symbol after the 2.25 down-chirps
            if (slow_decode(rx, n, &format, first + 3, 24, &o)) { if (memcmp(o.p, p, (size_t)bytes)) wrong++; else good++; }
        }
        char s[120]; snprintf(s, sizeof s, "%s: %d of %d packets, %d wrong", mode[m].name, good, LORA_TRIES, wrong); check(good == LORA_TRIES, s);
    }
}
static void test_flrc(void) {
    for (unsigned l = 0; l < 5; l++) {
        // any sync word, not a real link; its last two bits also take part in the first two code bits, so try all four combinations
        const uint32_t sync = 0x5A3C9614u + (l & 3); const int rms = l < 4 ? 150 : 600; flrc_init(sync);
        int good = 0, repaired = 0;
        for (int k = 0; k < FLRC_TRIES; k++) {
            uint8_t p[11], bits[FLRC_AIR_BITS]; for (int i = 0; i < 11; i++) p[i] = (uint8_t)rand();
            wave_flrc_bits(p, sync, bits); memset(air, 0, 30000 * sizeof *air);
            const int n = wave_flrc(wave, bits, -153e3f, table); for (int i = 0; i < n; i++) air[2000 + i] = sample(wave[i]);
            const int m = receive(n + 6000, 0, rms); flrc_out_t o;
            if (flrc_decode(rx, m, 60, 200, &o) && !memcmp(o.p, p, 11)) { good++; repaired += o.cost > 0; }
        }
        char s[120]; snprintf(s, sizeof s, "FLRC, sync ...%u%u, noise %d: %d of %d packets, %d of them repaired", (unsigned)sync >> 1 & 1, (unsigned)sync & 1, rms, good, FLRC_TRIES, repaired);
        check(l < 4 ? good == FLRC_TRIES && !repaired : good >= FLRC_TRIES * 9 / 10 && repaired, s);
    }
}
static void test_checksum(void) {
    uint8_t p[13]; bool ok = true;
    for (int k = 0; k < 1000; k++) {
        const uint16_t start = (uint16_t)rand(); for (int i = 0; i < 11; i++) p[i] = (uint8_t)rand();
        const uint16_t c = slow_crc16(p, 11, start); p[11] = (uint8_t)c; p[12] = (uint8_t)(c >> 8); ok &= slow_crc16_init(p) == start;
    }
    check(ok, "13-byte packets: start value found from the checksum");
}
// The transmitter's side as in ExpressLRS (StubbornReceiver): pieces 1, 2, ... in order, 0 ends the message but is never accepted first.
static struct { uint8_t data[64]; int len, next; bool done; } tx;
static bool tx_piece(unsigned number, const uint8_t *data, int size) {
    if (number ? (int)number != tx.next : tx.next <= 1) return false;
    memcpy(tx.data + tx.len, data, (size_t)size); tx.len += size; tx.next++; tx.done = !number; return true;
}
static bool deliver(int size) {
    tx.len = 0; tx.next = 1; tx.done = false; const int parts = msg_parts(size);
    for (int k = 0; k < parts; k++) {
        uint8_t piece[10] = {0}; const unsigned number = k < parts - 1 ? (unsigned)k + 1 : 0;       // as in combo.h
        msg_part(number, size, piece); if (!tx_piece(number, piece, size)) return false;
    }
    return tx.done && tx.len >= msg_len && tx.data[0] == 0xC8 && tx.data[1] == msg_len - 2 && crsf_crc8(tx.data + 2, tx.data[1]) == 0;
}
static void test_text(void) {
    static const char *const list[] = {"HELLO YOUTUBE|NO LORA CHIP|% PACKETS/S", "HI", "A|", "|", "EXACTLY15CHARS!", "MUCH LONGER THAN THE FIELD|OK", "%%%%"};
    for (int size = 5; size <= 10; size += 5) {
        bool ok = true;
        for (unsigned l = 0; l < sizeof list / sizeof *list; l++) {
            strcpy(msg_list, list[l]); msg_turn = 0; for (int k = 0; k < 30; k++) { msg_next(k * 12345); ok &= deliver(size); }
        }
        check(ok, size == 5 ? "demo texts in 5-byte pieces" : "demo texts in 10-byte pieces");
    }
    strcpy(msg_list, "HI|% PACKETS/S"); msg_turn = 0; bool ok = true;
    for (int k = 0; k < 7; k++) {
        msg_next(234); ok &= deliver(10);
        if (k < 6) ok &= tx.data[2] == 0x21 && !strcmp((char *)tx.data + 3, k < 3 ? "HI" : "234 PACKETS/S"); else ok &= tx.data[2] == 0x08 && tx.data[4] == 84 && tx.data[10] == 77;
    }
    check(ok, "each text three times, then the battery value");
}
int main(void) {
    srand(3); wave_turn(table, 32, 0, 0, 0, 0);
    test_text(); test_checksum(); test_lora(); test_flrc();
    printf(failed ? "%d FAILED\n" : "all passed\n", failed); return failed != 0;
}
