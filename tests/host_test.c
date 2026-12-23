// SPDX-License-Identifier: GPL-3.0-or-later
// PC tests: packets made with the transmit code (40 MS/s), brought to the receiver's 1.625 MS/s with noise, then decoded with the receive code.
#define ELRS_SLOW_HOST
#define ELRS_FLRC_WAVE
#include <stdio.h>
#include "elrs_flrc.h"
#include "elrs_wave.h"
#include "crsf_frame.h"
#include "serial_frames.h"
static void data_next(void) { data_demo(); }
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
static void test_lora(bool mirror) {
    static const struct { int sf, bytes, play; const char *name; } mode[] = {
        {5, 13, 800, "333 Hz Full (SF5, 13 bytes)"}, {7, 8, 4400, "150 Hz (SF7, 8 bytes)"},
        {7, 13, 4400, "100 Hz Full (SF7, 13 bytes)"}, {8, 8, 9600, "50 Hz (SF8, 8 bytes)"},
    };
    wave_turn(table, 32, 0, 0, 0, 0, mirror);
    for (unsigned m = 0; m < sizeof mode / sizeof *mode; m++) {
        const int sf = mode[m].sf, bytes = mode[m].bytes; const slow_fmt_t format = {sf, 8, bytes}; int good = 0, wrong = 0;
        wave_chirp(wave, wave_period(sf) + 4, sf, table);
        for (int k = 0; k < LORA_TRIES; k++) {
            uint8_t p[13]; int start; for (int i = 0; i < 13; i++) p[i] = (uint8_t)rand();
            const int n = receive(send_lora(p, sf, bytes, mode[m].play, &start), -150e3, 150);
            if (mirror) for (int i = 0; i < n; i++) rx[2 * i + 1] = (int16_t)-rx[2 * i + 1];      // as elrs_mirror16() does
            slow_out_t o; const int first = (int)(start / 40. * 1.625) + 9 * (2 << sf) / 4;       // first symbol after the 2.25 down-chirps
            if (slow_decode(rx, n, &format, first + 3, 24, &o)) { if (memcmp(o.p, p, (size_t)bytes)) wrong++; else good++; }
        }
        char s[120]; snprintf(s, sizeof s, "%s%s: %d of %d packets, %d wrong", mode[m].name, mirror ? ", mirrored" : "", good, LORA_TRIES, wrong); check(good == LORA_TRIES, s);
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
static struct { uint8_t data[80]; int len, next; bool done; } tx;
static bool tx_piece(unsigned number, const uint8_t *data, int size) {
    if (number ? (int)number != tx.next : tx.next <= 1) return false;
    memcpy(tx.data + tx.len, data, (size_t)size); tx.len += size; tx.next++; tx.done = !number; return true;
}
static bool deliver(int size) {
    tx.len = 0; tx.next = 1; tx.done = false; const int parts = data_parts(size);
    for (int k = 0; k < parts; k++) {
        uint8_t piece[10] = {0}; const unsigned number = k < parts - 1 ? (unsigned)k + 1 : 0;       // as in combo.h
        data_part(number, size, piece); if (!tx_piece(number, piece, size)) return false;
    }
    return tx.done && tx.len >= data_len && !memcmp(tx.data, data_frame, (size_t)data_len) && tx.data[0] == 0xC8 && tx.data[1] == data_len - 2 && crsf_crc8(tx.data + 2, tx.data[1]) == 0;
}
static void test_telemetry(void) {
    static const uint8_t battery[12] = {0xC8, 10, 0x08, 0, 84, 0, 0, 0, 0, 0, 77};
    data_next(); check(data_len == 12 && !memcmp(data_frame, battery, 11) && deliver(5) && deliver(10), "telemetry: battery frame, in 5- and 10-byte pieces");
    uint8_t contents[60]; bool ok = true; for (int k = 0; k < 60; k++) contents[k] = (uint8_t)rand();
    for (int n = 0; n <= 60; n++) { data_set(0x21, contents, n); ok &= deliver(5) && deliver(10); }
    check(ok, "telemetry: frames of every length arrive complete");
}
// Channels packed as an ELRS transmitter does, over 16 slots; every channel must come back within a step.
static void test_channels(void) {
    for (int hybrid = 0; hybrid < 2; hybrid++) {
        int bad = 0;
        for (int t = 0; t < 500; t++) {
            uint16_t us[CHANNELS] = {0}; int v[4], sw[7]; const int arm = rand() & 1; for (int k = 0; k < 4; k++) v[k] = rand() & 1023;
            for (int k = 0; k < 7; k++) sw[k] = hybrid ? k == 6 ? rand() % 16 : rand() % 6 : rand() % 64;
            for (int slot = 0; slot < 16; slot++) {
                uint8_t p[8] = {0}; uint64_t x = 0; for (int k = 0; k < 4; k++) x |= (uint64_t)v[k] << (10 * k);
                for (int k = 0; k < 5; k++) p[1 + k] = (uint8_t)(x >> (8 * k));
                if (hybrid) { const int k = slot % 7; p[6] = (uint8_t)(k == 6 ? 0x30 | sw[6] : k << 3 | sw[k]); }
                else { const int k = (slot % 8 + slot / 8) % 8; p[6] = (uint8_t)(k == 7 ? 5 : sw[k]); }
                p[6] |= (uint8_t)(arm << 7 | (rand() & 1) << 6); channels_unpack(p, (uint8_t)(slot + 32 * (t & 7)), hybrid, us);
            }
            for (int k = 0; k < 4; k++) bad += abs(crsf_us(us[k]) - (988 + v[k] * 1024 / 1023)) > 1;
            for (int k = 0; k < 7; k++) bad += abs(crsf_us(us[5 + k]) - (1000 + sw[k] * 1000 / (hybrid ? k == 6 ? 15 : 5 : 63))) > 1;
            bad += crsf_us(us[4]) != (arm ? 2000 : 1000);
        }
        check(!bad, hybrid ? "12 channels, Hybrid switches" : "12 channels, Wide switches");
    }
}
// Serial formats: the frames are printed for tests/frames.py, which decodes them on its own. Here: frames found in a noisy stream.
static void test_serial(void) {
    uint8_t f[64], s[8000]; int n = 0, sent = 0, got = 0; crsf_stream_t st = {0};
    for (int k = 0; k < 40; k++) {
        const int junk = rand() % 20; for (int i = 0; i < junk; i++) s[n++] = (uint8_t)rand();
        uint8_t b[60]; const int len = rand() % 58 + 1; for (int i = 0; i < len; i++) b[i] = (uint8_t)rand();
        const int m = frame_crsf(0x08, b, len, f); memcpy(s + n, f, (size_t)m); n += m; sent++;
        for (int i = 0; i < 64; i++) s[n++] = 0xFF;       // enough to end any false start
    }
    for (int i = 0; i < n; i++) got += crsf_byte(&st, s[i]) > 0;
    check(got == sent, "CRSF frames found between random bytes");
}
static void print_frame(const char *name, const uint8_t *f, int n) { printf("%s ", name); for (int i = 0; i < n; i++) printf("%02x", f[i]); printf("\n"); }
static int print_frames(void) {
    uint16_t ch[16]; for (int k = 0; k < 16; k++) ch[k] = (uint16_t)(172 + k * 109); const link_info_t l = {-73, 97, 8, 27, 3}; uint8_t f[80], seq = 7;
    print_frame("crsf", f, frame_channels(ch, &l, f)); print_frame("link", f, frame_link(&l, f)); print_frame("sbus", f, frame_sbus(ch, true, false, false, f)); print_frame("sbusfs", f, frame_sbus(ch, false, true, false, f));
    print_frame("dji", f, frame_sbus(ch, false, false, true, f)); print_frame("sumd", f, frame_sumd(ch, false, f)); print_frame("mavrc", f, mavlink_channels(&seq, 255, 1, ch, f)); print_frame("mavradio", f, mavlink_radio(&seq, 255, &l, 80, f)); return 0;
}
int main(int argc, char **argv) {
    (void)argv; if (argc > 1) return print_frames();
    srand(3); wave_turn(table, 32, 0, 0, 0, 0, false);
    test_telemetry(); test_checksum(); test_channels(); test_serial(); test_lora(true); test_lora(false); test_flrc();
    printf(failed ? "%d FAILED\n" : "all passed\n", failed); return failed != 0;
}
