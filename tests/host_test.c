// SPDX-License-Identifier: GPL-3.0-or-later
// PC tests: packets made with the transmit code (40 MS/s), brought to the receiver's 1.625 MS/s with noise, then decoded with the receive code.
#define ELRS_SLOW_HOST
#define ELRS_FLRC_WAVE
#include <stdio.h>
#include "elrs_flrc.h"
#include "elrs_wave.h"
#include "crsf_frame.h"
#include "serial_frames.h"
#include "joystick_report.h"
#include "receiver_menu.h"
#include "hott.h"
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
// 13-byte packets, packed here as ELRS does: every channel must come back within one step of 2, in turns of 4.
static void test_full(void) {
    int bad = 0;
    for (int run = 0; run < 2000; run++) {
        uint16_t v[16], ch[16] = {0}; for (int k = 0; k < 16; k++) v[k] = (uint16_t)(rand() % 1985);
        const bool sixteen = run & 1; const int arm = rand() & 1, power = rand() % 8 + 1;
        for (int aux = 0; aux < 2; aux++) {
            uint8_t p[13] = {(uint8_t)(arm << 7 | aux << 6 | (power - 1) << 3)}; const int low = sixteen && aux ? 8 : 0, high = sixteen ? low + 4 : aux ? 8 : 4;
            for (int c = 0; c < 8; c++) for (int b = 0; b < 10; b++) if ((v[c < 4 ? low + c : high + c - 4] >> 1) >> b & 1) { const int at = (c < 4 ? 8 : 48) + 10 * (c & 3) + b; p[at / 8] |= (uint8_t)(1 << (at & 7)); }
            bad += channels_full(p, sixteen, ch) != power;
        }
        for (int k = 0; k < (sixteen ? 16 : 12); k++) bad += ch[k] != (v[k] & ~1);
        if (!sixteen) bad += (ch[13] > 992) != arm;
    }
    check(!bad, "8, 12 and 16 channels in 13-byte packets");
    static const int in[7] = {191, 511, 831, 992, 1151, 1471, 1792}; bad = 0; for (int k = 0; k < 7; k++) bad += team_position(in[k]) != k + 1;
    check(!bad, "team race positions");
}
// The settings menu, asked as the radio's script does. Values: 100 + id, or in range; menu.py reads the printed entries.
static int menu_values[M_END], menu_n; static uint8_t menu_out_f[64];
static int menu_get(int id) { return menu_values[id]; }
static bool menu_hidden(int id) { return id == M_TARGET; }
static bool menu_set(int id, int v) { menu_values[id] = v; return true; }
static void menu_send(const uint8_t *f, int n) { memcpy(menu_out_f, f, (size_t)n); menu_n = n; }
static bool ask(uint8_t type, const uint8_t *b, int n) {
    uint8_t c[60] = {0xEC, 0xEA}, f[64]; memcpy(c + 2, b, (size_t)n); const int len = frame_crsf(type, c, n + 2, f); menu_n = 0; menu_message(f, len);
    return menu_n > 5 && menu_n <= 64 && menu_out_f[1] == menu_n - 2 && menu_out_f[3] == 0xEA && menu_out_f[4] == 0xEC && crsf_crc8(menu_out_f + 2, (unsigned)menu_n - 3) == menu_out_f[menu_n - 1];
}
static void print_menu(void) {
    for (int k = 0; k < M_END; k++) menu_values[k] = menu[k].lo;
    menu_values[M_MODEL] = 7;
    uint8_t none[1] = {0}; if (ask(0x28, none, 0)) { printf("device "); for (int i = 5; i < menu_n - 1; i++) printf("%02x", menu_out_f[i]); printf("\n"); }
    for (int round = 0; round < 2; round++) for (int id = 0; id < M_END; id++) {
        printf("entry%d_%d ", round, id); int left = 1;
        for (uint8_t part = 0; left && part < 9; part++) { const uint8_t q[2] = {(uint8_t)id, part}; if (!ask(0x2C, q, 2) || menu_out_f[5] != id) { printf("??"); break; } left = menu_out_f[6]; for (int i = 7; i < menu_n - 1; i++) printf("%02x", menu_out_f[i]); }
        printf("\n");
        if (!round && id && menu[id].type != T_COMMAND) { const int v = menu[id].hi; const uint8_t w[3] = {(uint8_t)id, (uint8_t)(menu[id].type == T_U16 ? v >> 8 : v), (uint8_t)v}; ask(0x2D, w, menu[id].type == T_U16 ? 3 : 2); const uint8_t over[2] = {(uint8_t)id, (uint8_t)(v + 1)}; if (v < 255) ask(0x2D, over, 2); }
    }
    const uint8_t click[2] = {M_BIND, 1}, query[2] = {M_BIND, 6}; ask(0x2D, click, 2); printf("bind %d", menu_step); ask(0x2D, query, 2); printf("%d\n", menu_step);
}
static void print_frame(const char *name, const uint8_t *f, int n) { printf("%s ", name); for (int i = 0; i < n; i++) printf("%02x", f[i]); printf("\n"); }
static int print_frames(void) {
    uint16_t ch[16]; for (int k = 0; k < 16; k++) ch[k] = (uint16_t)(172 + k * 109); const link_info_t l = {-73, 97, 8, 27, 3}; uint8_t f[80], seq = 7;
    print_frame("crsf", f, frame_channels(ch, &l, false, f)); print_frame("crsf16", f, frame_channels(ch, &l, true, f)); print_menu(); print_frame("link", f, frame_link(&l, f)); print_frame("sbus", f, frame_sbus(ch, true, false, false, f)); print_frame("sbusfs", f, frame_sbus(ch, false, true, false, f));
    print_frame("dji", f, frame_sbus(ch, false, false, true, f)); print_frame("sumd", f, frame_sumd(ch, false, f)); print_frame("mavrc", f, mavlink_channels(&seq, 255, 1, ch, f)); print_frame("osd", f, frame_displayport(150, true, f)); { static const char t[] = "$GPVTG,084.4,T,077.8,M,022.4,N,041.5,K*4A\r\n$GPGGA,12$GPGGA,123519,4807.038,N,01131.000,W,1,08,0.9,545.4,M,46.9,M,,*54\r\n$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47\r\n"; static gps_t gps; for (const char *c = t; *c; c++) { const int n = gps_byte(&gps, *c, f); if (n) print_frame("gps", f, n); } }
    // HoTT answers of an electric and a GPS module between other bytes, values as in frames.py; and one with a wrong sum
    static hott_t h; uint8_t a[45] = {0x7C, 0x8E}; for (int k = 0; k < 14; k++) a[6 + k] = (uint8_t)(180 + k);
    a[20] = 74; a[22] = 75; a[24] = 45; a[25] = 15; a[26] = 520 & 255; a[27] = 520 >> 8; a[28] = 123; a[30] = 148; a[32] = 77; a[34] = (30000 - 150) & 255; a[35] = (30000 - 150) >> 8; a[37] = 1234 & 255; a[38] = 1234 >> 8; a[41] = 36; a[43] = 0x7D;
    uint8_t gp[45] = {0x7C, 0x8A}; gp[6] = 42; gp[7] = 41; gp[10] = 4807 & 255; gp[11] = 4807 >> 8; gp[12] = 380 & 255; gp[13] = 380 >> 8; gp[14] = 1; gp[15] = 1131 & 255; gp[16] = 1131 >> 8; gp[21] = 510 & 255; gp[22] = 510 >> 8; gp[23] = 30000 & 255; gp[24] = 30000 >> 8; gp[26] = 9; gp[36] = 545 & 255; gp[37] = 545 >> 8; gp[43] = 0x7D;
    int seen = 0; for (int r = 0; r < 3; r++) { uint8_t *q = r == 1 ? gp : a; q[44] = 0; if (r == 2) q[30] = 99; for (int k = 0; k < 44; k++) q[44] += q[k]; if (r == 2) q[44]++; seen += hott_byte(&h, 0x80) >= 0; seen += hott_byte(&h, q[1]) >= 0; for (int k = 0; k < 45; k++) seen += hott_byte(&h, q[k]) >= 0; }
    for (int k = 0; k < HOTT_FRAMES; k++) { char name[8] = "hott0"; name[4] = (char)('0' + k); print_frame(name, f, hott_frame(&h, k, f)); }
    f[0] = (uint8_t)seen; print_frame("hottn", f, 1);
    print_frame("mavradio", f, mavlink_radio(&seq, 255, &l, 80, f)); return 0;
}
static void test_joystick(void) {
    uint16_t ch[CHANNELS]; for (int k = 0; k < CHANNELS; k++) ch[k] = 992;
    ch[0] = 172; ch[1] = 1811; ch[2] = 1811; ch[3] = 0; ch[4] = 1792; ch[7] = 2047; ch[8] = 1792; ch[9] = 191; ch[13] = 1792; ch[15] = 1811;
    joy_report_t r = joy_report(ch, false);
    check(sizeof r == 17 && r.axis[0] == 0 && r.axis[1] == JOY_MAX && r.axis[2] == JOY_MAX && r.axis[3] == 0 && r.axis[5] == 1024 && r.axis[7] == JOY_MAX && r.buttons == 0xA1, "USB joystick: axes, limits, buttons");
    r = joy_report(ch, true);
    check(r.axis[0] == 1024 && r.axis[1] == 1024 && r.axis[2] == 0 && r.axis[3] == 1024 && r.axis[4] == 0 && r.axis[7] == JOY_MAX && r.buttons == 0x81, "USB joystick: link lost");
}
int main(int argc, char **argv) {
    (void)argv; if (argc > 1) return print_frames();
    srand(3); wave_turn(table, 32, 0, 0, 0, 0, false);
    test_telemetry(); test_checksum(); test_channels(); test_serial(); test_full(); test_lora(true); test_lora(false); test_flrc(); test_joystick();
    printf(failed ? "%d FAILED\n" : "all passed\n", failed); return failed != 0;
}
