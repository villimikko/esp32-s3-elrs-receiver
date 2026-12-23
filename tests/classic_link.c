// SPDX-License-Identifier: GPL-3.0-or-later
// PC test, classic ESP32: how often noise passes for a packet, as dual_worker (elrs_cmd.h) checks them. The receiver's rules against noise after a loss
// (hold.h, README) are worked out from these numbers: expected 1.25 / 16384 per look (data 1, SYNC 1/4) and up to 7 / 16384 for the repeated decoding.
#define main chips_main
#include "chips_test.c"         // the signal generator
#undef main
static float gauss(void) { return (float)noise(); }
static bool fits(elrs_lora_decode_t *d, int nd, uint16_t base, uint16_t expect, uint8_t slot) {
    if (nd != 1) return false;
    if (!d->have_payload && elrs_ota4_fix_tail(d->payload, d->miss_bits, expect)) d->have_payload = true;
    if (!d->have_payload) return false;
    const int ini = elrs_ota4_solve_init(d->payload);
    return (d->payload[0] & 3) == 2 ? ini == base && d->payload[2] == slot : ini == expect;
}
// Search: recordings that start anywhere in a packet. The SFD must be found where it is, and nothing else may pass for one: a wrong one costs the search a tenth of a second.
static int sfd_test(int sf, int cr, double rms, int *all, int *wrong) {
    int found = 0; *all = *wrong = 0; const double T = (1 << sf) / 812500.0;
    for (int k = 0; k < 400; k++) {
        uint8_t p[8]; for (int i = 0; i < 8; i++) p[i] = (uint8_t)rand();
        const double sfd = packet(p, sf, cr, sf == 6 ? 14 : 12, -1, (rand() % 60 - 30) * 1e3, rms, 0); static int8_t b[32768];
        const int from = rand() % (int)((sfd + (sf == 6 ? 28 : 24) * T) * FS - 16384);
        for (int i = 0; i < 16380; i++) { b[2 * i] = (int8_t)lrint(20 * re[from + i]); b[2 * i + 1] = (int8_t)lrint(-20 * im[from + i]); }
        elrs_mirror = true; elrs_lora_cfg_t cfg = {(uint8_t)sf, (uint8_t)cr, 8, false, 0, 0, true}; elrs_lora_decode_t d; const double at = sfd - from / (double)FS;
        const bool in = at > 0 && at + 4.35 * T < 16380. / FS; *all += in;
        if (elrs_lora_decode_channel(b, 16380, 0, &cfg, &d, 1, NULL) == 1) { if (fabs(d.t_sfd / 1625e3 - at) < 10e-6) found += in; else ++*wrong; }
    }
    return found;
}
int main(int argc, char **argv) {
    const int tries = argc > 1 ? atoi(argv[1]) : 60000; int failed = 0;
    for (int m = 0; m < 6; m++) {
        const double rms = m % 3 == 0 ? .5 : m % 3 == 1 ? 1.5 : 2.2; const int sf = m < 3 ? 6 : 5, cr = m < 3 ? 8 : 6; int all, wrong; const int found = sfd_test(sf, cr, rms, &all, &wrong);
        const bool ok = found >= all * 9 / 10 && wrong < 15; failed += !ok;
        printf("%s  classic ESP32, %d Hz, search, noise %.1f: SFD found %d of %d, %d wrong ones\n", ok ? "ok    " : "FAILED", m < 3 ? 250 : 500, rms, found, all, wrong);
    }
    static const struct { int sf, cr, ny, tfix, narrow, wide; } rate[] = {{6, 8, 1650, -64, 24, 72}, {5, 6, 1030, -32, 12, 36}};
    for (unsigned m = 0; m < 2; m++) {
        elrs_lora_cfg_t cfg = {(uint8_t)rate[m].sf, (uint8_t)rate[m].cr, 8, false, 0, 0, false}; static float ch[2 * 1700]; int plain[2] = {0}, looks[2] = {0}, again = 0;
        for (int k = 0; k < tries; k++) {
            if (k % 16 == 0) for (int i = 0; i < 3400; i++) ch[i] = 100 * gauss(); else memmove(ch, ch + 2 * 97, sizeof ch - 2 * 97 * sizeof *ch);
            if (k % 16) for (int i = 3400 - 2 * 97; i < 3400; i++) ch[i] = 100 * gauss();
            elrs_lora_decode_t d; const uint16_t base = 0x1234; const uint8_t slot = (uint8_t)k; const uint16_t expect = base ^ slot;
            bool got = fits(&d, elrs_lora_decode_timed_ch(ch, rate[m].ny, 4e6f, &cfg, rate[m].tfix, rate[m].narrow, &d), base, expect, slot);
            // odd slots: second look as after a silence, even ones: as while packets arrive (late ones only), with the repeated decoding
            const int w = rate[m].wide, n = rate[m].narrow, late = !(k & 1); looks[late]++;
            if (!got) got = fits(&d, elrs_lora_decode_again_ch(ch, rate[m].ny, 4e6f, &cfg, rate[m].tfix + late * (w - n) / 2, late ? (w + n) / 2 : w, &d), base, expect, slot);
            if (got) plain[late]++; else if (late && elrs_lora_weak_fix(&cfg, expect, &d)) again++;
        }
        const double a = 16384. * plain[1] / looks[1], b = 16384. * again / looks[1], c = 16384. * plain[0] / looks[0]; const bool ok = a < 7 && b < 15 && c < 7; failed += !ok;
        printf("%s  classic ESP32, %d Hz, noise that fits, of 16384 slots: %.1f and %.1f by repeated decoding while packets arrive, %.1f after a silence (%d slots)\n",
               ok ? "ok    " : "FAILED", m ? 500 : 250, a, b, c, tries);
    }
    return failed != 0;
}
