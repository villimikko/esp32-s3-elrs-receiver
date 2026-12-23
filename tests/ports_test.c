// SPDX-License-Identifier: GPL-3.0-or-later
// PC test of the classic ESP32's channels and serial frames. "frames" prints them for random packets: run.sh builds this once with the ESP32-S3's code too
// (tested by host_test and frames.py) and both must print the same. Without it: the rule that keeps noise away from the outputs (trust_packet).
#include <stdio.h>
#include <stdlib.h>
#include "serial_frames.h"
#ifdef CHIP_S3
#define CHANNELS_FRAME(ch, l, f) frame_channels(ch, l, false, f)
#define SBUS_FRAME(ch, missed, f) frame_sbus(ch, missed, false, false, f)
#else
#define CHANNELS_FRAME(ch, l, f) frame_channels(ch, l, f)
#define SBUS_FRAME(ch, missed, f) frame_sbus(ch, missed, false, f)
#endif
static uint32_t seed = 1;
static unsigned rnd(void) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed; }
static void show(const uint8_t *f, int n) { for (int i = 0; i < n; i++) printf("%02x", f[i]); puts(""); }
static void frames(void) {
    uint16_t ch[CHANNELS] = {0};
    for (int k = 0; k < 4000; k++) {
        uint8_t p[8], f[64]; for (int i = 0; i < 8; i++) p[i] = (uint8_t)rnd();
        const link_info_t l = {-(int)(rnd() % 128), (int)(rnd() % 101), (int)(rnd() % 40) - 20, 27, (int)(rnd() % 8)};
        printf("%d ", channels_unpack(p, (uint8_t)k, k >= 2000, ch)); for (int c = 0; c < CHANNELS; c++) printf("%d ", crsf_us(ch[c]));
        show(f, CHANNELS_FRAME(ch, &l, f)); show(f, frame_link(&l, f)); show(f, SBUS_FRAME(ch, k & 1, f));
    }
}
#ifndef CHIP_S3
static void sticks(uint8_t p[8], const int v[4], bool arm) {
    uint64_t b = 0; for (int c = 0; c < 4; c++) b |= (uint64_t)v[c] << (10 * c);
    for (int i = 0; i < 5; i++) p[1 + i] = (uint8_t)(b >> (8 * i));
    p[0] = p[7] = 0; p[6] = arm ? 128 : 0;
}
static int check(bool ok, const char *what) { printf("%s  classic ESP32, %s\n", ok ? "ok    " : "FAILED", what); return !ok; }
static int trust(void) {
    int bad = 0; uint8_t p[8]; trust_t s = {0}; int64_t t = 1000000; const int mid[4] = {512, 512, 0, 512}, far[4] = {1023, 512, 1023, 512};
    sticks(p, mid, false); const bool first = trust_packet(&s, p, t), second = trust_packet(&s, p, t += 4000);
    bad += check(!first && second, "outputs: the first packet moves nothing, the second does");
    sticks(p, far, false); const bool jump = trust_packet(&s, p, t += 4000), again = trust_packet(&s, p, t += 4000);
    bad += check(!jump && again, "outputs: a jump of the sticks counts with the next packet");
    sticks(p, far, true); const bool arm = trust_packet(&s, p, t += 4000), arm2 = trust_packet(&s, p, t += 4000);
    bad += check(!arm && arm2, "outputs: so does the arm switch");
    const bool late = trust_packet(&s, p, t += 150000), late2 = trust_packet(&s, p, t += 4000);
    bad += check(!late && late2, "outputs: after a silence of 0.15 s two packets are needed");
    int held = 0; for (int k = 0; k < 1000; k++) { const int v = k % 100 < 50 ? k % 50 * 20 : 1000 - k % 50 * 20, w[4] = {v, 512, v, 512}; sticks(p, w, true); held += !trust_packet(&s, p, t += 4000); }
    bad += check(held <= 1, "outputs: a stick moved end to end in 0.2 s waits for nothing");
    // Noise after a loss: every slot fits the checksum with the chance of our decoder's most generous case (2 plain tries and 7 repairs of 1 in 16384 in the first 0.1 s, 2 later).
    enum { LOSSES = 2000000 }; int all = 0, moved = 0;
    for (int n = 0; n < LOSSES; n++) {
        sticks(p, mid, false); s = (trust_t){0}; t = 1000000; trust_packet(&s, p, t); trust_packet(&s, p, t += 4000);
        for (int k = 1; k <= 250; k++) {
            if (rnd() % 16384 >= (k <= 25 ? 9u : 2u)) continue;
            for (int i = 0; i < 8; i++) p[i] = (uint8_t)rnd();
            all++; moved += trust_packet(&s, p, t + k * 4000);
        }
    }
    printf("        noise packets that fit the checksum: %d in %d losses of 1 s, reached the outputs: %d\n", all, LOSSES, moved);
    return bad + check(moved < LOSSES / 5000, "outputs: noise after a loss counts less than once in 5000 losses");
}
#else
static int trust(void) { return 0; }
#endif
int main(int argc, char **argv) { (void)argv; if (argc > 1) { frames(); return 0; } return trust() != 0; }
