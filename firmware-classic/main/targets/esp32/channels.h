// SPDX-License-Identifier: GPL-3.0-or-later
// All channels of a control packet, like ExpressLRS 4.0 (OTA.cpp), in CRSF units: 172 = 988 us, 992 = 1500 us, 1811 = 2012 us. Channels 1 to 4 are
// in every packet, 5 is the arm switch, the others take turns. Also: which packets may move something. Taken from the ESP32-S3; also builds on a PC (tests/).
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
enum { CHANNELS = 16 };
static int scale_to(int x, int a, int b, int c, int d) { return ((x - a) * (d - c) * 2 / (b - a) + c * 2 + 1) / 2; }       // rounds like ELRS' fmap()
static int crsf_us(int v) { return scale_to(v, 172, 1811, 988, 2012); }
static int channel_part(int v, int top) { return v * (1792 - 191) / top + 191; }
// "Hybrid" mode names the switch in the packet, "Wide" mode takes it from the slot number. Returns the radio's power code if the packet carries it, otherwise -1.
static int channels_unpack(const uint8_t p[8], uint8_t slot, bool hybrid, uint16_t ch[CHANNELS]) {
    uint64_t v = 0; for (int i = 0; i < 5; i++) v |= (uint64_t)p[1 + i] << (8 * i);
    for (int c = 0; c < 4; c++) ch[c] = (uint16_t)scale_to((int)(v >> (10 * c) & 1023), 0, 1023, 172, 1811);
    const int s = p[6]; ch[4] = ch[13] = s & 128 ? 1792 : 191;
    if (hybrid) {
        const int k = s >> 3 & 7;
        if (k >= 6) ch[11] = (uint16_t)channel_part(s & 15, 15);
        else ch[5 + k] = (uint16_t)((s & 7) > 5 ? 992 : channel_part(s & 7, 5));      // six positions, or the middle
    } else {
        const int k = ((slot & 7) + (slot >> 3 & 1)) & 7;
        if (k == 7) return s & 63;
        ch[5 + k] = (uint16_t)channel_part(s & 63, 63);
    }
    return -1;
}
// Noise fits the 14-bit checksum now and then, mostly in the first moments after the signal is gone. So a packet counts at once only if the last one that
// counted is less than 0.1 s old, the sticks are within 1/8 of their range of it and the arm switch is the same. Any other packet waits: it counts if the next
// one, within 0.1 s, says about the same. A fast stick therefore arrives one packet later, and the first packet after power-on or a silence never moves anything.
enum { TRUST_US = 100000, TRUST_NEAR = 128 };
typedef struct { int64_t t; int16_t ch[4]; bool arm, any; } trust_side_t;
typedef struct { trust_side_t last, wait; unsigned held; } trust_t;
static bool trust_near(const trust_side_t *a, const trust_side_t *b) {
    if (!a->any || a->arm != b->arm || b->t - a->t >= TRUST_US) return false;
    for (int c = 0; c < 4; c++) if (abs(a->ch[c] - b->ch[c]) > TRUST_NEAR) return false;
    return true;
}
static bool trust_packet(trust_t *s, const uint8_t p[8], int64_t t) {
    trust_side_t n = {.t = t, .arm = (p[6] & 128) != 0, .any = true};
    uint64_t v = 0; for (int i = 0; i < 5; i++) v |= (uint64_t)p[1 + i] << (8 * i);
    for (int c = 0; c < 4; c++) n.ch[c] = (int16_t)(v >> (10 * c) & 1023);
    if (trust_near(&s->last, &n) || trust_near(&s->wait, &n)) { s->last = n; s->wait.any = false; return true; }
    s->wait = n; s->held++; return false;
}
