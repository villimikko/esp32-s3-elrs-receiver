// SPDX-License-Identifier: GPL-3.0-or-later
// All channels of an 8-byte control packet, like ExpressLRS 4.0 (OTA.cpp), in CRSF units: 172 = 988 us, 992 = 1500 us, 1811 = 2012 us. Channels 1 to 4 are
// in every packet, 5 is the arm switch, the others take turns: "Hybrid" mode names the switch in the packet, "Wide" mode takes it from the slot number.
// Full modes have 13-byte packets with 8, 12 or 16 channels. Also builds on a PC (tests/).
#pragma once
#include <stdbool.h>
#include <stdint.h>
enum { CHANNELS = 16 };
static int scale_to(int x, int a, int b, int c, int d) { return ((x - a) * (d - c) * 2 / (b - a) + c * 2 + 1) / 2; }       // rounds like ELRS' fmap()
static int crsf_us(int v) { return scale_to(v, 172, 1811, 988, 2012); }
static int channel_part(int v, int top) { return v * (1792 - 191) / top + 191; }
// Returns the radio's power code if the packet carries it, otherwise -1.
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
// 13-byte packet. sixteen: all 16 channels in turns; otherwise 1 to 4 always and 5 to 8 or 9 to 12. Arm switch: bit 7 of the first byte. Returns the power code.
static int channels_full(const uint8_t p[13], bool sixteen, uint16_t ch[CHANNELS]) {
    const int aux = p[0] >> 6 & 1, low = sixteen && aux ? 8 : 0, high = sixteen ? low + 4 : aux ? 8 : 4;
    uint64_t a = 0, b = 0; for (int i = 0; i < 5; i++) { a |= (uint64_t)p[1 + i] << (8 * i); b |= (uint64_t)p[6 + i] << (8 * i); }
    for (int c = 0; c < 4; c++) { ch[low + c] = (uint16_t)((a >> (10 * c) & 1023) << 1); ch[high + c] = (uint16_t)((b >> (10 * c) & 1023) << 1); }
    if (!sixteen) ch[13] = p[0] & 128 ? 1792 : 191;
    return (p[0] >> 3 & 7) + 1;
}
// Team race: several vehicles on one key, a switch chooses which one listens. Position 0: off, else 1, 2, 3, middle, 4, 5, 6 as in the menu.
static int team_position(int v) {
    if (v > 992 - 68 && v < 992 + 68) return 4;
    const int n = v <= 191 ? 0 : v >= 1792 ? 5 : (v - 191) * 6 / 1602; return n < 3 ? n + 1 : n + 2;
}
