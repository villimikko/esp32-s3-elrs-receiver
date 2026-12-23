// SPDX-License-Identifier: GPL-3.0-or-later
// All channels of an 8-byte control packet as pulse lengths in us, like ExpressLRS 4.0 (OTA.cpp). Channels 1 to 4 are in every packet, 5 is the arm switch,
// the others take turns: "Hybrid" mode names the switch in the packet, "Wide" mode takes it from the slot number. Also builds on a PC (tests/).
#pragma once
#include <stdbool.h>
#include <stdint.h>
enum { CHANNELS = 14 };
static int channel_part(int v, int top) { return 1000 + (v * 1000 + top / 2) / top; }
static void channels_unpack(const uint8_t p[8], uint8_t slot, bool hybrid, uint16_t us[CHANNELS]) {
    uint64_t v = 0; for (int i = 0; i < 5; i++) v |= (uint64_t)p[1 + i] << (8 * i);
    for (int c = 0; c < 4; c++) us[c] = (uint16_t)(988 + ((int)(v >> (10 * c) & 1023) * 1024 + 511) / 1023);
    const int s = p[6]; us[4] = us[13] = s & 128 ? 2000 : 1000;
    if (hybrid) {
        const int k = s >> 3 & 7;
        if (k >= 6) us[11] = (uint16_t)channel_part(s & 15, 15);
        else us[5 + k] = (uint16_t)((s & 7) > 5 ? 1500 : channel_part(s & 7, 5));      // six positions, or the middle
    } else {
        const int k = ((slot & 7) + (slot >> 3 & 1)) & 7;
        if (k < 7) us[5 + k] = (uint16_t)channel_part(s & 63, 63);                      // 7: the radio's power
    }
}
