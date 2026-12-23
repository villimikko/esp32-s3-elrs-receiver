// SPDX-License-Identifier: GPL-3.0-or-later
// The formats of the serial port, made like ExpressLRS 4.0 does: CRSF and SBUS. The same functions as on the ESP32-S3; also builds on a PC (tests/).
// Each frame_... function writes one frame and returns its length. Channels in CRSF units (channels.h).
#pragma once
#include <string.h>
#include "channels.h"
#include "telemetry.h"          // combo_crsf_crc8
typedef struct { int rssi, lq, snr, rate, power; } link_info_t;       // dBm, percent, dB, rate number, power code
static void pack11(const uint16_t ch[16], uint8_t out[22]) {        // 16 times 11 bits, lowest first
    uint32_t bits = 0; int n = 0, k = 0;
    for (int c = 0; c < 16; c++) { bits |= (uint32_t)(ch[c] & 2047) << n; n += 11; while (n >= 8) { out[k++] = (uint8_t)bits; bits >>= 8; n -= 8; } }
}
static int frame_crsf(uint8_t type, const uint8_t *contents, int n, uint8_t *out) {
    out[0] = 0xC8; out[1] = (uint8_t)(n + 2); out[2] = type; memcpy(out + 3, contents, (size_t)n); out[n + 3] = combo_crsf_crc8(out + 2, (unsigned)n + 1); return n + 4;
}
static int frame_channels(const uint16_t ch[16], const link_info_t *l, uint8_t *out) {      // 15 and 16 carry link quality and signal strength
    uint16_t c[16]; memcpy(c, ch, sizeof c); uint8_t b[22];
    const int r = l->rssi < -108 ? -108 : l->rssi > -50 ? -50 : l->rssi;
    c[14] = (uint16_t)scale_to(l->lq * 1023 / 100, 0, 1023, 172, 1811); c[15] = (uint16_t)scale_to((r + 108) * 1023 / 58, 0, 1023, 172, 1811);
    pack11(c, b); return frame_crsf(0x16, b, 22, out);
}
static int frame_link(const link_info_t *l, uint8_t *out) {
    const uint8_t b[10] = {(uint8_t)-l->rssi, 0, (uint8_t)l->lq, (uint8_t)l->snr, 0, (uint8_t)l->rate, (uint8_t)l->power, 0, 0, 0}; return frame_crsf(0x14, b, 10, out);
}
static int frame_sbus(const uint16_t ch[16], bool missed, bool failsafe, uint8_t *out) {
    out[0] = 0x0F; pack11(ch, out + 1); out[23] = (uint8_t)((failsafe ? 8 : 0) | (missed ? 4 : 0)); out[24] = 0; return 25;
}
