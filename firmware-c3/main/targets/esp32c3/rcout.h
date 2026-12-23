// SPDX-License-Identifier: GPL-3.0-or-later
// From received packets to a flight controller: which packets count as control data, and the CRSF and SBUS frames. As firmware/main/targets/esp32
// (serial_frames.h). No hardware here; also builds on a PC (tests/).
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include "channels.h"
typedef struct { int rssi, lq, snr, rate, power; } link_info_t;       // dBm, percent, dB, rate number, power code
static uint8_t crsf_crc8(const uint8_t *d, int n) { uint8_t c = 0; while (n--) { c ^= *d++; for (int b = 0; b < 8; b++) c = (uint8_t)(c & 128 ? c << 1 ^ 0xd5 : c << 1); } return c; }
static void pack11(const uint16_t ch[16], uint8_t out[22]) {        // 16 times 11 bits, lowest first
    uint32_t bits = 0; int n = 0, k = 0;
    for (int c = 0; c < 16; c++) { bits |= (uint32_t)(ch[c] & 2047) << n; n += 11; while (n >= 8) { out[k++] = (uint8_t)bits; bits >>= 8; n -= 8; } }
}
static int frame_crsf(uint8_t type, const uint8_t *contents, int n, uint8_t *out) {
    out[0] = 0xC8; out[1] = (uint8_t)(n + 2); out[2] = type; memcpy(out + 3, contents, (size_t)n); out[n + 3] = crsf_crc8(out + 2, n + 1); return n + 4;
}
static int frame_channels(const uint16_t ch[16], const link_info_t *l, uint8_t *out) {      // 15 and 16 carry link quality and signal strength
    uint16_t c[16]; memcpy(c, ch, sizeof c); uint8_t b[22]; const int r = l->rssi < -108 ? -108 : l->rssi > -50 ? -50 : l->rssi;
    c[14] = (uint16_t)scale_to(l->lq * 1023 / 100, 0, 1023, 172, 1811); c[15] = (uint16_t)scale_to((r + 108) * 1023 / 58, 0, 1023, 172, 1811);
    pack11(c, b); return frame_crsf(0x16, b, 22, out);
}
static int frame_link(const link_info_t *l, uint8_t *out) {
    const uint8_t b[10] = {(uint8_t)-l->rssi, 0, (uint8_t)l->lq, (uint8_t)l->snr, 0, (uint8_t)l->rate, (uint8_t)l->power, 0, 0, 0}; return frame_crsf(0x14, b, 10, out);
}
static int frame_sbus(const uint16_t ch[16], bool missed, uint8_t *out) { out[0] = 0x0F; pack11(ch, out + 1); out[23] = missed ? 4 : 0; out[24] = 0; return 25; }

// Which packets count. The 14-bit checksum with the slot number passes by chance once in 16384. So:
// - After GATE_GAP lost slots in a row a packet only opens the gate; the next good one within GATE_GAP slots counts.
// - A packet with a stick more than GATE_JUMP (16 % of its way) from the last value, or another arm switch, waits until the next one says the same: 4 ms.
// Noise after a loss gets 4 slots in which one packet would do, and random sticks and arm switch pass the second rule once in 200: 4 / 16384 / 200, one wrong
// packet in 800000 losses.
// - A repaired packet (the decoder tried 15 combinations) counts only close to the last values too, and its other switches are not used.
enum { GATE_GAP = 4, GATE_JUMP = 160 };
typedef struct { int32_t last; bool open, have; uint8_t p[8], wait[8]; unsigned opened, jumps, far; } gate_t;
static int gate_stick(const uint8_t *p, int c) { uint64_t v = 0; for (int i = 0; i < 5; i++) v |= (uint64_t)p[1 + i] << (8 * i); return (int)(v >> (10 * c) & 1023); }
static bool gate_near(const uint8_t *p, const uint8_t *q) {
    for (int c = 0; c < 4; c++) if (abs(gate_stick(p, c) - gate_stick(q, c)) > GATE_JUMP) return false;
    return !((p[6] ^ q[6]) & 128);
}
static bool gate_packet(gate_t *g, int32_t slot, bool repaired, const uint8_t *p) {        // slot: number of this good packet
    const bool near = slot - g->last <= GATE_GAP;
    if (repaired) { const bool ok = near && g->open && g->have && gate_near(p, g->p); g->far += !ok; return ok; }
    g->last = slot; g->open = near; g->opened += !near;
    if ((p[0] & 3) != 0) return false;                             // no sticks in it
    const bool same = g->have && gate_near(p, g->p), again = near && gate_near(p, g->wait);
    memcpy(g->wait, p, 8); if (!near) return false;
    if (!same && !again) { g->jumps++; return false; }
    memcpy(g->p, p, 8); g->have = true; return true;
}
