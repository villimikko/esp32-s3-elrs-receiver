// SPDX-License-Identifier: GPL-3.0-or-later
// The formats a receiver speaks on its serial port, made like ExpressLRS 4.0 does: CRSF, SBUS, SUMD, DJI RS Pro and MAVLink. Also builds on a PC (tests/).
// Each frame_... function writes one frame and returns its length. Channels in CRSF units (channels.h).
#pragma once
#include <stdint.h>
#include <string.h>
#include "channels.h"
#include "crsf_frame.h"
typedef struct { int rssi, lq, snr, rate, power; } link_info_t;       // dBm, percent, dB, rate number, power code
static void pack11(const uint16_t ch[16], uint8_t out[22]) {        // 16 times 11 bits, lowest first
    uint32_t bits = 0; int n = 0, k = 0;
    for (int c = 0; c < 16; c++) { bits |= (uint32_t)(ch[c] & 2047) << n; n += 11; while (n >= 8) { out[k++] = (uint8_t)bits; bits >>= 8; n -= 8; } }
}
static int frame_crsf(uint8_t type, const uint8_t *contents, int n, uint8_t *out) {
    out[0] = 0xC8; out[1] = (uint8_t)(n + 2); out[2] = type; memcpy(out + 3, contents, (size_t)n); out[n + 3] = crsf_crc8(out + 2, (unsigned)n + 1); return n + 4;
}
static int frame_channels(const uint16_t ch[16], const link_info_t *l, bool sixteen, uint8_t *out) {      // unless all 16 are used: 15 and 16 carry link quality and signal strength
    uint16_t c[16]; memcpy(c, ch, sizeof c); uint8_t b[22];
    const int r = l->rssi < -108 ? -108 : l->rssi > -50 ? -50 : l->rssi;
    if (!sixteen) { c[14] = (uint16_t)scale_to(l->lq * 1023 / 100, 0, 1023, 172, 1811); c[15] = (uint16_t)scale_to((r + 108) * 1023 / 58, 0, 1023, 172, 1811); }
    pack11(c, b); return frame_crsf(0x16, b, 22, out);
}
static int frame_link(const link_info_t *l, uint8_t *out) {
    const uint8_t b[10] = {(uint8_t)-l->rssi, 0, (uint8_t)l->lq, (uint8_t)l->snr, 0, (uint8_t)l->rate, (uint8_t)l->power, 0, 0, 0}; return frame_crsf(0x14, b, 10, out);
}
static int frame_sbus(const uint16_t ch[16], bool missed, bool failsafe, bool dji, uint8_t *out) {
    uint16_t c[16];
    if (dji) {      // DJI RS Pro gimbals: smaller range, the arm switch last
        for (int k = 0; k < 15; k++) { const int s = ch[k < 4 ? k : k + 1]; c[k] = (uint16_t)(k == 6 ? scale_to(s, 172, 1811, 176, 848) : scale_to(s, 172, 1811, 352, 1696)); }
        c[15] = ch[4] < 992 ? 352 : 1696;
    } else memcpy(c, ch, sizeof c);
    out[0] = 0x0F; pack11(c, out + 1); out[23] = (uint8_t)((failsafe ? 8 : 0) | (missed ? 4 : 0)); out[24] = 0; return 25;
}
static uint16_t crc16_ccitt(const uint8_t *d, int n) { uint16_t c = 0; while (n--) { c ^= (uint16_t)(*d++ << 8); for (int b = 0; b < 8; b++) c = (uint16_t)(c & 0x8000 ? c << 1 ^ 0x1021 : c << 1); } return c; }
static int frame_sumd(const uint16_t ch[16], bool failsafe, uint8_t *out) {      // the arm switch on channel 8 instead of 5
    out[0] = 0xA8; out[1] = failsafe ? 0x81 : 0x01; out[2] = 16;
    for (int k = 0; k < 16; k++) { const int us = crsf_us(ch[k == 4 ? 7 : k == 7 ? 4 : k]) << 3; out[3 + 2 * k] = (uint8_t)(us >> 8); out[4 + 2 * k] = (uint8_t)us; }
    const uint16_t c = crc16_ccitt(out, 35); out[35] = (uint8_t)(c >> 8); out[36] = (uint8_t)c; return 37;
}
static uint16_t crc_x25(uint16_t c, uint8_t v) { v ^= (uint8_t)c; v ^= (uint8_t)(v << 4); return (uint16_t)(c >> 8 ^ v << 8 ^ v << 3 ^ v >> 4); }
static int frame_mavlink(uint8_t *seq, uint8_t sys, uint8_t comp, uint32_t id, uint8_t extra, const uint8_t *body, int n, uint8_t *out) {      // version 2
    while (n > 1 && !body[n - 1]) n--;
    const uint8_t h[10] = {0xFD, (uint8_t)n, 0, 0, (*seq)++, sys, comp, (uint8_t)id, (uint8_t)(id >> 8), (uint8_t)(id >> 16)}; memcpy(out, h, 10); memcpy(out + 10, body, (size_t)n);
    uint16_t c = 0xFFFF; for (int k = 1; k < 10 + n; k++) c = crc_x25(c, out[k]);
    c = crc_x25(c, extra); out[10 + n] = (uint8_t)c; out[11 + n] = (uint8_t)(c >> 8); return n + 12;
}
static int mavlink_channels(uint8_t *seq, uint8_t sys, uint8_t target, const uint16_t ch[16], uint8_t *out) {       // RC_CHANNELS_OVERRIDE
    uint8_t b[38] = {0};
    for (int k = 0; k < 16; k++) { const int us = crsf_us(ch[k]), at = k < 8 ? 2 * k : 18 + 2 * (k - 8); b[at] = (uint8_t)us; b[at + 1] = (uint8_t)(us >> 8); }
    b[16] = target; return frame_mavlink(seq, sys, 68, 70, 124, b, 38, out);
}
static int mavlink_radio(uint8_t *seq, uint8_t sys, const link_info_t *l, int room, uint8_t *out) {      // RADIO_STATUS: room in percent slows the sender down
    const uint8_t b[9] = {0, 0, 0, 0, (uint8_t)(l->lq * 255 / 100), (uint8_t)-l->rssi, (uint8_t)room, (uint8_t)l->snr, 0}; return frame_mavlink(seq, sys, 68, 109, 185, b, 9, out);
}
// Finds CRSF frames in a stream of bytes. Returns the length when `in` completed a valid frame in s->b.
typedef struct { uint8_t b[64]; int n; } crsf_stream_t;
static int crsf_byte(crsf_stream_t *s, uint8_t in) {
    s->b[s->n++] = in;
    for (;;) {
        if (!s->n) return 0;
        const bool start = s->b[0] == 0xC8 || s->b[0] == 0xEC || s->b[0] == 0xEA || s->b[0] == 0xEE || s->b[0] == 0x00;
        if (start && s->n < 2) return 0;
        if (start && s->b[1] >= 2 && s->b[1] <= 62) {
            const int len = s->b[1] + 2; if (s->n < len) return 0;
            if (crsf_crc8(s->b + 2, (unsigned)len - 3) == s->b[len - 1]) { s->n = 0; return len; }
        }
        s->n--; memmove(s->b, s->b + 1, (size_t)s->n);          // not a frame: try from the next byte
    }
}
