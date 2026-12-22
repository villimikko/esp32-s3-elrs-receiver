// SPDX-License-Identifier: GPL-3.0-or-later
// Demo telemetry: texts in the flight mode field, one after the other, and now and then a battery value. Also builds on a PC (tests/).
#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>
enum { MSG_REPEAT = 3, MSG_TEXT = 15 };         // each text is sent this many times in a row; longest text
static char msg_list[128] = "HELLO YOUTUBE|NO LORA CHIP|% PACKETS/S";      // "%" stands for the packets received per second
static uint8_t msg_frame[3 + MSG_TEXT + 2]; static int msg_len, msg_turn;   // the CRSF frame being sent

static uint8_t crsf_crc8(const uint8_t *data, unsigned len) {
    uint8_t crc = 0;
    for (unsigned i = 0; i < len; i++) {
        crc ^= data[i];
        for (unsigned b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xd5) : (uint8_t)(crc << 1);
    }
    return crc;
}
// Makes the next frame. rate: packets per second, for "%".
static void msg_next(int rate) {
    uint8_t *const f = msg_frame; const char *s = msg_list; int n = 3, count = 1;
    for (const char *c = s; *c; c++) count += *c == '|';
    const int turn = msg_turn++ % (count * MSG_REPEAT + 1);
    if (turn == count * MSG_REPEAT) {
        memset(f + 2, 0, 9); f[2] = 0x08; f[4] = 84; f[10] = 77; n = 11;       // battery: 8.4 V, 77 %
    } else {
        for (int k = turn / MSG_REPEAT; k; s++) k -= *s == '|';
        f[2] = 0x21;                                                          // flight mode: text with a zero at the end
        for (; *s && *s != '|' && n < 3 + MSG_TEXT; s++) {
            if (*s != '%') { f[n++] = (uint8_t)*s; continue; }
            char t[12]; snprintf(t, sizeof t, "%d", rate);
            for (const char *c = t; *c && n < 3 + MSG_TEXT; c++) f[n++] = (uint8_t)*c;
        }
        f[n++] = 0;
    }
    f[0] = 0xC8; f[1] = (uint8_t)(n - 1); f[n] = crsf_crc8(f + 2, (unsigned)(n - 2)); msg_len = n + 1;     // sync, length, checksum
}
// Pieces of `size` bytes, numbered 1, 2, ... and 0 for the last. The transmitter never accepts piece 0 first, so there are always at least two.
static int msg_parts(int size) { const int n = (msg_len + size - 1) / size; return n < 2 ? 2 : n; }
static void msg_part(unsigned number, int size, uint8_t *to) {                 // `to` holds zeros
    const int at = size * (number ? (int)number - 1 : msg_parts(size) - 1), left = msg_len - at;
    if (left > 0) memcpy(to, msg_frame + at, (size_t)(left < size ? left : size));
}
