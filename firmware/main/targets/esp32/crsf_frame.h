// SPDX-License-Identifier: GPL-3.0-or-later
// The telemetry frame (CRSF format) that the data replies carry. Also builds on a PC (tests/).
#pragma once
#include <stdint.h>
#include <string.h>
static uint8_t data_frame[64]; static int data_len;         // sync byte, length, type, contents, checksum

static uint8_t crsf_crc8(const uint8_t *data, unsigned len) {
    uint8_t crc = 0;
    for (unsigned i = 0; i < len; i++) {
        crc ^= data[i];
        for (unsigned b = 0; b < 8; b++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xd5) : (uint8_t)(crc << 1);
    }
    return crc;
}
static void data_set(uint8_t type, const uint8_t *contents, int n) {      // at most 60 bytes
    data_frame[0] = 0xC8; data_frame[1] = (uint8_t)(n + 2); data_frame[2] = type;
    memcpy(data_frame + 3, contents, (size_t)n); data_frame[n + 3] = crsf_crc8(data_frame + 2, (unsigned)n + 1); data_len = n + 4;
}
// PUT YOUR OWN VALUES HERE, if nothing is connected to the serial port. Called before each new frame, between two replies: only copy values, do not measure or wait.
// The battery values are placeholders, nothing is measured. A text would be type 0x21 (flight mode), ending with a zero byte.
static void data_demo(void) {
    const int volts = 84, amps = 0, used = 0, percent = 77;             // 0.1 V, 0.1 A, mAh
    const uint8_t battery[8] = {(uint8_t)(volts >> 8), (uint8_t)volts, (uint8_t)(amps >> 8), (uint8_t)amps,
                                (uint8_t)(used >> 16), (uint8_t)(used >> 8), (uint8_t)used, (uint8_t)percent};
    data_set(0x08, battery, sizeof battery);
}
static void data_next(void);                                            // the next frame to send: serial_port.h, or the values above
// Pieces of `size` bytes, numbered 1, 2, ... and 0 for the last. The transmitter never accepts piece 0 first, so there are always at least two.
static int data_parts(int size) { const int n = (data_len + size - 1) / size; return n < 2 ? 2 : n; }
static void data_part(unsigned number, int size, uint8_t *to) {          // `to` holds zeros
    const int at = size * (number ? (int)number - 1 : data_parts(size) - 1), left = data_len - at;
    if (left > 0) memcpy(to, data_frame + at, (size_t)(left < size ? left : size));
}
