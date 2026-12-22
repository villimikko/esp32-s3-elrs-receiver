// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "clean_tune.h"
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "elrs_lora.h"
#include "rates.h"

// Encode an eight-byte SF6 long-interleaved packet. Parallel bit planes and
// the four trailing padding bits follow ext/LoRa-Long-Interleaver/src/lora_li.
static int encode_li_any(const uint8_t bytes[8], uint8_t *bins, int sf, int cr) {
    uint16_t plane[8] = {0}; uint8_t w = 255; const int total = 16 * cr, n = (total + sf - 1) / sf;
    for (unsigned j = 0; j < 8; j++) {
        unsigned b = bytes[j] ^ w;
        w = (w << 1) | (((w >> 7) ^ (w >> 5) ^ (w >> 4) ^ (w >> 3)) & 1);
        for (unsigned k = 0; k < 4; k++) plane[k] |= (((b >> k) & 1) | ((b >> (k+3)) & 2)) << (2*j);
    }
    plane[4] = plane[0] ^ plane[1] ^ plane[2]; plane[5] = plane[1] ^ plane[2] ^ plane[3];
    plane[6] = plane[0] ^ plane[1] ^ plane[3]; plane[7] = plane[0] ^ plane[2] ^ plane[3];
    for (int j = 0; j < n; j++) {
        unsigned g = 0;
        for (int k = 0; k < sf; k++) { int bit = sf*j+k; if (bit >= total) bit -= total-1; g |= ((plane[bit/16] >> (bit%16)) & 1) << k; }
        g ^= g >> 1; g ^= g >> 2; g ^= g >> 4;
        bins[j] = (g + 1) & ((1 << sf) - 1);
    }
    return n;
}

#define UL_RESYNC 14u                   // ELRS_MSP_MAX_PACKAGES: 65-byte buffer / 5 bytes + 1
static uint8_t elrs_model = 255;        // our model number for Model Match, 255 = off

typedef struct {
    int32_t rc_slot, sync_slot, last_slot;
    unsigned match_count, rejected_sync, rc_count, armed_count;
    uint64_t valid;
    int64_t rc_time, sync_time;
    int rssi, snr_q4, latency;
    bool matched, armed;
    uint8_t dl_ack;
    uint8_t denom;            // telemetry ratio 1:denom from the last SYNC packet, 0 = telemetry off
    uint8_t model;            // model number the transmitter asks for, 255 = Model Match off
    bool ul_confirm; uint8_t ul_next; unsigned ul_count;   // uplink data: confirmation bit, next piece, pieces confirmed
    bool dl_ack_valid;
} history_t;

static bool frame_crc(const uint8_t p[8], unsigned seed) {
    uint8_t b[7];
    memcpy(b,p,7);
    b[0] &= 3;
    return elrs_crc14(b,7,seed) == (((p[0] >> 2) << 8) | p[7]);
}

// Uplink data (the radio's Lua script asks the receiver questions): confirm each piece as an ELRS receiver does, by flipping a
// bit in our replies. The contents are not used. Without this the transmitter keeps asking and stays at telemetry ratio 1:2.
static void uplink_data(history_t *h, unsigned index) {
    if (index == UL_RESYNC) h->ul_next = 1;
    else if (index == 0 && h->ul_next > 1) h->ul_next = 1;                       // last piece
    else if (index == h->ul_next) h->ul_next++;
    else if (index == 1 && h->ul_next > 2) h->ul_next = 2;                       // the sender started over
    else return;                                                                // repeat of a piece we already have
    h->ul_confirm = !h->ul_confirm; h->ul_count++;
}

static uint32_t clean_pos[17];          // packets received per position in the telemetry cycle (ratios up to 1:16), [16] = SYNC cycles

static void record_frame(history_t *h, const uint8_t p[8], int32_t slot, int64_t stamp,
                         unsigned base, uint8_t uid4, uint8_t uid5, int expected_index,
                         int rssi, int snr_q4, int latency) {
    unsigned type = p[0] & 3;
    if (slot < 0 || (h->valid && slot <= h->last_slot) ||
        !frame_crc(p,base ^ (type == 2 ? 0 : (slot&255)))) return;
    if (type == 2) {
        h->matched = p[1] == expected_index && p[2] == (slot & 255) && p[3] == rp->code &&
                     (p[4] & 0x70) == 0 && p[5] == uid4 && ((p[6] ^ uid5) & 0xc0) == 0;   // no Gemini, normal protocol
        if (!h->matched) { h->rejected_sync++; memcpy(clean_bad,p+1,4); clean_bad[4]=p[5]==uid4 && p[6]==uid5; clean_bad_idx=expected_index; return; }
        const unsigned code = (p[4] >> 1) & 7, mm = (p[6] ^ uid5) & 63;
        h->denom = code ? 256u >> code : 0;
        h->model = mm ? ~mm & 63 : 255;                      // Model Match: ~model number is hidden in the last UID byte
        h->sync_slot = slot; h->sync_time = stamp; h->match_count++;
    }
    if (h->denom && h->denom <= 16) { clean_pos[slot & (h->denom - 1)]++; if (type == 2) clean_pos[16]++; }
    if (type == 3) return;
    if (type == 1) { if (!h->ul_next) h->ul_next = 1; uplink_data(h, p[1] & 127); }
    int advance = slot - h->last_slot;
    h->valid = (advance >= 64 ? 0 : h->valid << advance) | 1;
    h->last_slot = slot;
    if (type != 0) return;
    h->armed = (p[6] & 128) != 0;
    if (h->armed) h->armed_count++;
    h->rc_slot = slot; h->rc_time = stamp; h->rc_count++;
    h->rssi = rssi > -25 ? -25 : rssi; h->snr_q4 = snr_q4 > 127 ? 127 : snr_q4; h->latency = latency;
    h->dl_ack = (p[6] >> 6) & 1;   // TX stubborn ack bit for downlink data
    h->dl_ack_valid = true;
}

// Normal mode, 250 Hz, any telemetry ratio, one radio.
// Count received uplinks in the previous 63 slots, including missed captures; our own reply slots are not expected.
static bool prepare_stats(const history_t *h, int32_t slot, int64_t launch,
                          unsigned base, uint8_t pkt[8]) {
#ifdef COMBO_RF_LINK
    if (!h->matched || !h->rc_count || !h->valid ||
#else
    if (!h->matched || h->armed || !h->rc_count || !h->valid ||
#endif
        slot <= h->last_slot || h->last_slot < h->rc_slot ||
        h->sync_slot > h->last_slot || h->rc_slot < 0 ||
        !h->denom || (slot & (h->denom - 1)) || launch <= h->rc_time || launch - h->rc_time > 32000 ||
        launch < h->sync_time || launch - h->sync_time > 60000000 ||
        slot - h->rc_slot > 8 || h->rssi < -127 || h->rssi > -25 ||
        h->snr_q4 < -127 || h->snr_q4 > 127) return false;
    int count = 64 - (slot - h->last_slot);
    unsigned good = __builtin_popcountll(h->valid & ((UINT64_C(1) << count)-1));
    if (good < 12) return false;
    memset(pkt,0,8);
    pkt[1] = h->ul_confirm ? 128 : 0;
    pkt[2] = -h->rssi;
    pkt[3] = h->model == elrs_model ? 128 : 0;        // the radio warns on a mismatch, as with a real receiver
    const unsigned expected = 64 - 64/h->denom, lq = (100*good + expected/2)/expected;
    pkt[4] = lq > 100 ? 100 : lq;
    pkt[5] = (uint8_t)h->snr_q4;
    uint16_t crc = elrs_crc14(pkt,7,base ^ (slot & 255));
    pkt[0] = (crc >> 8) << 2;
    pkt[7] = crc;
    return true;
}

// Fake CRSF battery sensor telemetry sent as ELRS DATA downlink packets.
// The test handset reads voltage bytes 3..4 as big-endian 100 mV units (84 = 8.4 V).
static uint8_t combo_crsf_crc8(const uint8_t *data, unsigned len) {
    uint8_t crc = 0;
    for (unsigned i = 0; i < len; i++) {
        crc ^= data[i];
        for (unsigned b = 0; b < 8; b++)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xd5) : (uint8_t)(crc << 1);
    }
    return crc;
}

enum { MSG_REPEAT = 3 };          // each text is sent this many times in a row
// Demo telemetry: texts in the flight mode field, one after the other, and now and then a battery value. "%" stands for the packets received per second.
static char msg_list[128] = "HELLO YOUTUBE|NO LORA CHIP|% PACKETS/S";
static uint8_t msg_frame[24]; static int msg_len, msg_turn; static unsigned msg_valid; static int64_t msg_time;
static int msg_parts(void) { return (msg_len + 4) / 5; }
static void msg_next(void) {
    uint8_t *const f = msg_frame; int n = 3; const char *s = msg_list; int count = 1; for (const char *c = s; *c; c++) count += *c == '|';
    const int64_t now = esp_timer_get_time(); static int rate; 
    if (now - msg_time > 900000) { if (msg_time) rate = (int)((dual.valid - msg_valid) * 1000000LL / (now - msg_time)); msg_time = now; msg_valid = dual.valid; }
    f[0] = 0xC8;                                                            // CRSF sync
    const int turn = msg_turn++ % (count * MSG_REPEAT + 1);
    if (turn == count * MSG_REPEAT) {
        memset(f + 2, 0, 9); f[2] = 0x08; f[4] = 84; f[10] = 77; n = 11;     // battery: 8.4 V, 77 %
    } else {
        for (int k = turn / MSG_REPEAT; k; s++) k -= *s == '|';
        f[2] = 0x21;                                                        // flight mode: text with a zero at the end
        for (; *s && *s != '|' && n < 18; s++) {
            if (*s == '%') { char t[8]; const int m = snprintf(t, sizeof t, "%d", rate); for (int k = 0; k < m && n < 18; k++) f[n++] = (uint8_t)t[k]; }
            else f[n++] = (uint8_t)*s;
        }
        f[n++] = 0;
    }
    f[1] = (uint8_t)(n - 1); f[n] = combo_crsf_crc8(f + 2, (unsigned)(n - 2)); msg_len = n + 1;
}
static void prepare_battery_payload(uint8_t pkt[8], unsigned package, int32_t slot, unsigned base) {
    if (!msg_len) msg_next();
    const int part = package ? (int)package - 1 : msg_parts() - 1, off = 5 * part, len = msg_len - off < 5 ? msg_len - off : 5; const uint8_t *const frame = msg_frame;
    const uint8_t confirm = pkt[1] & 128;       // from prepare_stats, which always runs first
    memset(pkt, 0, 8);
    pkt[0] = 1;                   // PACKET_TYPE_DATA
    pkt[1] = (uint8_t)(package & 0x7f) | confirm;
    for (int i = 0; i < len; i++) pkt[2 + i] = frame[off + i];
    uint16_t crc = elrs_crc14(pkt, 7, base ^ (slot & 255));
    pkt[0] = (uint8_t)(1u | ((crc >> 8) << 2));
    pkt[7] = (uint8_t)crc;
}
