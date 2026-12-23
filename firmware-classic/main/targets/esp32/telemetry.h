// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <stdbool.h>
#include <stdint.h>
#include <string.h>
#include "elrs_lora.h"
#include "rates.h"
static uint8_t elrs_model = 255;        // our model number for Model Match, 255 = off
#define UL_RESYNC 14u   /* ELRS_MSP_MAX_PACKAGES: 65-byte buffer / 5 bytes + 1 */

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

typedef struct {
    int32_t rc_slot, sync_slot, last_slot;
    unsigned match_count, rejected_sync, rc_count, armed_count;
    uint64_t valid;
    int64_t rc_time, sync_time;
    int rssi, snr_q4, latency;
    bool matched, armed;
    uint8_t model;            // model number the transmitter asks for, 255 = Model Match off
    bool ul_confirm; uint8_t ul_next; unsigned ul_count;
    uint8_t denom;            // telemetry ratio: every denom-th slot is ours, 0 = no telemetry
    uint8_t dl_ack;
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
static volatile int rate_next;          // the transmitter's last SYNC packets before a change name the new rate; 0: no change
static uint32_t slot_pos[16];           // packets received per position in the telemetry cycle (ratios up to 1:16)
static void record_frame(history_t *h, const uint8_t p[8], int32_t slot, int64_t stamp,
                         unsigned base, uint8_t uid4, uint8_t uid5, int expected_index,
                         int rssi, int snr_q4, int latency) {
    unsigned type = p[0] & 3;
    if (slot < 0 || (h->valid && slot <= h->last_slot) ||
        !frame_crc(p,base ^ (type == 2 ? 0 : (slot&255)))) return;
    if (type == 2) {
        h->matched = p[1] == expected_index && p[2] == (slot & 255) && p[3] == rp->code &&
                     (p[4] & 0x70) == 0 && p[5] == uid4 && ((p[6] ^ uid5) & 0xc0) == 0;   // no Gemini, normal protocol
        rate_next = 0;
        for (unsigned i = 0; !h->matched && i < sizeof elrs_rates / sizeof *elrs_rates; i++)
            if (p[1] == expected_index && p[2] == (slot & 255) && p[5] == uid4 && p[3] == elrs_rates[i].code && p[3] != rp->code) rate_next = p[3];
        if (!h->matched) { h->rejected_sync++; return; }
        const unsigned code = (p[4] >> 1) & 7;
        h->denom = code ? 256u >> code : 0;
        const unsigned mm = (p[6] ^ uid5) & 63;              // Model Match: the transmitter hides ~model number in the last UID byte
        h->model = mm ? ~mm & 63 : 255;
        h->sync_slot = slot; h->sync_time = stamp; h->match_count++;
    }
    if (h->denom && h->denom <= 16) slot_pos[slot & (h->denom - 1)]++;
    if (type == 3) return;
    if (type == 1) { if (!h->ul_next) h->ul_next = 1; uplink_data(h, p[1] & 127); }
    int advance = slot - h->last_slot;
    h->valid = (advance >= 64 ? 0 : h->valid << advance) | 1;
    h->last_slot = slot;
    if (type != 0) return;
    h->armed = (p[6] & 128) != 0;
    if (h->armed) h->armed_count++;
    h->rc_slot = slot; h->rc_time = stamp; h->rc_count++;
    h->rssi = rssi; h->snr_q4 = snr_q4; h->latency = latency;
    h->dl_ack = (p[6] >> 6) & 1;   // TX stubborn ack bit for downlink data
    h->dl_ack_valid = true;
}

// Normal mode, 250 Hz, 1:64, one radio. No payload, no transport ACK.
// Count received uplinks in the previous 63 slots, including missed captures.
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
    const unsigned expected = 64 - 64/h->denom;       // uplink packets among the last 64 slots
    pkt[4] = good >= expected ? 100 : (100*good + expected/2)/expected;
    pkt[5] = (uint8_t)h->snr_q4;
    uint16_t crc = elrs_crc14(pkt,7,base ^ (slot & 255));
    pkt[0] = (crc >> 8) << 2;
    pkt[7] = crc;
    return true;
}

// Fake CRSF battery sensor telemetry sent as ELRS DATA downlink packets.
// The Pico reads voltage bytes 3..4 as big-endian 100 mV units (84 = 8.4 V).
static uint8_t combo_crsf_crc8(const uint8_t *data, unsigned len) {
    uint8_t crc = 0;
    for (unsigned i = 0; i < len; i++) {
        crc ^= data[i];
        for (unsigned b = 0; b < 8; b++)
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0xd5) : (uint8_t)(crc << 1);
    }
    return crc;
}

// Demo contents. Even messages: battery, moving 7.0 ... 8.4 V. Odd ones: flight mode text, 6 to 10 characters (three pieces).
static unsigned demo_msg;
static const char *const demo_text[] = {"villimikko", "bare ESP32", "no LoRa IC", "250Hz ELRS"};
static void prepare_battery_payload(uint8_t pkt[8], unsigned package, int32_t slot, unsigned base) {
    uint8_t frame[15]; unsigned total = 12;
    frame[0] = 0xC8;              // CRSF sync
    frame[1] = 10;                // type(1) + payload(8) + crc(1)
    frame[2] = 0x08;              // CRSF_FRAMETYPE_BATTERY_SENSOR
    const unsigned step = demo_msg / 2 % 28;
    uint16_t volts = 70 + (step < 14 ? step : 28 - step);
    frame[3] = (uint8_t)(volts >> 8);
    frame[4] = (uint8_t)volts;
    frame[5] = 0; frame[6] = 0;   // current (ignored by the Pico parser)
    frame[7] = 0; frame[8] = 0; frame[9] = 0;  // capacity
    frame[10] = 77;               // remaining %
    frame[11] = combo_crsf_crc8(&frame[2], 9);
    if (demo_msg & 1) {
        const char *t = demo_text[demo_msg / 2 % 4]; const unsigned n = strlen(t) + 1;     // with the closing zero
        frame[1] = n + 2; frame[2] = 0x21;                                                  // CRSF_FRAMETYPE_FLIGHT_MODE
        memcpy(&frame[3], t, n); frame[3 + n] = combo_crsf_crc8(&frame[2], n + 1); total = n + 4;
    }

    unsigned off = package == 1 ? 0 : package == 2 ? 5 : 10;
    unsigned len = package == 0 ? total - 10 : 5;
    const uint8_t confirm = pkt[1] & 128;       // from prepare_stats, which always runs first
    memset(pkt, 0, 8);
    pkt[0] = 1;                   // PACKET_TYPE_DATA
    pkt[1] = (uint8_t)(package & 0x7f) | confirm;
    for (unsigned i = 0; i < len; i++) pkt[2 + i] = frame[off + i];
    uint16_t crc = elrs_crc14(pkt, 7, base ^ (slot & 255));
    pkt[0] = (uint8_t)(1u | ((crc >> 8) << 2));
    pkt[7] = (uint8_t)crc;
}
