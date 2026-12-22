// SPDX-License-Identifier: GPL-3.0-or-later
// Packet rates (ExpressLRS 4.0, 2.4 GHz LoRa at 812.5 kHz, and FLRC). The receiver tries them in turn until it finds the link.
#pragma once
#include "esp_attr.h"
typedef struct {
    int us, hz, code;            // packet interval, rate, rate number in SYNC packets
    int sf, cr, preamble;        // spreading factor, coding 4/cr (long interleaver), preamble symbols
    float aim; int tfix, wide;   // recording start after the SFD start (2.75 symbols), then where the first fixed up-chirp is, wide search
    int ncap;                    // samples at 16 MS/s: both fixed symbols, all payload bits and a little more
    int nb, hop, slow;           // packet bytes; log2 of the slots per hop; 1: recorded with clean_stream.h, 2: the same, FLRC
    int launch;                  // a reply starts this long before the slot's uplink SFD would
    bool pipe;                   // record the next packet while the last one is decoded: up to STREAM_PIPE samples
} elrs_rate_t;
// launch: an ELRS receiver transmits max(200, interval - 2 * packet time) us after the end of the previous uplink slot's packet
static DRAM_ATTR const elrs_rate_t elrs_rates[] = {          // in RAM: used between symbols while sending
    { 4000,  250, 27, 6, 8, 14,  216.6f,  -64,  72, 16380,  8, 2, 0,  1732, false},
    { 2000,  500, 29, 5, 6, 12,  108.3f,  -32,  36, 14400,  8, 2, 0,   844, false},      // all 20 payload symbols
    { 3003,  333, 28, 5, 8, 12,   26.3f,  101, 104,     0, 13, 2, 1,   980, true},       // 333 Hz Full
    // SF7, SF8: recorded from the sync chirps on
    { 6666,  150, 24, 7, 8, 12, -365.1f, 1169,  16,     0,  8, 2, 1,  2801, true},
    {10000,  100, 23, 7, 8, 12, -365.1f, 1169,  16,     0, 13, 2, 1,  4400, false},      // 100 Hz Full
    {20000,   50, 21, 8, 8, 12, -680.2f, 2257,  32,     0,  8, 1, 1, 13413, false},
    // FLRC. The time of a packet is its first known preamble bit. D: every packet is sent 2 or 4 times, in slots of 1 ms;
    // the transmitter sends the copies up to 40 us apart from an even grid, so the window is wide
    { 2000,  500, 32, 0, 0,  0,   -55.f,   90,  70,     0,  8, 1, 2,   376, true},       // F500
    { 1000,  500, 31, 0, 0,  0,   -55.f,   90,  70,     0,  8, 1, 2,   376, true},       // D500
    { 1000,  250, 30, 0, 0,  0,   -55.f,   90,  70,     0,  8, 1, 2,   376, true},       // D250
    { 1000, 1000, 33, 0, 0,  0,   -40.f,   65,  45,     0,  8, 1, 2,   376, true},       // F1000
};
static const elrs_rate_t *volatile rp = &elrs_rates[0];
