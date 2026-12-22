// SPDX-License-Identifier: GPL-3.0-or-later
// Packet rates (ExpressLRS 4.0, 2.4 GHz LoRa, 8-byte packets, 812.5 kHz). The receiver tries them in turn until it finds the link.
#pragma once
typedef struct {
    int us, hz, code;            // packet interval, rate, rate number in SYNC packets
    int sf, cr, preamble;        // spreading factor, coding 4/cr (long interleaver), preamble symbols
    float aim; int tfix, narrow, wide;   // recording start after the SFD start (2.75 symbols), then where the first fixed up-chirp is, narrow and wide search
    int ncap;                    // samples at 16 MS/s: both fixed symbols, all payload bits and a little more
    int launch, lead;            // reply: starts this long before the slot's uplink SFD would; radio setup starts `lead` earlier
} elrs_rate_t;
// launch: an ELRS receiver transmits 200 us after the end of the previous uplink slot's packet
static const elrs_rate_t elrs_rates[] = {
    {4000, 250, 27, 6, 8, 14, 216.6f, -64, 24, 72, 16380, 1732, 1700},
    {2000, 500, 29, 5, 6, 12, 108.3f, -32, 12, 36, 10240,  844,  800},
};
static const elrs_rate_t *volatile rp = &elrs_rates[0];
