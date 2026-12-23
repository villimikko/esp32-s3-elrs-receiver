// SPDX-License-Identifier: GPL-3.0-or-later
// Bench test: where do the missing packets of a locked 250 or 500 Hz link go? Every slot ends up in exactly one of three groups: received, not recorded
// (core 0 skipped it, with the reason) or recorded without a packet. TXMISS? prints and clears. All in slow memory: a few accesses per packet.
#pragma once
#include "esp_attr.h"
enum { LOST_OTHER, LOST_REPLY, LOST_SERIAL, LOST_IDLE, LOST_TUNE, LOST_WHOLE, LOST_LATE, LOST_WHYS };
static RTC_DATA_ATTR struct {
    int64_t since; unsigned good, resets;
    unsigned gap[LOST_WHYS], gap_tlm;          // slots not recorded, by what core 0 did before; telemetry slots among them apart
    unsigned tlm, quiet, half, whole, begun;   // recorded without a packet: telemetry slot, no energy, energy in a half or whole recording; recording started > 20 us late
    unsigned pos[4], sec[16], late[10];        // lost with energy or not recorded: slot in the hop, 1/16 s of each second. Received: time against the prediction, 8 us steps from -20
    uint8_t ch[80];                            // the same, per channel
} lost;
static int lost_usual;                         // mean |I| of received packets (lost_level, clean_tune.h: of this one)
static int32_t lost_last; static bool lost_on; // last recorded slot; core 0 only
static void lost_mark(int32_t slot, int ch) {
    lost.pos[slot & 3]++; lost.sec[(uint32_t)(esp_timer_get_time() % 1000000) / 62500u]++;
    if ((unsigned)ch < 80 && lost.ch[ch] < 255) lost.ch[ch]++;
}
