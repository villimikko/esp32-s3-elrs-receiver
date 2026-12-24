// SPDX-License-Identifier: GPL-3.0-or-later
// Shared by the two loops that follow the link (c3link.h: LINK, c3run.h: RUN): error correction in the background and the gain. Also builds on a PC.
#pragma once
#include "c3fine.h"
static void gain_apply(void);
static uint8_t c3_try = 14;                                      // tests: 2 error correction, 4 gain by itself, 8 offset measured again, 16 error correction for every packet
// Gain in three steps. 48 hears best; with a strong signal 36 and 26 leave room for Wi-Fi bursts, which otherwise drive the converter to its limits and
// take the packet with them. (33 and less hear 13 dB worse: only for the very strongest.)
static const uint8_t c3_gains[3] = {48, 36, 26}; static bool c3_agc; static int c3_gain, c3_gain_n; static uint32_t c3_gain_sum;
static void c3_set_gain(int g) { c3_gain = g; gain_code = c3_gains[g]; gain_apply(); c3_gain_n = 0; c3_gain_sum = 0; }
static void c3_gain_step(int level) {
    c3_gain_sum += (uint32_t)level; if (++c3_gain_n < 32) return;
    const uint32_t mean = c3_gain_sum / 32; c3_gain_n = 0; c3_gain_sum = 0;      // full scale 262144
    if (mean > 1600 && c3_gain < 2) c3_set_gain(c3_gain + 1); else if (mean < 60 && c3_gain > 0) c3_set_gain(c3_gain - 1);
}
// Error correction of the last packet goes on while the next one is recorded: it uses only ordinary memory, which does not disturb a recording
// (reading the other recording bank does). left: cycles until the processor is needed.
static struct { bool on; int res, idx, n; lora_pkt_t o; uint32_t cost[3]; } W;      // res: 1 good, -1 lost; cost: longest time of a symbol, the metrics, a round
static void HOT c3_work(int32_t left) {
    if (!W.on || W.res) return;
    const int s = FM->step - fine_symbols(FM->cr), kind = s < 0 ? 0 : s == 0 ? 1 : 2; if (left < (int32_t)W.cost[kind] + 800) return;
    const uint32_t c = CYC(); W.res = fine_step(&W.o); const uint32_t d = CYC() - c; if (d > W.cost[kind]) W.cost[kind] = d;
}
