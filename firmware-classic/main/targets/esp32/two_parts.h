// SPDX-License-Identifier: GPL-3.0-or-later
// 250 Hz, weak signal: a recording holds only 1 ms of the 2 ms of a packet, just the message without its error correction. So while packets are being lost
// it is made in two parts: the first third of a millisecond, then, when that is filtered, the last millisecond. 15 of the 22 data symbols instead of 11, and
// a Wi-Fi burst can no longer hide the message. Costs core 0 0.8 ms more per packet and the packet is known 1.4 ms later.
#pragma once
enum { TWO_FIRST = 5264, TWO_US = 1793, TWO_MAX = 2300 };     // samples of the first part; from the start of the recording to the end of a late packet, without its last symbol, which adds only two bits; outputs of both parts
static int two_on = 1;                                       // 0 never, 1 while packets are being lost, 2 always
static uint32_t two_lost; static int64_t two_time; static unsigned two_count;      // the last 32 packets, 1: lost
static bool two_wanted(int32_t slot, int64_t now) {
    if (rp->sf != 6 || !two_on || !weak_open || weak_on & 4) return false;
    const unsigned denom = combo.rx.denom; if (ctx.on && denom && !((slot + 1) & (int32_t)(denom - 1))) return false;      // the reply needs the time
    if (__builtin_popcount(two_lost) >= 3) two_time = now;
    return two_on == 2 || (two_time && now - two_time < 1000000);
}
