// SPDX-License-Identifier: GPL-3.0-or-later
// Zero short bursts (Wi-Fi) in a recording at 1.625 MS/s before decoding. Blocks of 8 samples (4.9 us) with more than CLEAN_BLANK_X times
// the typical energy are cleared; if a quarter of the recording or more would go, the signal itself is the burst and nothing is touched.
#pragma once
#include <stdint.h>
#include <string.h>
#ifndef CLEAN_BLANK_X
#define CLEAN_BLANK_X 4
#endif
int32_t s3_energy8(const int16_t *q, int32_t *out, int n);
static int clean_blank_on = 1; static unsigned clean_blanked, clean_blank_runs;      // blocks cleared, recordings with any
// Signal strength from the recording: energy inside the ELRS channel. The chip's own meter is wrong for a while after every reply and every rest.
// The constant was set against that meter at a forced gain of 63; one step of gain is taken as 1 dB. Not a calibrated power.
static int chan_db; static bool chan_new;           // 10 log10 of the mean energy of 8 samples
enum { CHAN_ZERO = 132, CHAN_NOISE = 29 };        // noise: measured in slots without a packet, the same with and without rest
// Strong signal: the first half of a packet holds all its data, so record only that (cooler). The second half repairs errors: after a lost packet
// whole ones again for a second. half_on: 0 never, 1 like this, 2 always. half_level: from this RSSI on.
static int half_on = 1, half_level = -78; static unsigned half_n;
static bool half_enough(unsigned misses, uint32_t ms) {
    static unsigned seen; static uint32_t at; static int level = -120 * 16;
    level += (chan_db - CHAN_ZERO) - level / 16;
    if (misses != seen) { seen = misses; at = ms; }
    return half_on == 2 || (half_on && level / 16 > half_level && ms - at > 1000);
}
static int clean_blank(int16_t *q, int ny) {
    static int32_t e[420]; int32_t s[64]; int n = ny / 8, c = 0; if (n > 420) n = 420;
    if (!clean_blank_on || n < 64) return 0;
    const int32_t top = s3_energy8(q, e, n), low = (top - 1) / CLEAN_BLANK_X; int under = 0; uint64_t sum = 0;
    for (int k = 0, i = 0; k < 64; k++, i += n) { const int32_t v = e[i / 64]; s[k] = v; sum += (uint32_t)v; if (v <= low) under++; }
    chan_db = (int)lrintf(10 * log10f((float)(sum >> 6) + 1)); chan_new = true;
    if (under < 33) return 0;                  // even the strongest block is not above the limit: nearly always so with a signal, and no sorting then
    for (int l = 0, r = 63; l < r;) {          // median of 64 blocks (Hoare)
        const int32_t x = s[32]; int i = l, j = r;
        do { while (s[i] < x) i++; while (x < s[j]) j--; if (i <= j) { const int32_t v = s[i]; s[i++] = s[j]; s[j--] = v; } } while (i <= j);
        if (j < 32) l = i;
        if (i > 32) r = j;
    }
    const int32_t t = s[32] > INT32_MAX / CLEAN_BLANK_X ? INT32_MAX : s[32] * CLEAN_BLANK_X;
    for (int k = 0; k < n; k++) c += e[k] > t;
    if (!c || c * 4 >= n) return 0;
    for (int k = 0; k < n; k++) if (e[k] > t) memset(q + 16 * k, 0, 32);
    clean_blanked += (unsigned)c; clean_blank_runs++;
    return c;
}
