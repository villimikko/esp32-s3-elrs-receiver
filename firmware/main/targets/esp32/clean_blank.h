// SPDX-License-Identifier: GPL-3.0-or-later
// Zero short bursts (Wi-Fi) in a recording at 1.625 MS/s before decoding. Blocks of 8 samples (4.9 us) with more than CLEAN_BLANK_X times
// the typical energy are cleared; if a quarter of the recording or more would go, the signal itself is the burst and nothing is touched.
#pragma once
#include <stdint.h>
#include <string.h>
#ifndef CLEAN_BLANK_X
#define CLEAN_BLANK_X 4
#endif
void s3_energy8(const int16_t *q, int32_t *out, int n);
static int clean_blank_on = 1; static unsigned clean_blanked, clean_blank_runs;      // blocks cleared, recordings with any
static int clean_blank(int16_t *q, int ny) {
    static int32_t e[420]; int32_t s[64]; int n = ny / 8, c = 0; if (n > 420) n = 420;
    if (!clean_blank_on || n < 64) return 0;
    s3_energy8(q, e, n);
    for (int k = 0; k < 64; k++) { const int32_t v = e[k * n / 64]; int j = k; while (j > 0 && s[j - 1] > v) { s[j] = s[j - 1]; j--; } s[j] = v; }      // median of 64 blocks
    const int64_t t = (int64_t)s[32] * CLEAN_BLANK_X;
    for (int k = 0; k < n; k++) c += e[k] > t;
    if (!c || c * 4 >= n) return 0;
    for (int k = 0; k < n; k++) if (e[k] > t) memset(q + 16 * k, 0, 32);
    clean_blanked += (unsigned)c; clean_blank_runs++;
    return c;
}
