// SPDX-License-Identifier: GPL-3.0-or-later
// Bench test of the weak-signal decoder with a strong transmitter in the room: adds noise to the filtered samples. TXNOISE snr us: signal-to-noise ratio in
// the channel in 0.1 dB (999: off) and a burst 15 dB above the signal, this long, in every second packet. Receiving only; nothing is stored.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
static int weak_noise = 999, weak_burst;
static void weak_disturb(float *y, int ny) {
    enum { SIZE = 2048 }; static float *g; static uint32_t r = 1;
    if (weak_noise == 999 && !weak_burst) return;
    if (!g) { g = malloc(SIZE * sizeof *g); if (!g) return; for (int i = 0; i < SIZE; i++) g[i] = sqrtf(-2 * logf(((float)(esp_random() >> 8) + 1) / 16777217.f)) * cosf(6.2831853f * (float)(esp_random() >> 8) / 16777216.f); }
    float e = 0; for (int i = 0; i < 2 * ny; i++) e += y[i] * y[i];
    e /= (float)ny;                                          // power of the signal; the noise is spread over twice the channel's width
    if (weak_noise != 999) { const float a = sqrtf(e * powf(10, -.01f * (float)weak_noise)); for (int i = 0; i < 2 * ny; i++) { r = r * 1664525u + 1013904223u; y[i] += a * g[r >> 21]; } }
    if (weak_burst && esp_random() & 1) { const float a = sqrtf(e * 31.6f); const int n = weak_burst * 13 / 8, s = (int)(esp_random() % (unsigned)ny);
        for (int i = 2 * s; i < 2 * (s + n) && i < 2 * ny; i++) { r = r * 1664525u + 1013904223u; y[i] += a * g[r >> 21]; } }
}
