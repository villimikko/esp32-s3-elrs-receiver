// SPDX-License-Identifier: GPL-3.0-or-later
// Bench test of the weak-signal decoder with a strong transmitter in the room: adds noise to the filtered samples, shaped like the receive filter. TXNOISE
// snr us: signal-to-noise ratio in the channel in 0.1 dB (999: off) and a burst 15 dB above the signal, this long, in every second packet. Nothing is stored.
#pragma once
#include <math.h>
#include <stdint.h>
#include <stdlib.h>
static int weak_noise = 999, weak_burst;
static void weak_disturb(float *y, int ny) {
    enum { SIZE = 2048 }; static float *g;
    if (weak_noise == 999 && !weak_burst) return;
    if (!g) { g = malloc(SIZE * sizeof *g); if (!g) return; float a = 0, b = 0;
        for (int i = 0; i < SIZE; i++) { const float c = sqrtf(-2 * logf(((float)(esp_random() >> 8) + 1) / 16777217.f)) * cosf(6.2831853f * (float)(esp_random() >> 8) / 16777216.f); g[i] = .22f * a + .56f * b + .22f * c; a = b; b = c; } }
    float v[33]; for (int k = 0; k < 33; k++) { const float *x = y + 2 * (ny / 33 * k); float a = 0; for (int i = 0; i < 64; i++) a += x[i] * x[i]; int i = k; for (; i > 0 && v[i - 1] > a; i--) v[i] = v[i - 1]; v[i] = a; }
    const float e = v[16] * (1.5f / 32);                      // typical power (there may be real bursts) of the signal before the filter; the noise is spread over twice the channel's width
    const unsigned p = esp_random(), q = esp_random(); const float a = weak_noise == 999 ? 0 : sqrtf(e * powf(10, -.01f * (float)weak_noise)), b = sqrtf(e * 31.6f);
    if (a > 0) for (int i = 0; i < ny; i++) { y[2 * i] += a * g[(p + i) % SIZE]; y[2 * i + 1] += a * g[(q + i) % SIZE]; }
    if (weak_burst && esp_random() & 1) for (int s = (int)(esp_random() % (unsigned)ny), i = s; i < s + weak_burst * 13 / 8 && i < ny; i++) { y[2 * i] += b * g[(p + i) % SIZE]; y[2 * i + 1] += b * g[(q + i) % SIZE]; }
}
