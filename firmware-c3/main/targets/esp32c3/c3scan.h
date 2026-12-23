// SPDX-License-Identifier: GPL-3.0-or-later
// Band scanner: how busy is each ELRS channel (2400.4 + n MHz)? Listens only, power only, nothing is decoded.
// SCAN <sweeps> [gain] : per sweep a line of 80 mean and a line of 80 peak levels in dB (own scale, not dBm). Any input stops it.
#pragma once
#include "hal/usb_serial_jtag_ll.h"
enum { SCAN_FIRST = 3, SCAN_STEP = 7, SCAN_LOOKS = 24 };          // every channel is seen from two tunings, so never only through the middle one's DC offset
static void scan_print(const char *name, const uint32_t *v, int div) {
    char o[420]; int n = snprintf(o, sizeof o, "%s", name);
    for (int c = 0; c < 80; c++) n += snprintf(o + n, sizeof o - n, " %d", (int)lroundf(10 * log10f((float)v[c] / div + 1)));
    o[n++] = '\n'; (void)send_bytes(o, n);
}
static bool c3_scan_command(const char *l) {
    int sweeps, gain = 60; if (sscanf(l, "SCAN %d %d", &sweeps, &gain) < 1) return false;
    if (sweeps < 1 || sweeps > 100000 || gain < 20 || gain > 76) { reply("ERR SCAN sweeps [gain 20-76]\n"); return true; }
    static uint32_t mean[80], peak[80]; gain_mode = GAIN_MANUAL; gain_code = gain; frequency_mhz = 2440; rx_ready = false;
    prepare_rx(); esp_wifi_set_promiscuous(false); vTaskDelay(20);
    for (int s = 0; s < sweeps && !usb_serial_jtag_ll_rxfifo_data_available(); s++) {
        memset(mean, 0, sizeof mean); memset(peak, 0, sizeof peak);
        for (int mid = SCAN_FIRST; mid < 80; mid += SCAN_STEP) {
            uint32_t sum[16] = {0}, top[16] = {0}; int got = 0;
            portDISABLE_INTERRUPTS(); c3_hop(mid);
            for (int k = 0; k < SCAN_LOOKS; k++) {
                uint32_t e[16]; if (!c3_rec(CYC() + 1600, 512, 1)) continue;
                find_energy(IQ_BUFFER, 512, e); got++; for (int i = 0; i < 16; i++) { sum[i] += e[i]; if (e[i] > top[i]) top[i] = e[i]; }
            }
            portENABLE_INTERRUPTS();
            for (int d = -7; d <= 7 && got; d++) {
                const int c = mid + d; if (!d || c < 0 || c > 79) continue;
                const uint32_t m = sum[d & 15] / got; if (m > mean[c]) mean[c] = m; if (top[d & 15] > peak[c]) peak[c] = top[d & 15];
            }
        }
        scan_print("MEAN", mean, 32); scan_print("PEAK", peak, 32); vTaskDelay(1);
    }
    esp_wifi_set_promiscuous(true); rx_ready = false; reply("OK SCAN\n"); return true;
}
