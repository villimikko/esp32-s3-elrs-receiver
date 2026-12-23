// SPDX-License-Identifier: GPL-3.0-or-later
// Less heat, as on the ESP32-S3: core 0 sleeps while it waits and while the hardware records, and between two recordings the receiver's analog part is off
// (the PLL stays on). TXREST? shows both shares and the signal and noise of the recordings; the chip's temperature sensor is only good for trends.
#pragma once
#include "driver/gptimer.h"
#include "xtensa/xtruntime.h"
extern void rom_pbus_debugmode(void), rom_pbus_xpd_rx_off(void);
extern uint8_t temprature_sens_read(void);
static int nap_on = 1, rx_rest_mode = 7, rx_rest_lead = 100;      // rx_rest_mode: 1 analog receiver off, +2 its clock off, +4 with the bus in software mode meanwhile; 0 never
static bool rx_resting; static int64_t rx_rest_at, rx_rest_us, nap_us, rest_since; static int nap_late;
static bool IRAM_ATTR nap_wake(gptimer_handle_t h, const gptimer_alarm_event_data_t *e, void *a) { return false; }
// Stops this core until shortly before time t (us). A timer interrupt wakes it.
static void core_nap(int64_t t) {
    static gptimer_handle_t h; static bool failed;
    if (!nap_on || failed) return;
    if (!h) {
        const gptimer_config_t c = {.clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP, .resolution_hz = 1000000};
        const gptimer_event_callbacks_t cb = {.on_alarm = nap_wake};
        if (gptimer_new_timer(&c, &h) || gptimer_register_event_callbacks(h, &cb, NULL) || gptimer_enable(h) || gptimer_start(h)) { failed = true; return; }
    }
    for (;;) {
        const int64_t now = esp_timer_get_time(), left = t - now - 25;
        if (left < 30) return;
        uint64_t n; const unsigned old = XTOS_SET_INTLEVEL(3);           // the alarm must not come before the core sleeps
        gptimer_get_raw_count(h, &n);
        const gptimer_alarm_config_t al = {.alarm_count = n + (uint64_t)left};
        gptimer_set_alarm_action(h, &al);
        __asm__ volatile("waiti 0" ::: "memory"); XTOS_RESTORE_INTLEVEL(old);
        nap_us += esp_timer_get_time() - now;
    }
}
static void rx_rest(void) {
    if (!rx_rest_mode || rx_resting) return;
    rx_resting = true; rx_rest_at = esp_timer_get_time();
    if (rx_rest_mode & 4) rom_pbus_debugmode();
    if (rx_rest_mode & 1) rom_pbus_xpd_rx_off();
    if (rx_rest_mode & 2) rom_set_rxclk_en(0);
}
static void rx_wake(void) {
    if (!rx_resting) return;
    rom_set_rxclk_en(1); rom_pbus_xpd_rx_on(1); rom_pbus_workmode();
    rx_resting = false; rx_rest_us += esp_timer_get_time() - rx_rest_at;
}
// Until the recording at time t: sleep, with the receiver on again rx_rest_lead us before.
static void rest_until(int64_t t) {
    if (rx_resting) { const int64_t w = t - rx_rest_lead; core_nap(w); while (esp_timer_get_time() < w) {} rx_wake(); }
    core_nap(t);
}
// Mean power of the filtered recording in dB; telemetry slots (nobody sends) are counted apart from the others. late: how much later than planned the recording
// began. The chip's own signal meter and noise figure are wrong while the receiver rests, so signal strength comes from here. LEVEL_ZERO was set against that
// meter at the fixed gain of 50, LEVEL_NOISE is what empty slots have, with and without rest. Not a calibrated power.
enum { LEVEL_ZERO = 210, LEVEL_NOISE = 149 };
static struct { double sum[2]; unsigned n[2]; } rest_level;
static int rest_measure(const float *iq, int ny, bool empty, int late) {
    if (late > nap_late) nap_late = late;
    float s = 1; int n = 1; for (int i = 0; i + 1 < 2 * ny; i += 14, n++) s += iq[i] * iq[i] + iq[i + 1] * iq[i + 1];
    s /= n; rest_level.sum[empty] += s; rest_level.n[empty]++;
    return (int)lrintf(10 * log10f(s));
}
static int level_rssi(int db) { const int v = db - LEVEL_ZERO; return v < -120 ? -120 : v > -30 ? -30 : v; }
static int level_snr_q4(int db) { const int v = (db - LEVEL_NOISE) * 4; return v < -120 ? -120 : v > 120 ? 120 : v; }
// TXREST mode [lead_us] | TXNAP 0/1 | TXPROM 0/1 (Wi-Fi packets handled or not) | TXREST? (then clears)
static bool rest_command(const char *l) {
    int v;
    if (sscanf(l, "TXREST %d %d", &rx_rest_mode, &rx_rest_lead) >= 1) { reply("TXOK rest=%d lead=%d\n", rx_rest_mode, rx_rest_lead); return true; }
    if (sscanf(l, "TXNAP %d", &v) == 1) { nap_on = v; reply("TXOK nap=%d\n", v); return true; }
    if (sscanf(l, "TXPROM %d", &v) == 1) { esp_wifi_set_promiscuous(v != 0); reply("TXOK prom=%d\n", v); return true; }
    if (strcmp(l, "TXREST?")) return false;
    const int64_t now = esp_timer_get_time(), all = now - rest_since + 1; double db[2]; for (int k = 0; k < 2; k++) db[k] = 10 * log10(rest_level.n[k] ? rest_level.sum[k] / rest_level.n[k] + 1 : 1);
    reply("TXS rest sleep0=%d%% rxoff=%d%% late=%dus signal=%.1fdB n=%u empty=%.1fdB n=%u rssi=%d floor=%d sensor=%d\n", (int)(100 * nap_us / all), (int)(100 * rx_rest_us / all), nap_late, db[0], rest_level.n[0], db[1], rest_level.n[1], phy_get_rssi(), phy_get_noise_floor(), temprature_sens_read());
    rest_since = now; nap_us = rx_rest_us = 0; nap_late = 0; memset(&rest_level, 0, sizeof rest_level); return true;
}
