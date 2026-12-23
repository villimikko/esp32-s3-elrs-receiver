// SPDX-License-Identifier: GPL-3.0-or-later
// ESP32-C3 telemetry replies at 250 and 500 Hz. LoRa chirps are played from SRAM through the Wi-Fi transmitter's DAC, as on the S3 (RF setup adapted
// from github.com/whstudio123/esp32-iq-tx, GPL-3.0-or-later). The packet before a reply is recorded into bank 0 and decoded after the reply.
// Off at boot. TXON | TXOFF | TXDRY (everything but the radio) | TXSHIFT <us> | TXWDT (test the watchdog, sends nothing)
#pragma once
#include "hal/timg_ll.h"
#include "hal/wdt_hal.h"
#include "esp_private/periph_ctrl.h"
#include "telemetry.h"
extern void rom_pbus_debugmode(void), rom_pbus_xpd_tx_on(unsigned, unsigned), rom_pbus_xpd_rx_off(void), rom_set_txclk_en(unsigned), rom_dac_rate_set(unsigned);
extern void rom_loopback_mode_en(unsigned), rom_set_loopback_gain(unsigned, unsigned, unsigned), force_txon_mode(unsigned, unsigned, unsigned);
extern void txcal_debuge_mode(void), txcal_work_mode(void), start_tx_tone_step(int, int, int, int, int, int);
#define C3_PLAY 0x60033d64u
#define C3_ADC  0x60033d5cu
enum { PSMAX = 1760, WMAX = 3151 + PSMAX, DOWN = 64, QGAP = 65 };
static unsigned PS = PSMAX;                                       // samples played per symbol (40 MS/s): the bank is refilled in between, so the chirps have gaps
static uint32_t *wave_up, *wave_down;
static uint8_t plan[64]; static int plan_n;
static history_t H;
static struct { int mode, shift; uint32_t launch; bool rate_ok; unsigned state, attempts, sent[3], acks, planned, refused, res[8]; bool wait; uint8_t prev; int64_t cool; uint32_t setup_max, back_max, setup, back, copy_max; int late, att, level; bool use_data; } T;
unsigned IRAM_ATTR elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
static wdt_hal_context_t c3_wdt;
static void c3_wdt_on(void) {                                    // restarts the chip after 20 ms unless switched off
    wdt_hal_write_protect_disable(&c3_wdt); wdt_hal_config_stage(&c3_wdt, WDT_STAGE0, 40, WDT_STAGE_ACTION_RESET_SYSTEM); wdt_hal_enable(&c3_wdt); wdt_hal_write_protect_enable(&c3_wdt);
}
static void c3_wdt_off(void) { wdt_hal_write_protect_disable(&c3_wdt); wdt_hal_disable(&c3_wdt); wdt_hal_write_protect_enable(&c3_wdt); }
static bool c3_reply_init(void) {
    if (wave_up) return true;
    uint32_t *w = heap_caps_malloc((WMAX + PSMAX) * 4, MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL); if (!w) return false;
    PERIPH_RCC_ACQUIRE_ATOMIC(PERIPH_TIMG1_MODULE, users) { (void)users; timg_ll_enable_bus_clock(1, true); timg_ll_reset_register(1); }
    wdt_hal_init(&c3_wdt, WDT_MWDT1, 40000, false);               // 0.5 ms per tick
    wave_down = w + WMAX; wave_up = w; return true;
}
static void c3_waves(int sf) {                                    // one up-chirp and its repeat, one down-chirp
    static int made; const int want = L_mirror ? -sf : sf; if (made == want) return;
    const unsigned per = 640u << sf; PS = sf == 6 ? 1760 : 800; const int nup = (int)(per / 13) + 1 + (int)PS;
    for (int n = 0; n < nup; n++) {
        const float t = (n * 13u % per) / (float)per, ph = 2 * (float)M_PI * (1 << (sf - 1)) * (t * t - t); const int i = lroundf(32 * cosf(ph)), q = lroundf((L_mirror ? -32 : 32) * sinf(ph));
        wave_up[n] = (i & 1023u) | (q & 1023u) << 10; if (n < (int)PS) wave_down[n] = (i & 1023u) | (-q & 1023u) << 10;
    }
    made = want;
}
static void c3_reply_reset(int rate) {
    const int m = T.mode, s = T.shift; memset(&T, 0, sizeof T); T.mode = m; T.shift = s; memset(&H, 0, sizeof H); H.model = 255; H.sync_slot = H.rc_slot = -1; H.last_slot = -1;
    T.rate_ok = true; rp = &elrs_rates[rate == 500]; T.launch = (uint32_t)((rp->launch - s) * 160); if (m) c3_waves(rp->sf); H.denom = 0;
}
static bool HOT c3_ours(int slot) { return T.mode && T.rate_ok && H.denom >= 2 && !(slot & (H.denom - 1)); }
static void c3_record(const uint8_t *p, int slot, int idx) {
    uint32_t s = 0; for (int i = 0; i < 256; i++) { const int32_t w = (int32_t)L_buf[200 + 6 * i], a = w >> 16, b = (int16_t)w; s += (uint32_t)(a * a + b * b) >> 8; }
    const float full = 4096.f * 4096.f; T.level = (int)(10 * log10f((s + 1.f) / full));           // of full scale; the RSSI below is not calibrated
    const int q = L_q > 250 ? 250 : L_q < 1 ? 1 : L_q; const int snr = (int)(40 * log10f(q / (256.f - q)));
    int r = T.level - (int)gain_code; if (r > -26) r = -26; if (r < -120) r = -120;
    record_frame(&H, p, slot, esp_timer_get_time(), (unsigned)c3_seed, c3_u4, c3_u5, idx, r, snr, 0);
}
// Choose and encode the reply for `slot`: link statistics, or the next piece of the demo data until the transmitter confirms it.
static bool c3_plan(int slot) {
    const int64_t now = esp_timer_get_time();
    if (T.wait && H.dl_ack_valid && H.dl_ack != T.prev) { T.wait = false; T.acks++; if (T.state < 2) T.state++; else { T.state = 0; T.cool = now + 300000; demo_msg++; } }
    const bool stats = T.state == 0 && !T.wait && (now < T.cool || T.attempts % 4 == 0); const unsigned pkg = T.state == 0 ? 1 : T.state == 1 ? 2 : 0; uint8_t pkt[8];
    if (!prepare_stats(&H, slot, now + 3000, (unsigned)c3_seed, pkt)) { T.refused++; return false; }
    if (!stats) { prepare_battery_payload(pkt, pkg, slot, (unsigned)c3_seed); T.prev = H.dl_ack; T.wait = true; T.sent[pkg == 1 ? 0 : pkg == 2 ? 1 : 2]++; }
    int n = 0; while (n < rp->preamble) plan[n++] = 0;
    plan[n++] = 8; plan[n++] = 16; plan[n++] = DOWN; plan[n++] = DOWN; plan[n++] = QGAP; plan[n++] = 1; plan[n++] = 1; plan_n = n + encode_li_any(pkt, plan + n, rp->sf, rp->cr);
    T.planned++; T.attempts++; return true;
}
static void HOT c3_copy(uint32_t *d, const uint32_t *s) {
    for (const uint32_t *e = d + PS; d < e; d += 8, s += 8) { const uint32_t a = s[0], b = s[1], c = s[2], g = s[3], h = s[4], i = s[5], j = s[6], k = s[7]; d[0] = a; d[1] = b; d[2] = c; d[3] = g; d[4] = h; d[5] = i; d[6] = j; d[7] = k; }
}
static int HOT c3_play(uint32_t first, uint32_t own, bool rf) {
    unsigned q = 0; const unsigned quarter = 640u << rp->sf, limit = PS * 4 + 2560;
    for (int n = 0; n < plan_n; n++) {
        const unsigned code = plan[n]; if (code == QGAP) { q++; continue; }
        const uint32_t target = first + q * quarter / 13; q += 4; const uint32_t c0 = CYC();        // a quarter symbol is quarter/13 cycles
        REG_WRITE(SRAM_OWNER_REG, own); __asm__ volatile("fence" ::: "memory");
        c3_copy(IQ_BUFFER, code == DOWN ? wave_down : wave_up + (code * 640 + 6) / 13);
        __asm__ volatile("fence" ::: "memory"); if (rf) { REG_WRITE(SRAM_OWNER_REG, own | 10); REG_WRITE(C3_PLAY, PS - 1); } __asm__ volatile("fence" ::: "memory");
        if (CYC() - c0 > T.copy_max) T.copy_max = CYC() - c0;
        int late; while ((late = (int32_t)(CYC() - target)) < 0) {}
        if (late > T.late) T.late = late;
        if (late > 400) return 1;
        if (!rf) continue;
        REG_WRITE(C3_PLAY, BIT(31) | (PS - 1)); __asm__ volatile("fence" ::: "memory");
        while (!(REG_READ(C3_PLAY) & BIT(18))) if (CYC() - target > limit) return 2;
        REG_WRITE(C3_PLAY, 0);
    }
    return 0;
}
static void c3_turnaround(uint32_t launch, int ch) {
    static const uint32_t nco[3] = {0x60006040u, 0x60006044u, 0x6000604cu}; uint32_t nco_on[3]; const uint32_t t0 = CYC(), owner = REG_READ(SRAM_OWNER_REG); const bool rf = T.mode == 2; int r = 3;
    if ((int32_t)(launch - t0) < 40000) { T.res[4]++; c3_hop(ch); return; }
    if (rf) {
        c3_wdt_on(); for (int i = 0; i < 3; i++) nco_on[i] = REG_READ(nco[i]) & BIT(18);
        REG_WRITE(C3_ADC, 0); REG_WRITE(C3_PLAY, 0); rom_pbus_xpd_rx_off(); rom_pbus_debugmode(); rom_set_txclk_en(1); rom_dac_rate_set(1); rom_pbus_xpd_tx_on(0, 128); rom_set_rxclk_en(1);
        rom_set_loopback_gain(0, 0x104, 128); rom_loopback_mode_en(1); force_txon_mode(1, 0, 10); esp_rom_delay_us(20); rom_loopback_mode_en(0);
        c3_tune(ch); txcal_debuge_mode();                        // the rest as esp_phy_wifi_tx_tone(1, channel, 80), so the level is that of the test packets
        T.att = (int8_t)(80 - REG_READ(0x60006004u) + 40); if (T.att < 0) T.att = 0;
        start_tx_tone_step(1, 0, T.att, 0, 0, 0); rom_set_txclk_en(1); rom_set_rxclk_en(0); rom_dac_rate_set(1);
        for (int i = 0; i < 3; i++) REG_CLR_BIT(nco[i], BIT(18));
        REG_WRITE(C3_ADC, 0); REG_WRITE(C3_PLAY, 0);
    } else c3_tune(ch);
    T.setup = (CYC() - t0) / 160; if (T.setup > T.setup_max) T.setup_max = T.setup;
    const int32_t left = (int32_t)(launch - CYC());
    if (!c3_pll_ok()) r = 5; else if (left < 8000 || left > 320000) r = 6; else r = c3_play(launch, owner & ~15u, rf);
    const uint32_t t1 = CYC(); REG_WRITE(C3_PLAY, 0);
    if (rf) {
        start_tx_tone_step(0, 0, 0, 0, 0, 0); txcal_work_mode(); force_txon_mode(0, 0, 0); rom_loopback_mode_en(0); rom_pbus_xpd_tx_off(); rom_pbus_xpd_rx_off(); rom_set_txclk_en(0); rom_set_rxclk_en(0);
        for (int i = 0; i < 3; i++) if (nco_on[i]) REG_SET_BIT(nco[i], BIT(18));
        REG_WRITE(SRAM_OWNER_REG, owner); stop_tx_tone(1); rom_pbus_workmode(); rom_pbus_xpd_tx_off(); rom_pbus_xpd_rx_on(1); rom_set_rxclk_en(1); gain_apply(); c3_wdt_off();
    }
    REG_WRITE(SRAM_OWNER_REG, owner); __asm__ volatile("fence" ::: "memory");
    T.res[r]++; T.back = (CYC() - t1) / 160; if (T.back > T.back_max) T.back_max = T.back;
}
static void c3_reply_report(void) {
    if (!T.mode) return;
    elrs_replyf("TX mode=%d ratio=1:%u planned=%u refused=%u | done=%u slow=%u stuck=%u late=%u unlocked=%u window=%u | data=%u/%u/%u acks=%u confirm=%u | us setup=%lu/%lu back=%lu/%lu copy=%lu late=%d cycles att=%d level=%d dBFS snr=%d/4 sync=%u reject=%u\n", T.mode, H.denom, T.planned, T.refused,
        T.res[0], T.res[1], T.res[2], T.res[4], T.res[5], T.res[6], T.sent[0], T.sent[1], T.sent[2], T.acks, H.ul_count, T.setup, T.setup_max, T.back, T.back_max, T.copy_max, T.late, T.att, T.level, H.snr_q4, H.match_count, H.rejected_sync);
}
static bool c3_reply_command(const char *l) {
    int v;
    if (!strcmp(l, "TXOFF")) { T.mode = 0; reply("OK off\n"); return true; }
    if (!strcmp(l, "TXON") || !strcmp(l, "TXDRY")) { if (!c3_reply_init()) { reply("ERR memory\n"); return true; } T.mode = l[2] == 'O' ? 2 : 1; reply(T.mode == 2 ? "OK on\n" : "OK dry\n"); return true; }
    if (sscanf(l, "TXSHIFT %d", &v) == 1 && v >= -400 && v <= 400) { T.shift = v; reply("OK shift\n"); return true; }
    if (!strcmp(l, "TXWDT")) { if (!c3_reply_init()) { reply("ERR memory\n"); return true; } reply("OK wait for restart\n"); vTaskDelay(100); portDISABLE_INTERRUPTS(); c3_wdt_on(); for (;;) {} }
    return false;
}
