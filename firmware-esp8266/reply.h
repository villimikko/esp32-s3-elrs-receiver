// SPDX-License-Identifier: GPL-3.0-or-later
// ESP8266 telemetry replies at 250 Hz: LoRa chirps from the PHY's tone generator. The packet before a reply is recorded, the reply goes out at
// once, and that packet is decoded afterwards (as in ../firmware-c3). Radio path from ESP-AnalogRadio (kaboom748, GPL-3.0) and
// ESP8266_2.4GHz_SSB_TRX (SP8ESA, MIT). See "Safety and law" in ../README.md.
// Off at boot and again after every run. TXON | TXDRY (everything but the radio) | TXOFF | TXSHIFT us | TXWDT (timer test, sends nothing)
#pragma once
#define COMBO_RF_LINK                             // demo data only: do not look at the ARM bit
#include "telemetry.h"
extern "C" { void NmiTimSetFunc(void (*)(void)); void set_txdc_pbus(int gain, int8_t *dc, int apply); }
#define TONE1 0x600005B8u
#define TONE2 0x600005BCu
#define TONE3 0x600005C4u
#define PBUS_CMD 0x60000594u
#define PBUS_STAT 0x600005A0u
#define RX_CTRL 0x60009B08u
#define KMASK 0x3FFu
#define SCALE 0x3FC00u
#define GATE 0x40000u
static const uint8_t APWR = 191;                  // the weakest value; not a command
static const int KC = 16, UPD = 128, MAX_ON_US = 3390;    // synthesizer 1.25 MHz below the channel; 128 steps per symbol, 1280/13 cycles each
static const int PATH_CYC = 32 * 160;             // the path is switched on this long before the first chirp
#define WM(a, v) do { WR(a, v); __asm__ volatile("memw" ::: "memory"); } while (0)
static uint8_t kup[UPD], kdn[UPD], plan[43];
static history_t H; static int8_t dc[2]; static uint8_t uid4, uid5;
static struct { int mode, shift; bool rf_next; unsigned planned, refused, attempts, sent[3], acks, state, res[8]; bool wait; uint8_t prev; int64_t cool; int late; unsigned slow; uint32_t on, on_max, tune_max, back_max, plan_max; int spare; unsigned wd, was14, scale_moved; uint32_t scale_max; bool mark; } T;
unsigned elrs_crc14(const uint8_t *d, int n, unsigned crc) {
    for (int i = 0; i < n; i++) { crc ^= (unsigned)d[i] << 6; for (int b = 0; b < 8; b++) crc = crc & 0x2000 ? (crc << 1) ^ 0x2E57 : crc << 1; crc &= 0x3fff; }
    return crc;
}
// ---- carrier off: normal end, error paths, and a non-maskable timer that works with interrupts disabled ----
static volatile uint32_t wd_fired, tone_word;     // tone_word carries the gate bit only in a real reply
static inline __attribute__((always_inline)) void gate_off() { WM(TONE1, RD(TONE1) & ~GATE); }
static void IRAM_ATTR txclk(int on) { ((void (*)(int))0x4000650Cu)(on); }
static void IRAM_ATTR wd_isr() { tone_word &= ~GATE; gate_off(); wd_fired++; T1I = 0; }
static void IRAM_ATTR wd_start(uint32_t us) { wd_fired = 0; T1C = 0; T1I = 0; TEIE |= TEIE1; ETS_FRC1_INTR_ENABLE(); T1L = us * 5; T1C = (1 << TCTE) | (TIM_DIV16 << TCPD) | (TIM_EDGE << TCIT) | (1 << TCAR); }
static void IRAM_ATTR wd_stop() { T1C = 0; TEIE &= ~TEIE1; T1I = 0; }
static inline __attribute__((always_inline)) uint16_t pb_rd(uint8_t sel, uint8_t bank) { return ((uint32_t (*)(uint32_t, uint32_t))0x400074D8u)(sel, bank) & 0x1ff; }
static bool IRAM_ATTR pb(uint8_t sel, uint8_t bank, uint16_t v) {
    WM(PBUS_CMD, (RD(PBUS_CMD) & 0xFFFF0001u) | (bank & 3u) << 14 | (v & 0x1ffu) << 5 | (sel & 7u) << 2 | 2u);
    const uint32_t t = cyc(); bool ok = true; while (RD(PBUS_STAT) & 0x80000000u) if (cyc() - t > 8000) { ok = false; break; }
    WM(PBUS_CMD, RD(PBUS_CMD) & ~2u); return ok;
}
static struct { uint32_t t1, t2, t3, pbc, rx; uint16_t p0, p2, p7, p1, p6, d0, d1; } sv;
static void IRAM_ATTR path_save() { sv.t1 = RD(TONE1) & ~GATE; sv.t2 = RD(TONE2) & ~GATE; sv.t3 = RD(TONE3) & ~GATE; sv.pbc = RD(PBUS_CMD); sv.rx = RD(RX_CTRL); sv.p0 = pb_rd(0, 1); sv.p2 = pb_rd(2, 1); sv.p7 = pb_rd(7, 1); sv.p1 = pb_rd(1, 1); sv.p6 = pb_rd(6, 1); sv.d0 = pb_rd(0, 2); sv.d1 = pb_rd(1, 2); }
static bool IRAM_ATTR path_on() {
    WM(RX_CTRL, RD(RX_CTRL) | 0x08000000u); WM(PBUS_CMD, RD(PBUS_CMD) | 1u); gate_off(); WM(TONE2, RD(TONE2) & ~GATE); WM(TONE3, RD(TONE3) & ~GATE);
    if (!pb(0, 1, 0) || pb_rd(0, 1) != 0) return false;                         // transmit gain 0, or nothing is sent
    if (!pb(0, 2, (uint16_t)dc[0]) || !pb(1, 2, (uint16_t)dc[1])) return false;
    if (!(pb(2, 1, 1) && pb(7, 1, 95) && pb(1, 1, 127) && pb(6, 1, 127)) || pb_rd(0, 1) != 0) return false;
    txclk(1); return true;
}
static void IRAM_ATTR path_off() {
    gate_off(); txclk(0); WM(PBUS_CMD, RD(PBUS_CMD) | 1u);
    pb(6, 1, sv.p6); pb(1, 1, sv.p1); pb(7, 1, sv.p7); pb(2, 1, sv.p2); pb(0, 1, sv.p0); pb(0, 2, sv.d0); pb(1, 2, sv.d1);
    WM(TONE1, sv.t1); WM(TONE2, sv.t2); WM(TONE3, sv.t3); WM(RX_CTRL, sv.rx); WM(PBUS_CMD, sv.pbc & ~2u);
}
static int IRAM_ATTR ana_rd(int reg) { return ((int (*)(int, int, int))0x40007268u)(98, 1, reg) & 0xff; }       // synthesizer registers
static int IRAM_ATTR scale_rd() { return ((int (*)(int, int, int))0x40007268u)(0x77, 0, 9) & 0xff; }         // where the ROM call puts APWR; 191 reads as 0x80
static bool IRAM_ATTR scale_set() {               // weakest setting, written and read back before every reply
    const uint32_t c = cyc(); T.scale_moved += scale_rd() != 0x80; ((uint8_t (*)(uint8_t))0x4000678Cu)(APWR); const bool ok = scale_rd() == 0x80;
    const uint32_t d = cyc() - c; if (d > T.scale_max) T.scale_max = d; return ok;
}
static bool IRAM_ATTR pll_ok() { return (ana_rd(7) & 0xD8) == 0xC0; }
// Bit 7 is the one libphy's wait_rfpll_cal_end() waits for. Bits 3 and 4 were set at 2100-2300 MHz, below the range (TXPLL); they were not set at 2700-2900.
static void tune_tx(int ch) { set_rf_freq_offset(chip6_phy_init_ctrl[1], 2400 + ch, 410 - 1280 + 142); }     // 1.25 MHz below, 0.139 correction
static inline bool ours(int slot) { return T.mode && H.denom >= 2 && !(slot & (H.denom - 1)); }
// Choose and encode the reply for `slot`: link statistics, or the next piece of the demo data until the transmitter confirms it.
static bool reply_plan(int slot, int64_t now) {
    if (T.wait && H.dl_ack_valid && H.dl_ack != T.prev) { T.wait = false; T.acks++; if (T.state < 2) T.state++; else { T.state = 0; T.cool = now + 300000; demo_msg++; } }
    const bool stats = T.state == 0 && !T.wait && (now < T.cool || T.attempts % 4 == 0); const unsigned pkg = T.state == 0 ? 1 : T.state == 1 ? 2 : 0; uint8_t pkt[8];
    if (!prepare_stats(&H, slot, now + 6000, (unsigned)seed, pkt)) { T.refused++; return false; }
    if (!stats) { prepare_battery_payload(pkt, pkg, slot, (unsigned)seed); T.prev = H.dl_ack; T.wait = true; T.sent[pkg == 1 ? 0 : pkg == 2 ? 1 : 2]++; }
    memset(plan, 0, 14); static const uint8_t mid[7] = {8, 16, 64, 64, 65, 1, 1}; memcpy(plan + 14, mid, 7); encode_li_any(pkt, plan + 21, 6, 8);
    T.planned++; T.attempts++; return true;
}
static void IRAM_ATTR play(uint32_t dl, uint32_t off) {
    uint32_t rem = 0; int w = 0;
    for (int n = 0; n < 43; n++) {
        const unsigned c = plan[n], len = c == 65 ? UPD / 4 : UPD, at = c >= 64 ? 0 : 2 * c; const uint8_t *k = c >= 64 ? kdn : kup;
        for (unsigned j = 0; j < len; j++) {
            const uint32_t v = k[(j + at) & (UPD - 1)]; int l; while ((l = (int32_t)(cyc() - dl)) < 0) {}
            WM(TONE1, tone_word | v); if (l > w) w = l;
            dl += 98; rem += 6; if (rem >= 13) { rem -= 13; dl++; }
        }
    }
    while ((int32_t)(cyc() - dl) < 0) {}
    WM(TONE1, off); if (w > T.late) T.late = w; T.slow += w > 160;
}
static void reply_begin() {                       // once per run, interrupts still on
    const int m = T.mode, s = T.shift; const bool k = T.mark; memset(&T, 0, sizeof T); T.mode = m; T.shift = s; T.mark = k; T.spare = 1 << 30; memset(&H, 0, sizeof H); H.model = 255; H.sync_slot = H.rc_slot = H.last_slot = -1; rp = &elrs_rates[0];
    float eu = 0, ed = 0;                         // rounding error carried on, so the phase stays right
    for (int j = 0; j < UPD; j++) {
        const float f = (L_mirror ? -10.4f : 10.4f) * ((j + .5f) / UPD - .5f), xu = KC + f + eu, xd = KC - f + ed; const int ku = (int)floorf(xu + .5f), kd = (int)floorf(xd + .5f);
        eu = xu - ku; ed = xd - kd; kup[j] = ku; kdn[j] = kd;
    }
    NmiTimSetFunc(wd_isr); set_txdc_pbus(0, dc, 0); dc[0] -= 9; dc[1] -= 11;       // the library's balance for gain 0 and this board's measured correction
    memset(plan, 0, sizeof plan); tone_word = RD(TONE1) & ~(KMASK | SCALE | GATE); const uint32_t ps = xt_rsil(15); play(cyc() + 3000, tone_word | KC); xt_wsr_ps(ps); tone_word = 0; T.late = 0; T.slow = 0;     // silent pass: loads the code
}
// res: 0 sent (or would have been), 1 too late, 2 PLL not ready, 3 path or gain not right, 4 carrier-off timer fired
static void IRAM_ATTR turnaround(uint32_t launch, int ch) {
    const uint32_t t0 = cyc(); tune_tx(ch); const uint32_t d = cyc() - t0; if (d > T.tune_max) T.tune_max = d;
    const bool rf = T.mode == 2, weak = scale_set(); int r = 0; const int32_t left = (int32_t)(launch - PATH_CYC - cyc()); if (left < T.spare) T.spare = left;
    if (!weak) r = 3; else if (!pll_ok()) r = 2; else if (left < 160 || left > 320000) r = 1;
    else {
        path_save(); if (sv.p0) T.was14++;
        const uint32_t base = RD(TONE1) & ~(KMASK | SCALE | GATE);
        while ((int32_t)(cyc() - (launch - PATH_CYC)) < 0) {}
        tone_word = base | (rf ? GATE : 0); wd_start(3600); const uint32_t on = cyc();
        if (rf && !path_on()) r = 3;
        if ((int32_t)(launch - cyc()) < 0) r = 1;
        if (!r) play(launch, base | KC);
        tone_word = 0; gate_off(); if (rf) path_off();
        T.on = (cyc() - on) / 160; if (T.on > T.on_max) T.on_max = T.on;
        wd_stop(); if (wd_fired) { T.wd += wd_fired; r = 4; }
    }
    T.res[r]++; const uint32_t t1 = cyc(); hop(ch); const uint32_t b = cyc() - t1; if (b > T.back_max) T.back_max = b;
}
static void reply_report() {
    Serial.printf("TX mode=%d ratio=1:%u planned=%u refused=%u | done=%u late=%u pll=%u path=%u timer=%u | data=%u/%u/%u acks=%u confirm=%u | us on<=%u tune<=%u back<=%u plan<=%u spare>=%d, steps late<=%d cycles (over 1 us: %u), was14=%u, power setting moved=%u (%u us), dc=%d,%d sync=%u reject=%u rssi=%d snr=%d/4\n",
        T.mode, H.denom, T.planned, T.refused, T.res[0], T.res[1], T.res[2], T.res[3], T.res[4], T.sent[0], T.sent[1], T.sent[2], T.acks, H.ul_count, T.on_max, T.tune_max / 160, T.back_max / 160, T.plan_max / 160, T.spare == 1 << 30 ? 0 : T.spare / 160, T.late, T.slow, T.was14, T.scale_moved, T.scale_max / 160, dc[0], dc[1], H.match_count, H.rejected_sync, H.rssi, H.snr_q4);
}
static bool reply_command(const char *l) {
    int v;
    if (!strcmp(l, "TXOFF")) { T.mode = 0; Serial.printf("OK off\n"); return true; }
    if (!strcmp(l, "TXDRY")) { T.mode = 1; Serial.printf("OK dry\n"); return true; }
    if (!strcmp(l, "TXON")) { T.mode = 2; Serial.printf("OK on for the next run\n"); return true; }
    if (sscanf(l, "TXSHIFT %d", &v) == 1 && v >= -400 && v <= 400) { T.shift = v; Serial.printf("OK shift\n"); return true; }
    if (sscanf(l, "MARK %d", &v) == 1) { T.mark = v; Serial.printf("OK mark\n"); return true; }       // '!' over serial before a reply on channels 33-46, for a listener
    if (!strcmp(l, "TXWDT")) {                    // hang with interrupts off, keep writing the carrier bit; the transmit path stays off
        const uint32_t old = RD(TONE1) & ~GATE; NmiTimSetFunc(wd_isr); const uint32_t ps = xt_rsil(15); tone_word = old | GATE; wd_start(3600); const uint32_t t = cyc(); uint32_t d = 0;
        while (cyc() - t < 160 * 20000) { WM(TONE1, tone_word); if (RD(TONE1) & GATE) d = cyc() - t; }
        tone_word = 0; WM(TONE1, old); wd_stop(); xt_wsr_ps(ps); Serial.printf("OK carrier bit last on at %u us of 20000, timer ran %u times\n", d / 160, wd_fired); return true;
    }
    if (!strcmp(l, "TXPLL")) {                    // synthesizer registers at possible and impossible frequencies; receives only
        static const int f[] = {2400, 2440, 2479, 2100, 2200, 2300, 2700, 2800, 2900, 2440};
        for (int m : f) { set_rf_freq_offset(chip6_phy_init_ctrl[1], m, 410); Serial.printf("%d:", m); for (int r = 0; r < 16; r++) Serial.printf(" %02x", ana_rd(r)); Serial.printf("\n"); }
        Serial.printf("OK\n"); return true;
    }
    return false;
}
