// SPDX-License-Identifier: GPL-3.0-or-later
// Classic ESP32 telemetry reply: LoRa chirps from the PHY tone generator. The receiver's PLL stays
// 2.4 MHz below the hop channel, so the tone is offset by +2.4 MHz and LO leakage falls outside the channel.
#pragma once
#include "soc/dport_access.h"
#include "esp_cpu.h"
#include <math.h>
#define TONE1 0x3ff460b8u      // bit 29 12-bit mode, bit 18 enable, 17:10 minus attenuation, 9:0 frequency / 156.25 kHz
#define TFRAC 0x3ff450a8u      // 1:0 fraction of the tone 1 frequency
#define TPWR  0x3ff46004u      // calibrated level the RF test library subtracts from the back-off
#define TCONV 0x3ff460a0u      // converter force bits
extern void txcal_debuge_mode(unsigned), ram_txcal_work_mode(void);
static unsigned elrs_tuned_mhz;                 // defined in elrs_cmd.h
enum { MAX_SYM = 64, MAX_UPD = 128 };            // frequency steps per symbol: 2 per chip, so always 1920/13 CPU cycles each
static uint8_t plan[MAX_SYM]; static int plan_n, plan_upd = MAX_UPD;
static uint32_t tone_up[MAX_UPD], tone_down[MAX_UPD];
static void plan_packet(const uint8_t pkt[8]) {
    int n = 0; plan_upd = 2 << rp->sf;
    while (n < rp->preamble) plan[n++] = 0;
    plan[n++] = 8; plan[n++] = 16; plan[n++] = 64; plan[n++] = 64; plan[n++] = 65; plan[n++] = 1; plan[n++] = 1;   // sync word, 2.25 down, 2 fixed
    plan_n = n + encode_li_any(pkt, plan + n, rp->sf, rp->cr);
}
static bool reply_late = true, reply_now;       // reply between recording and filtering the packet before it (250 Hz); in that call now
enum { LATE_SETUP = 800 };                       // us kept for the radio setup in that case
static struct { bool on; int att_min, shift; unsigned setups; int setup_us, setup_max, back_us, late, att; int status[12]; bool fix; unsigned fixed, fix_tries; int64_t plain; } ctx =
    { .att_min = 98, .fix = true };

static void prep_tones(uint32_t base) {
    float eu = 0, ed = 0;
    for (int j = 0; j < plan_upd; j++) {
        const float f = (elrs_mirror ? -812.5f : 812.5f) * ((j + .5f) / plan_upd - .5f);
        const float xu = (2400.f + f) / 156.25f + eu, xd = (2400.f - f) / 156.25f + ed;
        const int ku = (int)floorf(xu + .5f), kd = (int)floorf(xd + .5f);
        eu = xu - ku; ed = xd - kd;
        tone_up[j] = base | (ku & 1023); tone_down[j] = base | (kd & 1023);
    }
}
// 1920/13 CPU cycles per frequency step. Returns the worst lateness in cycles.
static int IRAM_ATTR tone_play(uint32_t dl, uint32_t off) {
    unsigned rem = 0; int worst = 0; const unsigned upd = plan_upd, syms = plan_n;
    for (unsigned n = 0; n < syms; n++) {
        const unsigned code = plan[n], len = code == 65 ? upd / 4 : upd, at = code >= 64 ? 0 : 2 * code;
        const uint32_t *t = code >= 64 ? tone_down : tone_up;
        for (unsigned j = 0; j < len; j++) {
            const uint32_t v = t[(j + at) & (upd - 1)]; int late;
            while ((late = (int32_t)(esp_cpu_get_cycle_count() - dl)) < 0) {}
            *(volatile uint32_t *)TONE1 = v;
            if (late > worst) worst = late;
            dl += 147; rem += 9; if (rem >= 13) { rem -= 13; dl++; }
        }
    }
    while ((int32_t)(esp_cpu_get_cycle_count() - dl) < 0) {}
    *(volatile uint32_t *)TONE1 = off; __asm__ volatile("memw" ::: "memory");
    return worst;
}
static int combo_turnaround(int64_t launch, bool rf, int channel, int *elapsed) {
    const int64_t t0 = esp_timer_get_time();
    launch += ctx.shift;
    if (!rf || !ctx.on) return -8;
    if (t0 > launch - 100) return -11;
    ELRS_TUNE_FAST(2398u + channel); elrs_tuned_mhz = 2398u + channel;
    const uint32_t tone0 = DPORT_REG_READ(TONE1) & ~BIT(18), frac0 = REG_READ(TFRAC), conv0 = DPORT_REG_READ(TCONV);
    txcal_debuge_mode(0);
    // Same level as esp_phy_wifi_tx_tone(1, ch, 80), and never above it.
    int att = 123 - (int8_t)DPORT_REG_READ(TPWR);
    if (att < ctx.att_min) att = ctx.att_min;
    if (att > 127) att = 127;
    ctx.att = att;
    REG_WRITE(TFRAC, frac0 & ~3u);
    prep_tones((tone0 & 0xf0000000u) | BIT(18) | (((unsigned)-att & 255) << 10));
    int64_t now = esp_timer_get_time(); int result = -4;
    ctx.setup_us = now - t0; ctx.setups++; if (ctx.setup_us > ctx.setup_max) ctx.setup_max = ctx.setup_us;
    if (now < launch - 60) {
        if (launch - now > 400) elrs_wait_until(launch - 400);
        portDISABLE_INTERRUPTS();
        const int64_t left = launch - esp_timer_get_time();
        if (left < 20 || left > 600) result = -5;
        else { ctx.late = tone_play(esp_cpu_get_cycle_count() + (uint32_t)left * 240, tone0); result = ctx.late > 2400 ? -1 : 0;   /* 10 us */ }
        portENABLE_INTERRUPTS();
    }
    now = esp_timer_get_time();
    REG_WRITE(TONE1, tone0); REG_WRITE(TFRAC, frac0);
    ram_txcal_work_mode();
    DPORT_REG_WRITE(TCONV, conv0);
    prepare_rx();
    ctx.back_us = esp_timer_get_time() - now;
    ctx.status[result <= 0 && result > -12 ? -result : 11]++;
    *elapsed = esp_timer_get_time() - t0;
    return result;
}
