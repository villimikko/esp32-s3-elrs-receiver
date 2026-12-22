// SPDX-License-Identifier: GPL-3.0-or-later
// Single-shot DAC playback. RF setup adapted from github.com/whstudio123/esp32-iq-tx (GPL-3.0-or-later),
// timing after github.com/jochenhammes/esp32-sdr-trx (research/iq-tx). The receiver PHY stays
// initialized; this wraps a burst with the ROM TX enable/disable sequence.
#pragma once
#if !CONFIG_IDF_TARGET_ESP32S3 || !CONFIG_ESP_INT_WDT || CONFIG_PM_ENABLE
#error "S3 one-shot needs the interrupt watchdog and a fixed CPU clock"
#endif
#include "esp_random.h"
extern void rom_pbus_xpd_rx_off(void), rom_dac_rate_set(unsigned);
extern void rom_pbus_debugmode(void), rom_pbus_workmode(void), rom_pbus_xpd_tx_on(unsigned, unsigned);
extern void rom_set_txclk_en(unsigned), rom_set_rxclk_en(unsigned), rom_set_loopback_gain(unsigned, unsigned, unsigned);
extern void rom_loopback_mode_en(unsigned), force_txon_mode(unsigned, unsigned, unsigned);
extern void txcal_debuge_mode(void), txcal_work_mode(void);
extern void phy_txtone_start(unsigned, int, unsigned), phy_txtone_stop(void);

#define COMBO_ADC_REG 0x60033d5cu
#define COMBO_DAC_REG 0x60033d64u
static const uint32_t combo_nco_regs[3]={0x60006040u,0x60006044u,0x6000604cu};
typedef struct {
    uint32_t owner;
    uint32_t nco_enable[3];
} combo_radio_state_t;

static bool combo_radio_idle(combo_radio_state_t *s) {
    if (REG_READ(COMBO_ADC_REG) & BIT(31) || REG_READ(COMBO_DAC_REG) & BIT(31))
        return false;
    s->owner=REG_READ(SRAM_OWNER_REG);
    for (unsigned i=0;i<3;i++)
        s->nco_enable[i]=REG_READ(combo_nco_regs[i]) & BIT(18);
    return rx_ready && gain_applied && frequency_mhz==2440 && s3_fofs==0;
}

static int tx_quick = 1; static unsigned tx_unlocked;       // quick tuning for replies; replies not sent because the PLL was not in range
extern void target_power_backoff(int), start_tx_tone_step(int, int, int, int, int, int);
extern uint8_t phy_param[];
// phy_txtone_start() with s3_quick_tune() in place of its slow full retune; the rest, and so the level, is the same.
static bool tx_tone_start(unsigned mhz, int khz, int backoff) {
    if (!s3_quick_tune(mhz, khz)) return false;
    const int b = (int8_t)(backoff-12);
    target_power_backoff(b);
    const uint32_t r = REG_READ(0x60006000u);
    REG_WRITE(0x60006000u, REG_READ(0x60006000u) | 2u);
    REG_WRITE(0x60006000u, (REG_READ(0x60006000u) & 0xfffc03ffu) | (((((r & 0x3fc0000u) >> 18) + 9) & 255u) << 10));
    g_phyFuns[188/4](0,0,0); g_phyFuns[188/4](1,0,0);
    const unsigned v = g_phyFuns[40/4](40-(int8_t)phy_param[0x100+195],120,0);
    start_tx_tone_step(1,0,v & 255u,0,0,0);
    return s3_pll_ok();
}
static bool combo_radio_start(const combo_radio_state_t *s, int channel) {
    REG_WRITE(COMBO_ADC_REG,0);
    REG_WRITE(COMBO_DAC_REG,0);
    rom_pbus_xpd_rx_off();
    rom_pbus_debugmode();
    rom_set_txclk_en(1);
    rom_dac_rate_set(1);
    rom_pbus_xpd_tx_on(0,tune.gsel==3 ? (unsigned)tune.gval : 128u);
    rom_set_rxclk_en(1);
    rom_set_loopback_gain(0,tune.gsel==1 ? (unsigned)tune.gval : 0x104u,tune.gsel==2 ? (unsigned)tune.gval : 128u);
    rom_loopback_mode_en(1);
    force_txon_mode(1,0,10);
    esp_rom_delay_us(20);
    rom_loopback_mode_en(0);
    txcal_debuge_mode();
    // ELRS channel frequency = 2400.4 + channel MHz. The PHY backoff argument is not a power reading.
    bool locked = true;
    if (tx_quick) locked = tx_tone_start(2400u + (unsigned)channel, 400, tune.backoff);
    else phy_txtone_start(2400u + (unsigned)channel, 400, tune.backoff);
    clean_trim_apply();
    for (unsigned i=0;i<3;i++) REG_CLR_BIT(combo_nco_regs[i],BIT(18));
    rom_set_txclk_en(1);
    rom_set_rxclk_en(0);
    rom_dac_rate_set(1);
    REG_WRITE(COMBO_ADC_REG,0);
    REG_WRITE(COMBO_DAC_REG,0);
    REG_WRITE(SRAM_OWNER_REG,(s->owner & ~15u)|4u);
    __asm__ volatile("memw" ::: "memory");
    if (!locked) tx_unlocked++;
    return locked;
}

static int IRAM_ATTR combo_dac_once(uint32_t target) {
    // Loop bit 19 remains clear. Bound each wait, including stale completion.
    REG_WRITE(COMBO_DAC_REG,NSAMP-1);
    REG_WRITE(COMBO_DAC_REG,BIT(31)|(NSAMP-1));
    __asm__ volatile("memw" ::: "memory");
    while (!(REG_READ(COMBO_DAC_REG)&BIT(18))) {
        if (esp_cpu_get_cycle_count()-target>14400) return -2;
    }
    REG_WRITE(COMBO_DAC_REG,0);
    uint32_t duration=esp_cpu_get_cycle_count()-target;
    if (duration>14400) return -2;
    return duration<9000 ? -3 : 0;
}

static int back_quick = 1;
// phy_txtone_stop() without its return to the Wi-Fi channel, which would be a slow full retune.
static void tx_tone_stop(void) {
    target_power_backoff(0);
    start_tx_tone_step(0,0,0,0,0,0);
    REG_WRITE(0x60006000u, REG_READ(0x60006000u) & ~2u);
    g_phyFuns[188/4](0,0,0);
}
static void combo_radio_stop(const combo_radio_state_t *s) {
    REG_WRITE(COMBO_DAC_REG,0);
    if (tx_quick && back_quick) tx_tone_stop(); else phy_txtone_stop();
    txcal_work_mode();
    force_txon_mode(0,0,0);
    rom_loopback_mode_en(0);
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_off();
    rom_set_txclk_en(0);
    rom_set_rxclk_en(0);
    for (unsigned i=0;i<3;i++) {
        REG_CLR_BIT(combo_nco_regs[i],BIT(18));
        if (s->nco_enable[i]) REG_SET_BIT(combo_nco_regs[i],BIT(18));
    }
    REG_WRITE(SRAM_OWNER_REG,s->owner);
    __asm__ volatile("memw" ::: "memory");
}
