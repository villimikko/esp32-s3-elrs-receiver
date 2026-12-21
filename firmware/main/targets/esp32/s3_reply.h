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

static void combo_radio_start(const combo_radio_state_t *s, int channel) {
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
    phy_txtone_start(2400u + (unsigned)channel, 400, tune.backoff);
    clean_trim_apply();
    for (unsigned i=0;i<3;i++) REG_CLR_BIT(combo_nco_regs[i],BIT(18));
    rom_set_txclk_en(1);
    rom_set_rxclk_en(0);
    rom_dac_rate_set(1);
    REG_WRITE(COMBO_ADC_REG,0);
    REG_WRITE(COMBO_DAC_REG,0);
    REG_WRITE(SRAM_OWNER_REG,(s->owner & ~15u)|4u);
    __asm__ volatile("memw" ::: "memory");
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

static void combo_radio_stop(const combo_radio_state_t *s) {
    REG_WRITE(COMBO_DAC_REG,0);
    phy_txtone_stop();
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
