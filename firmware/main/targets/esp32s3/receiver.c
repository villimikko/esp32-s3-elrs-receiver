/* ESP32-S3 burst SDR over native USB Serial/JTAG and UART0. */
#include <inttypes.h>
#include <stdbool.h>
#include <stdio.h>
#include <string.h>
#include "driver/usb_serial_jtag.h"
#include "esp_cpu.h"
#include "esp_event.h"
#include "esp_heap_caps.h"
#include "esp_log.h"
#include "esp_phy_cert_test.h"
#include "esp_rom_crc.h"
#include "esp_timer.h"
#include "esp_wifi.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "heap_memory_layout.h"
#include "nvs_flash.h"
#include "soc/soc.h"

#include "burst_parse.h"
#include "burst_serial.h"
#include "burst_gpio.h"
#include "burst_version.h"
#include "rx_recalibration.h"
#include "rx_tuning.h"
#include "rx_lo.h"
#include "esp_rom_sys.h"
#include "ring_capture.h"
#include "usb_joystick.h"
/* The continuous spectrum and I/Q modes need all three banks and core 1 for themselves; the ELRS decoder uses both. They are not in this build:
 * ring_capture.c and s3_core1.S would take 41 KB of DRAM, 4.6 KB of IRAM and 11 KB of heap. Only the bank addresses are used here. */

/* Vendor S3 adctrig uses the 64 KiB aperture at 0x3fcd0000 (MAC_DUMP_USAGE=4).
 * The continuous ring also uses the two banks below it. Keep all three, in
 * both DRAM and IRAM aliases, out of the heap and static sections. */
SOC_RESERVE_MEMORY_REGION(RING_BANK_BASE, RING_BANK_END, s3_rf_dump);
#define IQ_WORDS       16380u
#define IQ_BUFFER      ((uint32_t *)0x3fcd0000)
#define SRAM_OWNER_REG 0x600c101cu
extern void adctrig(uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t, uint32_t);
extern void stop_tx_tone(unsigned);
#define phy_stop_tx_tone stop_tx_tone
extern void rom_pbus_workmode(void);
#define phy_pbus_workmode rom_pbus_workmode
extern void rom_pbus_xpd_rx_on(unsigned);
#define phy_pbus_xpd_rx_on rom_pbus_xpd_rx_on
extern void rom_pbus_xpd_tx_off(void);
#define phy_pbus_xpd_tx_off rom_pbus_xpd_tx_off
extern void rom_set_rxclk_en(unsigned);
#define phy_set_rxclk_en rom_set_rxclk_en
extern void set_chanfreq(unsigned, unsigned);
extern void set_rf_freq_offset(unsigned, unsigned, int);
static void s3_tune(unsigned mhz);
static int s3_fofs; /* FOFS: PLL offset in kHz, applied from the next tune */
static void s3_tune(unsigned mhz) {
    static unsigned calibrated_mhz;
    if (calibrated_mhz != mhz || rx_recalibration_stale()) {
        rx_recalibrate(mhz);
        calibrated_mhz = mhz;
    }
    rx_lo_plan_t plan = rx_lo_plan(mhz);
    /* A PLL offset also requires direct tuning on Wi-Fi channel frequencies. */
    bool channel = !s3_fofs && ((mhz >= 2412 && mhz <= 2472 && (mhz - 2412) % 5 == 0) || mhz == 2484);
    rx_lo_select(false);
    set_chanfreq(channel ? mhz : 2412, 0);
    if (!channel) set_rf_freq_offset(0, plan.mhz, plan.offset_khz + s3_fofs);
}

#define S3_FREQ_MIN RX_FREQ_MIN
#define S3_FREQ_MAX RX_FREQ_MAX
static bool frequency_valid(unsigned mhz) {
    return mhz >= S3_FREQ_MIN && mhz <= S3_FREQ_MAX;
}
static unsigned frequency_mhz = 2412;
static bool rx_ready;
#ifdef S3_RF_PROBE
static unsigned rx_clock = 0;
static unsigned rx_source, rx_mode, rx_flag, rx_wide, rx_prep = 3, rx_pack, rx_agc;
#else
enum { rx_source = 0, rx_mode = 0, rx_flag = 0, rx_wide = 0, rx_prep = 3, rx_pack = 0, rx_agc = 0 };
#endif
extern void force_rx_gain(unsigned, unsigned, unsigned);
static int rx_filter = -1; /* -1 restores the PHY-calibrated automatic mode. */
extern unsigned rom_chip_i2c_readReg(unsigned, unsigned, unsigned);
extern void rom_chip_i2c_writeReg(unsigned, unsigned, unsigned, unsigned);
/* Apply only around an RX snapshot; restore before any retune. */
static unsigned rx_filter_saved[2];
static void rx_filter_apply(void) {
    for (unsigned j = 0; j < 2; j++) {
        rx_filter_saved[j] = rom_chip_i2c_readReg(0x67, 0, 4 + j);
        if (rx_filter >= 0)
            rom_chip_i2c_writeReg(0x67, 0, 4 + j, (rx_filter_saved[j] & ~63u) | (unsigned)rx_filter);
    }
}
static void rx_filter_restore(void) {
    if (rx_filter >= 0)
        for (unsigned j = 0; j < 2; j++) rom_chip_i2c_writeReg(0x67, 0, 4 + j, rx_filter_saved[j]);
}
/* Required by the stock RF test archive; no shell is exposed. */
int cmd_parse(char *cmd, char *name, int *argc, char **argv) {
    (void)cmd;
    (void)name;
    (void)argc;
    (void)argv;
    return -1;
}
#define send_bytes burst_serial_send
static void reply(const char *s) {
    (void)send_bytes(s, strlen(s));
}
#include "burst_gain.h"
#include "burst_limits.h"

// Receiver rest: between two recordings the receiver's analog part is switched off, which keeps the chip cooler. The PLL stays on.
// rx_rest_mode: 1 analog receiver off, +2 its clock off, +4 with the bus in software mode meanwhile; 0 never. TXREST mode lead_us
extern void rom_pbus_xpd_rx_off(void), rom_pbus_xpd_rx_on(unsigned), rom_pbus_debugmode(void), rom_pbus_workmode(void), rom_set_rxclk_en(unsigned);
static int rx_rest_mode = 7, rx_rest_lead = 100; static bool rx_resting; static unsigned rx_rests; static int64_t rx_rest_at, rx_rest_us;
static void rx_rest(void) {
    if (!rx_rest_mode || rx_resting) return;
    rx_resting = true; rx_rests++; rx_rest_at = esp_timer_get_time();
    if (rx_rest_mode & 4) rom_pbus_debugmode();
    if (rx_rest_mode & 1) rom_pbus_xpd_rx_off();
    if (rx_rest_mode & 2) rom_set_rxclk_en(0);
}
static void rx_wake(void) {
    if (!rx_resting) return;
    rom_set_rxclk_en(1);
    rom_pbus_xpd_rx_on(1);
    rom_pbus_workmode();
    rx_resting = false; rx_rest_us += esp_timer_get_time() - rx_rest_at;
}

static int clean_settle = 300;
static bool s3_skip_tune;
static void prepare_rx(void) {
    rx_wake();
    if (rx_ready && !rx_recalibration_stale()) {
        if (gain_mode == GAIN_MANUAL) gain_applied = rx_gain_verified_check(gain_code);
        return;
    }
    if (rx_prep == 1) {
        esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
        force_rx_gain(1, 55, 0);
        rx_ready = true;
        return;
    }
    if (rx_prep == 2) {
        esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE);
        rx_ready = true;
        return;
    }
    if (s3_skip_tune && !rx_recalibration_stale()) rx_lo_select(false);     // back from a reply: the next hop sets the PLL
    else s3_tune(frequency_mhz);
    phy_stop_tx_tone(1);
    phy_pbus_workmode();
    phy_pbus_xpd_tx_off();
    phy_pbus_xpd_rx_on(1);
    phy_set_rxclk_en(1);
    rx_lo_select(rx_lo_plan(frequency_mhz).alternate);
    esp_rom_delay_us(clean_settle);
    gain_apply();
    rx_ready = true;
}
/* Changing gain needs no channel/PBUS reconfiguration. That setup releases
 * forced gain and briefly selects the PHY's default gain. */
static void gain_reconfigure(void) {
    if (!rx_ready || rx_recalibration_stale())
        prepare_rx();
    else
        gain_apply();
}
#include "filter_probe.h"
#include "dump_probe.h"

#include "burst_capture.h"
#ifdef SAMPLE_RATE_PROBE
/* Volatile, bounded dump-clock/source investigation; excluded from releases. */
static unsigned probe_source, probe_clock, probe_adc = 4;
extern void rom_dac_rate_set(unsigned);
static bool probe_capture;
#endif
static int64_t combo_adc_time;
static void core_nap(int64_t t);                // elrs_cmd.h
static bool acquire_nap;                        // sleep while recording
extern int phy_get_rssi(void);
extern int phy_get_noise_floor(void);
// The chip's own estimate of the noise floor (quarter dB) falls to its lowest value now and then, always while the receiver rests: keep the last sensible one.
static int16_t noise_floor(void) {
    static int16_t good = -360; const int v = phy_get_noise_floor();
    if (v > -420 && v < -240) good = (int16_t)v;
    return good;
}
static int16_t rssi_now(void) { return (int16_t)(phy_get_rssi() - (phy_get_noise_floor() >> 2) + (noise_floor() >> 2)); }
static bool acquire_iq(unsigned n, unsigned divider, unsigned *capture_us) {
    if (divider != 0 && divider != 1 && divider != 6) {
        reply("ERR rate\n");
        return false;
    }
    prepare_rx();

    if (!gain_applied) {
        reply("ERR gain\n");
        return false;
    }

    for (unsigned j = 0; j < n; j += 60) IQ_BUFFER[j] = 0xa5a0055au;
    IQ_BUFFER[n - 1] = 0xa5a0055au;
    rx_filter_apply();
#ifdef SAMPLE_RATE_PROBE
    unsigned adc_saved = rom_chip_i2c_readReg(0x66, 0, 4);
    if (probe_adc < 4) rom_chip_i2c_writeReg(0x66, 0, 4, (adc_saved & ~12u) | (probe_adc << 2));
#endif
    uint32_t owner = REG_READ(SRAM_OWNER_REG);
    int64_t start = esp_timer_get_time();
    REG_WRITE(0x60033d5c, 0);
    REG_WRITE(0x60033d90, rx_pack | ((rx_pack + 1) << 6) | ((rx_pack + 2) << 12) | ((rx_pack + 3) << 18) |
                              (rx_agc << 24));
    REG_WRITE(SRAM_OWNER_REG, (owner & ~15u) | 4u);
    /* Native dump clocks verified with B210: bit15 halves 80 to 40 MS/s;
     * bit16 selects the 16 MS/s hardware path. No software resampling. */
    uint32_t rate_bits = divider == 1 ? (1u << 15) : divider == 6 ? (1u << 16) : 0;
    uint32_t ctrl =
        0x80000000u | rate_bits | (rx_wide << 17) | (rx_flag << 16) | (rx_source << 20) | (rx_mode << 28) | n;
#ifdef S3_RF_PROBE
    ctrl |= rx_clock << 15;
#endif
#ifdef SAMPLE_RATE_PROBE
    if (probe_capture) ctrl = (ctrl & ~0x7ff38000u) | (probe_source << 20) | (probe_clock << 15);
#endif
    REG_WRITE(0x60033d5c, ctrl);
    combo_adc_time = esp_timer_get_time();
    REG_WRITE(0x60033d5c, ctrl | (1u << 19));
    REG_WRITE(0x60033d5c, ctrl);
    if (acquire_nap) core_nap(combo_adc_time + n / 16);        /* the recording stops by itself */
    while (!(REG_READ(0x60033d5c) & (1u << 18)) && esp_timer_get_time() - start < 20000) {}
    bool done = (REG_READ(0x60033d5c) & (1u << 18)) != 0;
    uint32_t elapsed = esp_timer_get_time() - start;
    REG_WRITE(0x60033d5c, 0);
    REG_WRITE(SRAM_OWNER_REG, owner);
    rx_filter_restore();
#ifdef SAMPLE_RATE_PROBE
    if (probe_adc < 4) rom_chip_i2c_writeReg(0x66, 0, 4, adc_saved);
#endif
    if (!done) {
        reply("ERR capture_timeout\n");
        return false;
    }
    for (unsigned j = 0; j < n; j += 60) {
        if (IQ_BUFFER[j] == 0xa5a0055au || IQ_BUFFER[n - 1] == 0xa5a0055au) {
            reply("ERR capture_timeout\n");
            return false;
        }
    }
    *capture_us = elapsed;
    return true;
}
static bool capture(unsigned n, unsigned divider, unsigned format) {
    unsigned elapsed;
    if (!acquire_iq(n, divider, &elapsed)) return false;
    return burst_send_capture(n, format, elapsed);
}

/* ELRS decoder (shared with the ESP32 target; float path, S3 has an FPU) */
#include <stdarg.h>
#include <math.h>
#include "esp_heap_caps.h"
#include "freertos/queue.h"
static void elrs_replyf(const char *fmt, ...) {
    char text[640]; va_list ap; va_start(ap, fmt);
    int len = vsnprintf(text, sizeof text, fmt, ap); va_end(ap);
    if (len > 0) (void)burst_serial_send(text, len < (int)sizeof text ? (size_t)len : sizeof text - 1);
}
#define ELRS_REPLY elrs_replyf
#define ELRS_SC16_BENCH 1
#define ELRS_STAGE1_SIMD 1
#define ELRS_Q16CH_ADDR 0x3fcc9000u   /* SIMD fork: int16 channel buffer (6.8 KB) in bank 1 */
#include "hal/usb_serial_jtag_ll.h"
#include "driver/usb_serial_jtag.h"
#include "esp_heap_caps_init.h"
/* after boot burst_serial reads the USB Serial/JTAG FIFO directly, or TinyUSB's with TXJOY 1 */
#define ELRS_SERIAL_PENDING() (usb_joy_on ? usb_joy_available() > 0 : usb_serial_jtag_ll_rxfifo_data_available() > 0)
/* setup mode runs before that, with the USB driver installed */
static inline bool elrs_s3_setup_pending(void) { uint8_t b; return usb_serial_jtag_read_bytes(&b, 1, 0) > 0; }
#define ELRS_SETUP_PENDING() elrs_s3_setup_pending()
#define ELRS_WIFI_UPDATE 1
#define ELRS_SETUP_EXTRA_HEAP() heap_caps_add_region(RING_BANK_BASE, RING_BANK_END)
#define ELRS_ACQ(n, us) acquire_iq((n), 6, (us))   /* 6 = 16 MS/s */
#define ELRS_SAMPLES IQ_BUFFER
/* Receive retune with a remembered capacitor code. set_rf_freq_offset() recalibrates every time: 0.7 ms, and 3 ms when the
 * calibration-done flag does not come. After one full tune per frequency, load the divider and the stored code and check that
 * the PLL reports the code in range (the test rfpll_cap_init_cal uses). Otherwise, and every 256th time, tune fully. Returns whether the PLL is in range; the transmitter stays silent if not. */
extern void rfpll_set_freq(unsigned mhz, unsigned xtal, int khz, uint8_t code[4]), write_rfpll_sdm(const uint8_t code[4]);
extern unsigned read_pll_cap(void);
extern uint32_t (**g_phyFuns)(unsigned, unsigned, unsigned);
static RTC_DATA_ATTR uint16_t s3_cap[100]; static RTC_DATA_ATTR uint8_t s3_cap_uses[100];       // slow memory: rarely used
 static int s3_quick = 1; static unsigned s3_quick_ok, s3_quick_bad, s3_full;
static bool s3_pll_ok(void) { return !((g_phyFuns[0x188/4](98, 1, 12) >> 2) & 3); }
static bool s3_quick_tune(unsigned mhz, int khz) {
    const unsigned k = mhz - 2390;
    if (s3_quick && k < 100 && s3_cap[k] && ++s3_cap_uses[k]) {
        uint8_t code[4] = {0};
        rfpll_set_freq(mhz, 0, khz, code); write_rfpll_sdm(code);
        g_phyFuns[0x20c/4](s3_cap[k], 0, 0);
        esp_rom_delay_us(30);
        if (s3_pll_ok()) { s3_quick_ok++; return true; }
        s3_quick_bad++;
    }
    rx_wake();
    set_rf_freq_offset(0, mhz, khz); s3_full++;
    const bool ok = s3_pll_ok();
    if (k < 100) { s3_cap[k] = ok ? read_pll_cap() : 0; s3_cap_uses[k] = 0; }
    return ok;
}
/* fast retune for hop mode: PLL offset only (no recalibration, no 3 ms settle); tuning is already off-grid */
#define ELRS_TUNE_FAST(mhz) set_rf_freq_offset(0, (mhz), s3_fofs)
#if CONFIG_SPIRAM
/* ring build: the ring uses all three banks, so decode buffers live in PSRAM; whole-packet ring capture */
#define ELRS_PSRAM_BUFS 1
#define ELRS_JOB_SAMPLES 40000u
#define ELRS_RING 1
/* 3 gapless ring units (~2.3 ms at 16 MS/s) packed to int8 (I, -Q) into dst; t_start = time of sample 0 */
static bool elrs_ring_capture(int8_t *dst, unsigned max_pairs, unsigned *n_out, int64_t *t_start) {
    ring_config_t rc; memset(&rc, 0, sizeof rc);
    rc.mode = RING_MODE_CAPTURE; rc.rate = 6; rc.capture_units = 3;
    ring_result_t rr; memset(&rr, 0, sizeof rr);
    ring_capture_run(&rc, &rr);
    int64_t t_end = esp_timer_get_time();
    if (rr.status != RING_OK || rr.units == 0) return false;
    unsigned n = 0;
    for (unsigned u = 0; u < rr.units; u++) {
        const uint32_t *p = ring_capture_bank(rr.cap[u].bank);
        unsigned first = rr.cap[u].first, cnt = rr.cap[u].count;
        for (unsigned k = 0; k < cnt && n < max_pairs; k++, n++) {
            uint32_t w = p[(first + k) % RING_PAIRS];
            dst[2 * n] = (int8_t)((w >> 2) & 255); dst[2 * n + 1] = (int8_t)((w >> 12) & 255);
        }
    }
    *n_out = n;
    *t_start = t_end - (int64_t)(n / 16u);   /* the capture ends just before ring_capture_run returns */
    return true;
}
#else
/* burst mode uses only ring bank 2 (IQ_BUFFER); bank 0 stays CPU-owned and holds the decoder copy */
#define ELRS_WORKBUF 0x3fcb0000u
#define ELRS_CHBUFS_ADDR 0x3fcb0000u   /* split pipeline: channel buffer 0 in bank 0 ... */
#define ELRS_CHBUF2_ADDR 0x3fcc4000u   /* ... buffer 1 in bank 1, so the two cores work in different SRAM blocks */
#define ELRS_WORKBUF2 0x3fcc4000u   /* bank 1 after the 13.6 KB channel buffer at 0x3fcc0000 */
#endif
#include "../esp32/elrs_setup.h"
#include "../esp32/elrs_cmd.h"

static bool ring_command(const char *line) {
    static const char *const gone[] = {"RING ", "RINGCAP ", "SPEC ", "SPECINFO?", "IQS ", "DUAL", "ASSIST?", "DC"};
    if (!strncmp(line, "FOFS ", 5)) {
        /* +-1 MHz covers every frequency between whole-MHz FREQ steps. */
        int off;
        if (!burst_parse_int(line + 5, -1000, 1000, &off)) {
            reply("ERR args\n");
            return true;
        }
        s3_fofs = off;
        rx_ready = false;
        prepare_rx();
        reply("OK\n");
        return true;
    }
    if (!strcmp(line, "RINGINFO?")) {
        char h[96];
        snprintf(h, sizeof(h), "RINGINFO %u %u %u %u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),
                 (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT), RING_BANKS, RING_THRESHOLD);
        reply(h);
        return true;
    }
    for (unsigned i = 0; i < sizeof gone / sizeof *gone; i++)
        if (!strncmp(line, gone[i], strlen(gone[i]))) {
            reply("ERR not in this build\n");
            return true;
        }
    return false;
}

#define BURST_ID       "S3SDR"
#define BURST_MAX_RATE 6
#include "burst_commands.h"

static void handle_command(char *line) {
    if (joy_command(line)) return;
    if (combo_command(line)) return;
    if (burst_version_command(line)) return;
    if (burst_gpio_command(line)) return;
#ifdef FILTER_REGISTER_PROBE
    if (filter_probe_command(line)) return;
#endif
#ifdef S3_RF_PROBE
    if (dump_probe_command(line)) return;
#endif
    if (limits_command(line)) return;
    if (gain_command(line)) return;
    if (ring_command(line)) return;
    if (burst_common_command(line)) return;
    if (elrs_setup_command(line)) return;
    if (elrs_dual_command(line)) return;
    if (elrs_fhss_command(line)) return;
    if (elrs_bench_command(line)) return;
    if (elrs_command(line)) return;
    unsigned n;
    unsigned rate __attribute__((unused)); /* only the diagnostic probes use it */
    char extra;
    if (!strcmp(line, "CAPS")) {
        reply("CAPS VERSION GPIO UARTBAUD RXLIMITS SERIALLEASE "
#if CONFIG_ESP_SDR_UART_ENABLED
              "DUALSERIAL "
#endif
              "TUNEEXT RX40 RX16 LPFANA GAIN HWAGC IQ8\n");
    } else if (sscanf(line, "BANDWIDTH %u %c", &n, &extra) == 1 &&
               (!n || (n >= RX_BANDWIDTH_MIN && n <= RX_BANDWIDTH_MAX))) {
        rx_filter = rx_bandwidth_dcap(n);
        reply("OK\n");
    } else if (!strcmp(line, "LPF AUTO")) {
        rx_filter = -1;
        reply("OK\n");
    } else if (sscanf(line, "LPF %u %c", &n, &extra) == 1 && n <= 63) {
        rx_filter = n;
        reply("OK\n");
    } else if (!strcmp(line, "LPF?")) {
        char answer[80];
        snprintf(answer, sizeof(answer), "LPF %d %u %u\n", rx_filter, rom_chip_i2c_readReg(0x67, 0, 4) & 63,
                 rom_chip_i2c_readReg(0x67, 0, 5) & 63);
        reply(answer);
    }
#ifdef SAMPLE_RATE_PROBE
    else if (sscanf(line, "RXPROBE %u %u %c", &n, &rate, &extra) == 2 && n < 2048 && rate < 8) {
        probe_source = n;
        probe_clock = rate;
        probe_capture = true;
        capture(16380, 0, 20);
        probe_capture = false;
    } else if (sscanf(line, "ADCCLOCK %u %c", &n, &extra) == 1 && n <= 4) {
        probe_adc = n;
        reply("OK\n");
    } else if (!strcmp(line, "ADCCLOCK?")) {
        char h[64];
        snprintf(h, sizeof(h), "ADC %u\n", rom_chip_i2c_readReg(0x66, 0, 4));
        reply(h);
    }
#endif
    else
        reply("ERR command\n");
}

void app_main(void) {
    esp_log_level_set("*", ESP_LOG_NONE);
    esp_err_t e = nvs_flash_init();

    ESP_ERROR_CHECK(e);
    usb_serial_jtag_driver_config_t usb = {.tx_buffer_size = 8192, .rx_buffer_size = 8192};
    ESP_ERROR_CHECK(usb_serial_jtag_driver_install(&usb));
    ESP_ERROR_CHECK(esp_event_loop_create_default());
    (void)elrs_setup_check; if (elrs_take_setup_flag()) elrs_setup_run();       // Wi-Fi page (long press, SETUP, or from the radio): borrows the receiver's memory, restarts afterwards
    if (usb_joy_wanted()) {        // the setup page keeps the Serial/JTAG unit
        ESP_ERROR_CHECK(usb_serial_jtag_driver_uninstall());
        usb_joy_start();
    }
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_wifi_init(&cfg));
    ESP_ERROR_CHECK(esp_wifi_set_storage(WIFI_STORAGE_RAM));
    ESP_ERROR_CHECK(esp_wifi_set_mode(WIFI_MODE_NULL));
    ESP_ERROR_CHECK(esp_wifi_start());
    ESP_ERROR_CHECK(esp_wifi_set_ps(WIFI_PS_NONE));
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(true));
    ESP_ERROR_CHECK(esp_wifi_set_channel(1, WIFI_SECOND_CHAN_NONE));
    prepare_rx();
    ESP_ERROR_CHECK(esp_wifi_set_promiscuous(false));       // set up once with it; from here on nobody uses Wi-Fi packets, and handling them makes heat
    esp_log_level_set("*", ESP_LOG_NONE);
    /* USB may be unplugged when the host uses the UART bridge. */
    if (!usb_joy_on) {
        (void)usb_serial_jtag_wait_tx_done(pdMS_TO_TICKS(100));
        ESP_ERROR_CHECK(usb_serial_jtag_driver_uninstall());
    }
    burst_serial_init();
    elrs_lora_fft_init();
    {
        frequency_mhz=2440; gain_mode=GAIN_MANUAL; gain_code=63; rx_ready=false;
        prepare_rx();
        combo_link_start();
    }
    burst_serial_serve(handle_command);
}
