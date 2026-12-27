// SPDX-License-Identifier: GPL-3.0-or-later
// ESP32-S3 outputs with the real outputs.h and channels.h: which packets may move something. Small stand-ins for the chip.
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
static int64_t clock_us = 1000000; static int pulse[4]; static uint8_t full_packet[13];
#define ESP_OK 0
#define pdMS_TO_TICKS(x) (x)
#define ELRS_REPLY(...) ((void)0)
typedef int *esp_timer_handle_t; typedef struct { void (*callback)(void *); const char *name; } esp_timer_create_args_t;
static int esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *t) { return 1; }
static int esp_timer_start_periodic(esp_timer_handle_t t, int us) { return 0; }
#define vTaskDelay(x) ((void)0)
#define esp_timer_get_time() clock_us
typedef int ledc_channel_t, ledc_timer_bit_t, gpio_num_t, nvs_handle_t;
typedef struct { int speed_mode, duty_resolution, timer_num, freq_hz, clk_cfg; } ledc_timer_config_t;
typedef struct { int gpio_num, speed_mode, channel, timer_sel, duty, hpoint; } ledc_channel_config_t;
enum { LEDC_LOW_SPEED_MODE, LEDC_TIMER_0, LEDC_AUTO_CLK, GPIO_FLOATING, NVS_READONLY, NVS_READWRITE };
static int ledc_timer_config(const ledc_timer_config_t *t) { return 0; }
static int ledc_channel_config(const ledc_channel_config_t *c) { pulse[c->channel] = 0; return 0; }
static void ledc_set_duty(int m, int ch, uint32_t duty) { pulse[ch] = (int)((duty * 20000ull + 8192) / 16384); }
static void ledc_update_duty(int m, int ch) {}
static void ledc_stop(int m, int ch, int level) { pulse[ch] = 0; }
static void gpio_reset_pin(int g) {} static void gpio_set_pull_mode(int g, int m) {} static void gpio_input_enable(int g) {} static int gpio_get_level(int g) { return 0; }
static int nvs_open(const char *n, int m, nvs_handle_t *h) { *h = 1; return 0; }
static void nvs_close(int h) {} static int nvs_commit(int h) { return 0; }
static int nvs_get_blob(int h, const char *k, void *v, size_t *n) { return 1; } static int nvs_get_u16(int h, const char *k, uint16_t *v) { return 1; }
static int nvs_set_blob(int h, const char *k, const void *v, size_t n) { return 0; } static int nvs_set_u16(int h, const char *k, uint16_t v) { return 0; }
#include "outputs.h"
static int bad;
static void check(bool ok, const char *what) { printf("%s  ESP32-S3, outputs: %s\n", ok ? "ok    " : "FAILED", what); bad += !ok; }
static void sticks(uint8_t p[8], const int v[4], bool arm) {
    uint64_t b = 0; for (int c = 0; c < 4; c++) b |= (uint64_t)v[c] << (10 * c);
    p[0] = p[7] = 0; for (int i = 0; i < 5; i++) p[1 + i] = (uint8_t)(b >> (8 * i)); p[6] = arm ? 128 : 0;
}
static bool feed(const uint8_t *p, int us) { clock_us += us; return out_values(p, 1, false, false); }
int main(void) {
    const uint8_t good[8] = {0x54, 0, 0, 4, 0xc0, 0xbf, 0x6b, 0xcd}, wrong[8] = {0xdc, 0xe8, 0x0d, 0x0d, 0xe2, 0xbb, 0xe2, 0xcf};      // sent and received in Cachaza's test, slot 2908
    check(!feed(good, 4000) && feed(good, 4000), "the first packet moves nothing, the second does");
    const uint16_t before = chan[2]; const bool passed = feed(wrong, 4000);
    check(!passed && !chan_armed && chan[2] == before, "the wrong packet with the arm switch on, seen by Cachaza, does not get through");
    check(feed(good, 4000) && !chan_armed, "and the next good one counts at once");
    uint8_t p[8]; const int mid[4] = {512, 512, 0, 512}; sticks(p, mid, true);
    check(!feed(p, 4000) && !chan_armed && feed(p, 4000) && chan_armed, "really arming takes one packet more");
    sticks(p, mid, false); check(!feed(p, 4000) && feed(p, 4000) && !chan_armed, "so does disarming");
    check(!feed(p, 150000) && feed(p, 4000), "after a silence of 0.15 s two packets are needed");
    static const int slot[] = {2000, 4000, 6667, 10000, 20000, 40000}; int most = 0;      // stick end to end in 0.15 s, back and forth
    for (int r = 0; r < 6; r++) { int held = 0, run = 0; for (int k = 0; k < 2000; k++) {
        const int ph = (int)((int64_t)k * slot[r] % 300000), v = ph < 150000 ? ph * 1023 / 150000 : (300000 - ph) * 1023 / 150000, w[4] = {v, 512, v, 512};
        sticks(p, w, false); run = feed(p, slot[r]) ? 0 : run + 1; if (k > 2 && run > held) held = run; }
        printf("        a packet every %5.1f ms: at most %d held in a row\n", slot[r] / 1000., held); if (r < 5 && held > most) most = held; }
    check(most <= 1, "a stick moved end to end in 0.15 s is never held back twice in a row, up to 20 ms per packet");
    clock_us += 200000; memset(full_packet, 0, 13); full_packet[3] = 4;
    #define FULL() (clock_us += 10000, out_values(full_packet, 1, false, true))
    const bool f1 = FULL(), f2 = FULL(); full_packet[0] = 128; const bool f3 = FULL(), f4 = FULL();
    check(!f1 && f2 && !f3 && f4 && chan_armed, "the same in the Full modes");
    return bad != 0;
}
