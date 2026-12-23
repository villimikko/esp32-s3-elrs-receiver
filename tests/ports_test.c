// SPDX-License-Identifier: GPL-3.0-or-later
// PC test of the classic ESP32's channels and serial frames. "frames" prints them for random packets: run.sh builds this once with the ESP32-S3's code too
// (tested by host_test and frames.py) and both must print the same. Without it: the rule that keeps noise away from the outputs (trust_packet), and the
// outputs themselves with a made-up clock and pulse hardware: failsafe, arm switch.
#include <stdio.h>
#include <stdlib.h>
#include "serial_frames.h"
#ifdef CHIP_S3
#define CHANNELS_FRAME(ch, l, f) frame_channels(ch, l, false, f)
#define SBUS_FRAME(ch, missed, f) frame_sbus(ch, missed, false, false, f)
#else
#define CHANNELS_FRAME(ch, l, f) frame_channels(ch, l, f)
#define SBUS_FRAME(ch, missed, f) frame_sbus(ch, missed, false, f)
#endif
static uint32_t seed = 1;
static unsigned rnd(void) { seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5; return seed; }
static void show(const uint8_t *f, int n) { for (int i = 0; i < n; i++) printf("%02x", f[i]); puts(""); }
static void frames(void) {
    uint16_t ch[CHANNELS] = {0};
    for (int k = 0; k < 4000; k++) {
        uint8_t p[8], f[64]; for (int i = 0; i < 8; i++) p[i] = (uint8_t)rnd();
        const link_info_t l = {-(int)(rnd() % 128), (int)(rnd() % 101), (int)(rnd() % 40) - 20, 27, (int)(rnd() % 8)};
        printf("%d ", channels_unpack(p, (uint8_t)k, k >= 2000, ch)); for (int c = 0; c < CHANNELS; c++) printf("%d ", crsf_us(ch[c]));
        show(f, CHANNELS_FRAME(ch, &l, f)); show(f, frame_link(&l, f)); show(f, SBUS_FRAME(ch, k & 1, f));
    }
}
#ifndef CHIP_S3
// Stand-ins for the parts of ESP-IDF that outputs.h uses.
static int64_t clock_us; static int pulse[4];           // us, 0: no pulses
#define ESP_OK 0
static void nothing(const char *f, ...) {}
#define ELRS_REPLY nothing
#define portMUX_TYPE int
#define portMUX_INITIALIZER_UNLOCKED 0
#define portENTER_CRITICAL(m) ((void)(m))
#define portEXIT_CRITICAL(m) ((void)(m))
#define pdMS_TO_TICKS(x) (x)
#define vTaskDelay(x) ((void)0)
#define esp_timer_get_time() clock_us
typedef void *esp_timer_handle_t; typedef struct { void (*callback)(void *); const char *name; } esp_timer_create_args_t;
static int esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *h) { *h = pulse; return 0; }
static int esp_timer_start_periodic(esp_timer_handle_t h, int us) { return 0; }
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
static void sticks(uint8_t p[8], const int v[4], bool arm) {
    uint64_t b = 0; for (int c = 0; c < 4; c++) b |= (uint64_t)v[c] << (10 * c);
    for (int i = 0; i < 5; i++) p[1 + i] = (uint8_t)(b >> (8 * i));
    p[0] = p[7] = 0; p[6] = arm ? 128 : 0;
}
static int check(bool ok, const char *what) { printf("%s  classic ESP32, %s\n", ok ? "ok    " : "FAILED", what); return !ok; }
static int trust(void) {
    int bad = 0; uint8_t p[8]; trust_t s = {0}; int64_t t = 1000000; const int mid[4] = {512, 512, 0, 512}, far[4] = {1023, 512, 1023, 512};
    sticks(p, mid, false); const bool first = trust_packet(&s, p, t), second = trust_packet(&s, p, t += 4000);
    bad += check(!first && second, "outputs: the first packet moves nothing, the second does");
    sticks(p, far, false); const bool jump = trust_packet(&s, p, t += 4000), again = trust_packet(&s, p, t += 4000);
    bad += check(!jump && again, "outputs: a jump of the sticks counts with the next packet");
    sticks(p, far, true); const bool arm = trust_packet(&s, p, t += 4000), arm2 = trust_packet(&s, p, t += 4000);
    bad += check(!arm && arm2, "outputs: so does the arm switch");
    const bool late = trust_packet(&s, p, t += 150000), late2 = trust_packet(&s, p, t += 4000);
    bad += check(!late && late2, "outputs: after a silence of 0.15 s two packets are needed");
    int held = 0; for (int k = 0; k < 1000; k++) { const int v = k % 100 < 50 ? k % 50 * 20 : 1000 - k % 50 * 20, w[4] = {v, 512, v, 512}; sticks(p, w, true); held += !trust_packet(&s, p, t += 4000); }
    bad += check(held <= 1, "outputs: a stick moved end to end in 0.2 s waits for nothing");
    // Noise after a loss: every slot fits the checksum with the chance of our decoder's most generous case (2 plain tries and 7 repairs of 1 in 16384 in the first 0.1 s, 2 later).
    enum { LOSSES = 2000000 }; int all = 0, moved = 0;
    for (int n = 0; n < LOSSES; n++) {
        sticks(p, mid, false); s = (trust_t){0}; t = 1000000; trust_packet(&s, p, t); trust_packet(&s, p, t += 4000);
        for (int k = 1; k <= 250; k++) {
            if (rnd() % 16384 >= (k <= 25 ? 9u : 2u)) continue;
            for (int i = 0; i < 8; i++) p[i] = (uint8_t)rnd();
            all++; moved += trust_packet(&s, p, t + k * 4000);
        }
    }
    printf("        noise packets that fit the checksum: %d in %d losses of 1 s, reached the outputs: %d\n", all, LOSSES, moved);
    return bad + check(moved < LOSSES / 5000, "outputs: noise after a loss counts less than once in 5000 losses");
}
// ms of link (one packet every 4 ms) or silence, the outputs' timer every 5 ms.
static void run(int ms, const uint8_t *p) { for (int k = 0; k < ms; k++) { clock_us += 1000; if (p && k % 4 == 0) out_values(p, k / 4, false, clock_us); if (k % 5 == 0) out_tick(NULL); } }
static bool is(int a, int b, int c) { return abs(pulse[0] - a) < 2 && abs(pulse[1] - b) < 2 && abs(pulse[2] - c) < 2; }
static int outputs(void) {
    int bad = 0; uint8_t on[8], off[8]; const int v[4] = {1023, 512, 1023, 512}; sticks(on, v, true); sticks(off, v, false);
    bool pins = true; for (int g = 0; g < 40; g++) pins &= out_pin_ok(g) == !!(0x30EE00010ull >> g & 1); bad += check(pins, "outputs: only the free pins");
    out_apply(0, (out_cfg_t){25, 1, 1500, 0, 1}); out_apply(1, (out_cfg_t){26, 1, 0, 0, 0}); out_apply(2, (out_cfg_t){27, 3, 1000, 1, 0});       // needs arming; no pulses in failsafe; reversed
    run(1000, NULL); bad += check(is(0, 0, 0), "outputs: no pulses before the first packet");
    run(500, on); bad += check(is(1500, 2012, 988), "outputs: armed at power-on does not count");
    run(100, off); bad += check(is(1500, 2012, 988), "outputs: not armed: failsafe value");
    run(100, on); bad += check(is(2012, 2012, 988), "outputs: armed after off");
    bad += check(!out_apply(3, (out_cfg_t){32, 2, 0, 0, 0}), "outputs: no changes while armed");
    run(390, NULL); const bool before = is(2012, 2012, 988); run(20, NULL); bad += check(before && is(1500, 0, 1000), "outputs: failsafe 0.4 s after the last packet");
    clock_us += 4000; out_values(on, 0, false, clock_us); run(6, NULL); bad += check(is(1500, 0, 1000), "outputs: a single packet does not end the failsafe");
    run(50, on); bad += check(is(2012, 2012, 988), "outputs: the link does");
    return bad;
}
#else
static int trust(void) { return 0; }
static int outputs(void) { return 0; }
#endif
int main(int argc, char **argv) { (void)argv; if (argc > 1) { frames(); return 0; } return trust() + outputs() != 0; }
