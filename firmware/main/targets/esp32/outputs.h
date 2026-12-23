// SPDX-License-Identifier: GPL-3.0-or-later
// Servo and motor controller outputs: 50 Hz pulses of 988 to 2012 us from the stick values, and a failsafe.
// Nothing is driven until an output is set up with TXOUT, and no pulses are sent before the first packet. The pulses come from hardware (LEDC). One timer
// does all changes, apart from the receiver code: if packets stop for out_fs_ms, for any reason, it goes to the failsafe value by itself.
#pragma once
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_rom_gpio.h"
enum { OUT_MAX=4, OUT_BITS=14, OUT_HZ=50 };
typedef struct { uint8_t gpio, ch; uint16_t fs_us; int8_t reverse; } out_cfg_t;       // ch 1 to 4: sticks, 5: arm switch, 0: off. fs_us 0: no pulses in failsafe
static out_cfg_t out_cfg[OUT_MAX]; static uint16_t out_fs_ms=500, out_now[OUT_MAX];
static volatile uint16_t out_ch[5]; static volatile uint32_t out_ms; static volatile bool out_seen;       // values and time of the last packet
static unsigned out_failsafes; static bool out_lost=true; static esp_timer_handle_t out_timer;
static inline uint32_t out_clock(void) { return (uint32_t)(esp_timer_get_time()/1000); }
// From the receiver, only for packets that count (elrs_cmd.h).
static void out_values(const uint16_t ch[4], bool armed) {
    for (int k=0; k<4; k++) out_ch[k]=ch[k];
    out_ch[4]=armed ? 1023 : 0; out_ms=out_clock(); __asm__ volatile("memw" ::: "memory"); out_seen=true;
}
static bool out_pin_ok(int gpio) { return gpio>=1 && gpio<=9; }       // the free pads of the XIAO ESP32-S3: D0 to D5 and D8 to D10
static void out_write(int k, int us) {
    if (us==out_now[k]) return;
    out_now[k]=(uint16_t)us;
    ledc_set_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)k,(uint32_t)(((uint64_t)us*OUT_HZ*(1u<<OUT_BITS)+500000)/1000000));
    ledc_update_duty(LEDC_LOW_SPEED_MODE,(ledc_channel_t)k);
}
static void out_tick(void *arg) {
    (void)arg;
    const bool lost=!out_seen || out_clock()-out_ms > out_fs_ms;
    if (lost && !out_lost) out_failsafes++;
    out_lost=lost;
    for (int k=0; k<OUT_MAX; k++) {
        const out_cfg_t c=out_cfg[k]; if (!c.ch) continue;
        int v=out_ch[c.ch-1]; if (c.reverse) v=1023-v;
        out_write(k,!out_seen ? 0 : lost ? c.fs_us : 988+(v*1024+511)/1023);
    }
}
static bool out_start(int k) {
    const out_cfg_t c=out_cfg[k]; static bool timer_ok;
    if (!c.ch || !out_pin_ok(c.gpio)) return false;
    if (!timer_ok) {
        const ledc_timer_config_t t={.speed_mode=LEDC_LOW_SPEED_MODE,.duty_resolution=(ledc_timer_bit_t)OUT_BITS,.timer_num=LEDC_TIMER_0,.freq_hz=OUT_HZ,.clk_cfg=LEDC_AUTO_CLK};
        if (ledc_timer_config(&t)!=ESP_OK) return false;
        timer_ok=true;
    }
    const ledc_channel_config_t l={.gpio_num=c.gpio,.speed_mode=LEDC_LOW_SPEED_MODE,.channel=(ledc_channel_t)k,.timer_sel=LEDC_TIMER_0,.duty=0,.hpoint=0};
    out_now[k]=0; if (ledc_channel_config(&l)!=ESP_OK) return false;
    if (!out_timer) {
        const esp_timer_create_args_t a={.callback=out_tick,.name="outputs"};
        if (esp_timer_create(&a,&out_timer)!=ESP_OK || esp_timer_start_periodic(out_timer,5000)!=ESP_OK) return false;
    }
    return true;
}
static void out_load(void) {
    nvs_handle_t h; size_t n=sizeof out_cfg;
    if (nvs_open("elrs",NVS_READONLY,&h)!=ESP_OK) return;
    if (nvs_get_blob(h,"out",out_cfg,&n)!=ESP_OK || n!=sizeof out_cfg) memset(out_cfg,0,sizeof out_cfg);
    nvs_get_u16(h,"outfs",&out_fs_ms); nvs_close(h);
    for (int k=0; k<OUT_MAX; k++) if (out_cfg[k].ch && !out_start(k)) out_cfg[k].ch=0;
}
static bool out_save(void) {
    nvs_handle_t h; if (nvs_open("elrs",NVS_READWRITE,&h)!=ESP_OK) return false;
    const bool ok=nvs_set_blob(h,"out",out_cfg,sizeof out_cfg)==ESP_OK && nvs_set_u16(h,"outfs",out_fs_ms)==ESP_OK && nvs_commit(h)==ESP_OK; nvs_close(h); return ok;
}
// Pulse length on the pin itself, for tests: the pin is read back while it is driven.
static int out_measure(int gpio) {
    gpio_input_enable((gpio_num_t)gpio); int64_t t=esp_timer_get_time(); const int64_t end=t+45000;
    while (gpio_get_level((gpio_num_t)gpio)) if (esp_timer_get_time()>end) return -1;
    while (!gpio_get_level((gpio_num_t)gpio)) if (esp_timer_get_time()>end) return 0;
    t=esp_timer_get_time(); while (gpio_get_level((gpio_num_t)gpio)) if (esp_timer_get_time()>end) return -1;
    return (int)(esp_timer_get_time()-t);
}
// TXOUT n gpio channel failsafe_us [reverse] | TXOUT n 0 (off) | TXOUTFS ms | TXOUT? | TXOUTM n (measure)
static bool out_command(const char *l) {
    int n,g=0,c=0,f=0,r=0;
    if (!strcmp(l,"TXOUT?")) {
        char s[320]; int p=snprintf(s,sizeof s,"TXS out failsafe=%dms lost=%d failsafes=%u",out_fs_ms,(int)out_lost,out_failsafes);
        for (int k=0; k<OUT_MAX; k++) if (out_cfg[k].ch) p+=snprintf(s+p,sizeof s-(size_t)p," | %d: gpio=%d ch=%d fs=%d rev=%d now=%dus",k+1,out_cfg[k].gpio,out_cfg[k].ch,out_cfg[k].fs_us,out_cfg[k].reverse,out_now[k]);
        ELRS_REPLY("%s\n",s); return true;
    }
    if (sscanf(l,"TXOUTFS %d",&n)==1) { if (n<100||n>5000) ELRS_REPLY("TXERR range\n"); else { out_fs_ms=(uint16_t)n; ELRS_REPLY(out_save() ? "TXOK saved\n" : "TXERR nvs\n"); } return true; }
    if (sscanf(l,"TXOUTM %d",&n)==1) { if (n<1||n>OUT_MAX||!out_cfg[n-1].ch) ELRS_REPLY("TXERR output\n"); else ELRS_REPLY("TXOK pulse=%dus\n",out_measure(out_cfg[n-1].gpio)); return true; }
    const int got=sscanf(l,"TXOUT %d %d %d %d %d",&n,&g,&c,&f,&r); if (got<2) return false;
    if (n<1||n>OUT_MAX||(g && (got<4||!out_pin_ok(g)||c<1||c>5||(f && (f<800||f>2200))))) { ELRS_REPLY("TXERR args\n"); return true; }
    for (int k=0; g && k<OUT_MAX; k++) if (k!=n-1 && out_cfg[k].ch && out_cfg[k].gpio==g) { ELRS_REPLY("TXERR pin in use\n"); return true; }
    if (out_cfg[n-1].ch) { const int old=out_cfg[n-1].gpio; out_cfg[n-1].ch=0; vTaskDelay(pdMS_TO_TICKS(10)); ledc_stop(LEDC_LOW_SPEED_MODE,(ledc_channel_t)(n-1),0); gpio_reset_pin((gpio_num_t)old); }
    if (g) { out_cfg[n-1]=(out_cfg_t){.gpio=(uint8_t)g,.ch=(uint8_t)c,.fs_us=(uint16_t)f,.reverse=r!=0}; if (!out_start(n-1)) { out_cfg[n-1].ch=0; ELRS_REPLY("TXERR pin\n"); return true; } }
    ELRS_REPLY(out_save() ? "TXOK saved\n" : "TXERR nvs\n"); return true;
}
