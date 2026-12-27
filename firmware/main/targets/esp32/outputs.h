// SPDX-License-Identifier: GPL-3.0-or-later
// Servo and motor controller outputs: 50 Hz pulses of 988 to 2012 us from the stick values, and a failsafe.
// Nothing is driven until an output is set up with TXOUT, and no pulses are sent before the first packet. The pulses come from hardware (LEDC). One timer
// does all changes, apart from the receiver code: if packets stop for out_fs_ms, for any reason, it goes to the failsafe value by itself.
#pragma once
#include "channels.h"
#include "driver/ledc.h"
#include "driver/gpio.h"
#include "esp_rom_gpio.h"
enum { OUT_MAX=4, OUT_BITS=14, OUT_HZ=50 };
typedef struct { uint8_t gpio, ch; uint16_t fs_us; uint8_t reverse, arm; } out_cfg_t;       // ch 1 to 16 (5: arm switch), 0: off. fs_us 0: no pulses in failsafe. arm: failsafe value unless armed
static out_cfg_t out_cfg[OUT_MAX]; static uint16_t out_fs_ms=500, out_now[OUT_MAX];
// Pulse lengths of all channels, the same in CRSF units, the radio's power code.
static volatile uint16_t out_us[CHANNELS]; static uint16_t chan[CHANNELS]; static volatile uint8_t chan_power; static volatile bool chan_armed;
static trust_t out_trust;
static uint8_t team_ch=5, team_pos; static volatile bool team_on=true;       // team race: channel number from 0, wanted position (0: off)
 static volatile bool out_was_off; static volatile uint32_t out_ms; static volatile bool out_seen;       // values and time of the last packet
static unsigned out_failsafes; static bool out_lost=true; static esp_timer_handle_t out_timer;
static inline uint32_t out_clock(void) { return (uint32_t)(esp_timer_get_time()/1000); }
// From the receiver, only for packets that count (elrs_cmd.h).
// Returns false if the packet is meant for another vehicle (team race): then nothing here changes, and the outputs go to their failsafe.
static bool out_values(const uint8_t p[8], int32_t slot, bool hybrid, bool full) {
    static uint16_t in[CHANNELS]; static bool any; static int last;
    if (!any) { any=true; for (int k=0; k<CHANNELS; k++) in[k]=k==4 || k==13 ? 191 : 992; }       // switches that have not arrived yet: middle
    const bool armed=((full ? full_packet[0] : p[6]) & 128)!=0; uint16_t got[CHANNELS]; memcpy(got,in,sizeof got);
    const int power=full ? channels_full(full_packet,hybrid,got) : channels_unpack(p,(uint8_t)slot,hybrid,got);
    if (!trust_values(&out_trust,got,armed,full ? 256 : 205,esp_timer_get_time())) return false;       // waits for the next packet to say the same
    memcpy(in,got,sizeof in); if (power>=0) chan_power=(uint8_t)power;
    const int pos=team_position(in[team_ch]); if (!team_pos) team_on=true; else if (pos==last) team_on=pos==team_pos;       // twice the same position
    last=pos; if (!team_on) return false;
    memcpy(chan,in,sizeof chan);
    for (int k=0; k<CHANNELS; k++) out_us[k]=(uint16_t)crsf_us(chan[k]);
    chan_armed=armed; if (!armed) out_was_off=true;          // armed counts only after the switch has been off once: nothing starts moving at power-on
    out_ms=out_clock(); __asm__ volatile("memw" ::: "memory"); out_seen=true; return true;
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
    out_lost=lost; const bool armed=out_was_off && chan_armed;
    for (int k=0; k<OUT_MAX; k++) {
        const out_cfg_t c=out_cfg[k]; if (!c.ch) continue;
        int v=out_us[c.ch-1]; if (c.reverse) v=3000-v;
        out_write(k,!out_seen ? 0 : lost || (c.arm && !armed) ? c.fs_us : v);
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
    return true;
}
static void out_load(void) {
    const esp_timer_create_args_t a={.callback=out_tick,.name="outputs"};       // also watches the link for the serial port
    if (!out_timer && esp_timer_create(&a,&out_timer)==ESP_OK) esp_timer_start_periodic(out_timer,5000);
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
// Sets up output k (from 0) and stores it. Not while armed: a changed output could start a motor.
static bool out_apply(int k, out_cfg_t c) {
    if (chan_armed && !out_lost) return false;
    if (c.ch) for (int j=0; j<OUT_MAX; j++) if (j!=k && out_cfg[j].ch && out_cfg[j].gpio==c.gpio) return false;
    if (out_cfg[k].ch) { const int old=out_cfg[k].gpio; out_cfg[k].ch=0; vTaskDelay(pdMS_TO_TICKS(10)); ledc_stop(LEDC_LOW_SPEED_MODE,(ledc_channel_t)k,0); gpio_reset_pin((gpio_num_t)old); }
    out_cfg[k]=c; if (c.ch && !out_start(k)) { out_cfg[k].ch=0; return false; }
    return out_save();
}
// TXOUT n gpio channel failsafe_us [reverse] [needs_arm, default 1] | TXOUT n 0 (off) | TXOUTFS ms | TXOUT? | TXOUTM n (measure)
static bool out_command(const char *l) {
    int n,g=0,c=0,f=0,r=0,m=1;
    if (!strcmp(l,"TXOUT?")) {
        char s[420]; int p=snprintf(s,sizeof s,"TXS out failsafe=%dms lost=%d failsafes=%u armed=%d held=%u",out_fs_ms,(int)out_lost,out_failsafes,(int)(out_was_off && chan_armed),out_trust.held);
        for (int k=0; k<OUT_MAX; k++) if (out_cfg[k].ch) p+=snprintf(s+p,sizeof s-(size_t)p," | %d: gpio=%d ch=%d fs=%d rev=%d arm=%d now=%dus",k+1,out_cfg[k].gpio,out_cfg[k].ch,out_cfg[k].fs_us,out_cfg[k].reverse,out_cfg[k].arm,out_now[k]);
        ELRS_REPLY("%s\n",s); return true;
    }
    if (sscanf(l,"TXOUTFS %d",&n)==1) { if (n<100||n>5000) ELRS_REPLY("TXERR range\n"); else { out_fs_ms=(uint16_t)n; ELRS_REPLY(out_save() ? "TXOK saved\n" : "TXERR nvs\n"); } return true; }
    if (sscanf(l,"TXOUTM %d",&n)==1) { if (n<1||n>OUT_MAX||!out_cfg[n-1].ch) ELRS_REPLY("TXERR output\n"); else ELRS_REPLY("TXOK pulse=%dus\n",out_measure(out_cfg[n-1].gpio)); return true; }
    const int got=sscanf(l,"TXOUT %d %d %d %d %d %d",&n,&g,&c,&f,&r,&m); if (got<2) return false;
    if (n<1||n>OUT_MAX||(g && (got<4||!out_pin_ok(g)||c<1||c>16||(f && (f<800||f>2200))))) { ELRS_REPLY("TXERR args\n"); return true; }
    const out_cfg_t o=g ? (out_cfg_t){.gpio=(uint8_t)g,.ch=(uint8_t)c,.fs_us=(uint16_t)f,.reverse=r!=0,.arm=m!=0} : (out_cfg_t){0};
    ELRS_REPLY(out_apply(n-1,o) ? "TXOK saved\n" : "TXERR armed, or pin in use\n"); return true;
}
