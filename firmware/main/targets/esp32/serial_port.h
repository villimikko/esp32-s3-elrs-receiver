// SPDX-License-Identifier: GPL-3.0-or-later
// The receiver's serial port, as on an ordinary ELRS receiver: channels out (CRSF, SBUS, SUMD, DJI RS Pro, MAVLink, DisplayPort), telemetry or a GPS receiver in, and messages from the radio.
// Pads D6 (GPIO43, out) and D7 (GPIO44, in) of the XIAO. Off until TXSER sets a protocol. One task on core 1, below the decoder, does all of it.
#pragma once
#include "driver/uart.h"
#include "esp_rom_gpio.h"
#include "soc/gpio_sig_map.h"
#include "serial_frames.h"
#include "outputs.h"
#include "receiver_menu.h"
#include "hott.h"
#include "joystick_report.h"
enum { SER_CRSF, SER_CRSF_INV, SER_SBUS, SER_SBUS_INV, SER_SUMD, SER_DJI, SER_HOTT, SER_MAVLINK, SER_DISPLAYPORT, SER_GPS, SER_OFF=255 };       // numbers as in ELRS
#define SER_PORT UART_NUM_1
enum { SER_TX=43, SER_RX=44, MAV_BUF=1024, TLM_SLOTS=8 };
static uint8_t ser_proto=SER_OFF, ser_last_pos, ser_source=255, ser_target=1; static volatile bool ser_again; static bool ser_open, ser_loop; static uint8_t ser_now=SER_OFF;
static uint32_t ser_baud=420000; static TaskHandle_t ser_task; static volatile unsigned ser_packets; static uint8_t ser_seq;
static unsigned ser_sent, ser_in_frames, ser_in_bytes, ser_ul_msgs, ser_mav_up, ser_mav_lost, ser_dl_msgs;
static portMUX_TYPE tlm_mux=portMUX_INITIALIZER_UNLOCKED;
// Newest frame of every type waits here for the replies. Slow memory: small and rarely used.
static RTC_DATA_ATTR struct { uint8_t len, fresh, f[64]; } tlm[TLM_SLOTS]; static uint8_t tlm_next;
static uint8_t *mav_buf; static volatile unsigned mav_in, mav_out;       // MAVLink bytes from the vehicle
// From the radio: put together by uplink_data() in telemetry.h, handled in the task.
static volatile link_info_t ser_link;
static bool model_ok(uint8_t asked) { return ((asked ^ elrs_model) & 63)==0; }       // as ELRS: no channels to a vehicle that is not the selected model
static bool tlm_demo;       // TXDEMO 1: send the made-up battery value of crsf_frame.h (bench tests). Otherwise only real values go to the radio
static bool tlm_waiting(void) { for (int k=0; k<TLM_SLOTS; k++) if (tlm[k].fresh) return true; return false; }
static bool data_busy(void) { return ser_now!=SER_OFF || tlm_waiting(); }
static bool ser_answers(uint8_t type) { return type==0x29 || type==0x2B; }           // the settings menu waits for these
static void tlm_put(const uint8_t *f, int len) {
    if (len<4 || len>64) return;
    portENTER_CRITICAL(&tlm_mux); int at=-1, old=0;
    for (int k=0; k<TLM_SLOTS && at<0; k++) if (tlm[k].len && tlm[k].f[2]==f[2] && (f[2]<0x0C || f[2]>0x0E || tlm[k].f[3]==f[3])) at=k;       // speeds, temperatures and cells: one place per source
    for (int k=0; k<TLM_SLOTS && at<0; k++) if (!tlm[k].len) at=k;
    if (at<0) { while (old<TLM_SLOTS-1 && tlm[old].fresh) old++; at=old; }
    memcpy(tlm[at].f,f,(size_t)len); tlm[at].len=(uint8_t)len; tlm[at].fresh=1;
    portEXIT_CRITICAL(&tlm_mux);
}
// Next message for the radio into data_frame; data_len 0 if there is none. Called between replies.
static void data_next(void) {
    if (ser_now==SER_OFF && !ser_dl_msgs) { bool any=false; for (int k=0; k<TLM_SLOTS; k++) any|=tlm[k].fresh; if (!any && tlm_demo) { data_demo(); return; } }
    data_len=0;
    portENTER_CRITICAL(&tlm_mux); int at=-1;
    for (int k=0; k<TLM_SLOTS; k++) if (tlm[k].fresh && ser_answers(tlm[k].f[2])) at=k;
    for (int k=0; k<TLM_SLOTS && at<0; k++) { const int i=(tlm_next+k)%TLM_SLOTS; if (tlm[i].fresh) at=i; }
    if (at>=0) { memcpy(data_frame,tlm[at].f,tlm[at].len); data_len=tlm[at].len; tlm[at].fresh=0; tlm_next=(uint8_t)((at+1)%TLM_SLOTS); }
    else if (mav_buf && mav_in!=mav_out) {
        int n=(int)(mav_in-mav_out); if (n>60) n=60;
        data_frame[0]=0x10; data_frame[1]=(uint8_t)n; for (int k=0; k<n; k++) data_frame[2+k]=mav_buf[(mav_out+(unsigned)k)%MAV_BUF];
        mav_out+=(unsigned)n; data_len=n+2;
    }
    portEXIT_CRITICAL(&tlm_mux); if (data_len) ser_dl_msgs++;
}
static bool menu_local; static uint32_t bind_at;            // the question came from the serial port; when to go to bind mode
static bool team_selected(void) { return team_on; }
static void ser_bind(const uint8_t *m, int n) { if (n>=8 && m[5]==0x10 && m[6]==1 && !chan_armed && bind_store!=3) bind_at=out_clock()+200; }       // CRSF command "bind"
static RTC_DATA_ATTR uint8_t ul_last[8][7]; static unsigned ul_lastn;      // heads of the last messages, for TXSERUL?
static void ser_uplink(void) {                              // a whole message from the radio
    uint8_t m[72]; const int len=ul_len; if (!len) return;
    memcpy(ul_last[ul_lastn++&7],ul_msg,6); ul_last[(ul_lastn-1)&7][6]=(uint8_t)len;
    memcpy(m,ul_msg,sizeof m); __asm__ volatile("memw" ::: "memory"); ul_len=0; ser_ul_msgs++;
    if (m[0]==0x0E) { if (!chan_armed) { elrs_set_setup_flag(1); vTaskDelay(pdMS_TO_TICKS(500)); esp_restart(); } return; }       // "Enable Rx WiFi" on the radio
    if (m[0]==0xFD) { if (ser_now==SER_MAVLINK && m[1] && m[1]<=len-2) { ser_mav_up+=m[1]; if (ser_open) uart_write_bytes(SER_PORT,m+2,m[1]); } return; }
    const int n=m[1]+2; if (n<4 || n>64 || n>len || crsf_crc8(m+2,(unsigned)n-3)!=m[n-1]) return;
    const bool ext=m[2]>=0x28 && m[2]<=0x96 && n>=6; const uint8_t to=ext ? m[3] : 0;
    menu_local=false; if (ext && (to==0xEC || to==0)) { if (m[2]==0x32) ser_bind(m,n); else menu_message(m,n); }
    if (to!=0xEC && ser_open && (ser_now==SER_CRSF || ser_now==SER_CRSF_INV)) { m[0]=0xC8; uart_write_bytes(SER_PORT,m,(size_t)n); }
}
static void ser_configure(void) {
    if (ser_open) { uart_driver_delete(SER_PORT); gpio_reset_pin((gpio_num_t)SER_TX); gpio_reset_pin((gpio_num_t)SER_RX); ser_open=false; }
    const uint8_t p=ser_now=ser_proto; if (p==SER_OFF) return;
    const bool sbus=p==SER_SBUS || p==SER_SBUS_INV || p==SER_DJI, inv=p==SER_CRSF_INV || p==SER_SBUS || p==SER_DJI;       // SBUS is inverted by nature
    const uart_config_t c={.baud_rate=sbus ? 100000 : p==SER_HOTT ? 19200 : p==SER_SUMD || p==SER_DISPLAYPORT || p==SER_GPS ? 115200 : p==SER_MAVLINK ? 460800 : (int)ser_baud,.data_bits=UART_DATA_8_BITS,
        .parity=sbus ? UART_PARITY_EVEN : UART_PARITY_DISABLE,.stop_bits=sbus || p==SER_HOTT ? UART_STOP_BITS_2 : UART_STOP_BITS_1,.source_clk=UART_SCLK_DEFAULT};
    if (uart_driver_install(SER_PORT,512,512,0,NULL,0)!=ESP_OK || uart_param_config(SER_PORT,&c)!=ESP_OK) return;
    esp_rom_gpio_connect_in_signal(GPIO_MATRIX_CONST_ONE_INPUT,U0RXD_IN_IDX,false);       // these pads were the second command port: no commands from the flight controller
    if (uart_set_pin(SER_PORT,SER_TX,SER_RX,UART_PIN_NO_CHANGE,UART_PIN_NO_CHANGE)!=ESP_OK) return;
    uart_set_line_inverse(SER_PORT,inv ? UART_SIGNAL_TXD_INV|UART_SIGNAL_RXD_INV : 0);
    if (p==SER_HOTT) {      // one wire on D6: we only pull it low, a resistor pulls it up, and both hear everything
        gpio_set_pull_mode((gpio_num_t)SER_TX,GPIO_PULLUP_ONLY); gpio_set_direction((gpio_num_t)SER_TX,GPIO_MODE_INPUT_OUTPUT_OD);
        esp_rom_gpio_connect_out_signal(SER_TX,U1TXD_OUT_IDX,false,false); esp_rom_gpio_connect_in_signal(SER_TX,U1RXD_IN_IDX,false);
    } else if (ser_loop) { gpio_input_enable((gpio_num_t)SER_TX); esp_rom_gpio_connect_in_signal(SER_TX,U1RXD_IN_IDX,false); }      // test: read our own output pin
    if (p==SER_MAVLINK && !mav_buf) mav_buf=heap_caps_malloc(MAV_BUF,MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT);
    ser_open=true;
}
// HoTT: ask one device every 150 ms, or 10 ms after an answer; all of them for the first 30 s of a link, later only those that answered. Changed values at once, others every 5 s.
static RTC_DATA_ATTR hott_t hott; static uint32_t hott_ask;
static void hott_run(uint32_t now) {
    static uint32_t start, at; static uint8_t next, second; static bool searching=true;
    if (out_lost && searching) start=now;
    if (now-start>=30000) searching=false;
    if (second && now!=at) { uart_write_bytes(SER_PORT,&second,1); second=0; }
    if ((int32_t)(now-hott_ask)<0) return;
    hott_ask=now+150;
    for (int k=0; k<HOTT_DEVICES; k++) { const int d=next; next=(uint8_t)((next+1)%HOTT_DEVICES); if (searching || hott.present[d]) { const uint8_t c=0x80; hott.n=0; uart_write_bytes(SER_PORT,&c,1); second=hott_id[d]; at=now; break; } }
}
static void hott_answer(uint32_t now) {
    static RTC_DATA_ATTR struct { uint32_t t; uint8_t sum; } sent[HOTT_FRAMES]; uint8_t f[64]; hott_ask=now+10; ser_in_frames++;
    for (int k=0; k<HOTT_FRAMES; k++) { const int n=hott_frame(&hott,k,f); if (n && (f[n-1]!=sent[k].sum || now-sent[k].t>=(k ? 5000u : 1000u))) { sent[k].sum=f[n-1]; sent[k].t=now; tlm_put(f,n); } }
}
static void ser_receive(crsf_stream_t *s) {
    uint8_t b[64]; int n;
    while ((n=uart_read_bytes(SER_PORT,b,sizeof b,0))>0) {
        ser_in_bytes+=(unsigned)n;
        if (ser_now==SER_GPS) { static gps_t gps; uint8_t f[64]; for (int k=0; k<n; k++) { const int len=gps_byte(&gps,(char)b[k],f); if (len) { ser_in_frames++; tlm_put(f,len); } } }
        else if (ser_now==SER_HOTT) { for (int k=0; k<n; k++) if (hott_byte(&hott,b[k])>=0) hott_answer(out_clock()); }
        else if (ser_now==SER_MAVLINK) {
            if (mav_buf && !out_lost) { portENTER_CRITICAL(&tlm_mux); for (int k=0; k<n; k++) { if (mav_in-mav_out<MAV_BUF) mav_buf[mav_in++%MAV_BUF]=b[k]; else ser_mav_lost++; } portEXIT_CRITICAL(&tlm_mux); }
        } else if (ser_now==SER_CRSF || ser_now==SER_CRSF_INV) for (int k=0; k<n; k++) {
            const int len=crsf_byte(s,b[k]); if (!len) continue;
            const uint8_t t=s->b[2]; ser_in_frames++;
            if (t==0x14 || t==0x16) continue;                       // not telemetry (our own, when testing with the loop)
            if (t==0x32 && s->b[0]==0xEC && (len==6 || len==7) && s->b[4]!=0xC8) {       // ELRS' own short commands from the flight controller, only without a link
                if (out_lost && s->b[3]=='b' && s->b[4]=='d' && bind_store!=3) bind_at=out_clock()+200;
                if (out_lost && s->b[3]=='m' && s->b[4]=='m' && len==7) model_store(s->b[5]);
            } else if (t>=0x28 && t<=0x96 && len>=6 && s->b[3]==0xEC) { menu_local=true; if (t==0x32) ser_bind(s->b,len); else menu_message(s->b,len); }
            else if (t>=0x28 && t<=0x96 && len>=6 && s->b[4]>=0xEA) continue;       // claims to come from the radio itself (an echo). Passing it on makes the transmitter send its answers to us instead of the radio, until it is restarted
            else tlm_put(s->b,len);
        }
    }
}
// The XIAO's BOOT button and yellow LED, as on an ordinary receiver. Button for 1 to 4 s: bind mode, longer: Wi-Fi page. Not while armed.
// LED: on: link; slow blinking: searching; two quick blinks: bind mode; quick blinking while the button is held long enough.
static void ser_button_led(uint32_t now) {
    static bool ready, held_down; static uint32_t down; static int shown=-1;
    if (!ready) { ready=true; const gpio_config_t b={.pin_bit_mask=1ull<<0,.mode=GPIO_MODE_INPUT,.pull_up_en=GPIO_PULLUP_ENABLE}, l={.pin_bit_mask=1ull<<21,.mode=GPIO_MODE_OUTPUT}; gpio_config(&b); gpio_config(&l); }
    const bool pressed=!gpio_get_level(GPIO_NUM_0), armed=chan_armed && !out_lost;
    if (pressed && !held_down) { held_down=true; down=now; }
    const uint32_t held=held_down ? now-down : 0;
    if (!pressed && held_down) {
        held_down=false;
        if (!armed && held>=4000) { elrs_set_setup_flag(1); esp_restart(); }
        if (!armed && held>=1000 && bind_store!=3) { bind_start(); }
    }
    const uint32_t t=now%1000; const int on=held>=4000 ? t%100<50 : held>=1000 ? t%250<125 : bind_run ? t<80 || (t>=200 && t<280) : !out_lost ? 1 : t<100;
    if (on!=shown) { shown=on; gpio_set_level(GPIO_NUM_21,!on); }
}
// As on an ordinary receiver: nothing heard from the transmitter since power-on for wifi_after seconds: Wi-Fi page. Never after a link has been there (a loss
// while driving), nor in bind mode, nor once somebody has given commands over USB. The page closes after 5 minutes and the receiver listens again.
static uint8_t tx_auto;            // replies from power-on: off until TXAUTO 1
static uint16_t wifi_after=60; static bool usb_used, wifi_test;       // wifi_after 0: off
static void ser_auto_wifi(uint32_t now) {
    static bool heard, begun; static uint32_t from; if (!begun) { begun=true; from=now; }
    if (out_seen || combo.rx.match_count) heard=true;
    if (usb_joy_connected() && !wifi_test) { from=now; return; }       // a computer uses the joystick: the page would take it away
    if (!wifi_after || bind_run || (!wifi_test && (heard || usb_used)) || now-from<wifi_after*1000u) return;
    ELRS_REPLY("TXS no transmitter heard: Wi-Fi page\n"); elrs_set_setup_flag(1); vTaskDelay(pdMS_TO_TICKS(20)); esp_restart();
}
// USB joystick (usb_joystick.c): with every packet, and once more when the link is lost. Nothing before the first packet.
static void joy_run(void) {
    static unsigned seen; static bool was_lost=true, waiting; const bool lost=out_lost; const unsigned now=ser_packets;
    if (!usb_joy_on || !out_seen) return;
    if (now!=seen || lost!=was_lost) { seen=now; was_lost=lost; waiting=true; }
    if (!waiting && usb_joy_known()) return;
    uint16_t ch[CHANNELS]; portENTER_CRITICAL(&dual.mux); memcpy(ch,chan,sizeof ch); portEXIT_CRITICAL(&dual.mux);
    const joy_report_t r=joy_report(ch,lost); waiting=!usb_joy_send(&r);
}
// TXJOY 1/0: USB as serial port and joystick, or only the serial port; stored, restarts. TXJOY? | TXBOOT: to the boot loader, for flashing
static bool joy_command(const char *l) {
    int v; const bool on=sscanf(l,"TXJOY %d",&v)==1, boot=!strcmp(l,"TXBOOT");
    if (!strcmp(l,"TXJOY?")) { char h[200]; usb_joy_text(h,sizeof h); ELRS_REPLY("%s",h); return true; }
    if (!on && !boot) return false;
    if (on && v!=0 && v!=1) { ELRS_REPLY("TXERR args\n"); return true; }
    if (chan_armed && !out_lost) { ELRS_REPLY("TXERR armed\n"); return true; }        // a restart stops the outputs
    if (on && !usb_joy_store(v)) { ELRS_REPLY("TXERR nvs\n"); return true; }
    ELRS_REPLY(on ? "TXOK saved, restarting\n" : "TXOK boot loader\n"); vTaskDelay(pdMS_TO_TICKS(100));
    if (boot) usb_joy_bootloader();
    esp_restart();
}
static void ser_run(void *arg) {
    (void)arg; static crsf_stream_t in; unsigned seen=0; uint32_t t_rc=0, t_link=0; bool ever=false;
    for (;;) {
        ulTaskNotifyTake(pdTRUE,pdMS_TO_TICKS(3));
        if (ser_again) { ser_again=false; ser_configure(); in.n=0; }
        ser_uplink(); ser_button_led(out_clock()); ser_auto_wifi(out_clock());
        if (bind_at && (int32_t)(out_clock()-bind_at)>=0) { ELRS_REPLY("TXS going to bind mode\n"); vTaskDelay(20); bind_start(); }
        joy_run();
        if (!ser_open) continue;
        ser_receive(&in);
        const uint32_t now=out_clock(); const bool lost=out_lost, fresh=ser_packets!=seen; uint8_t f[80]; int n=0; uint16_t ch[16]; const link_info_t l=ser_link;
        if (!lost) ever=true;
        portENTER_CRITICAL(&dual.mux); memcpy(ch,chan,sizeof ch); portEXIT_CRITICAL(&dual.mux);
        switch (ser_now) {
        case SER_CRSF: case SER_CRSF_INV:                       // channels with every packet, nothing when packets stop: that is CRSF's failsafe
            if (fresh) n=frame_channels(ch,&l,rp->nb==13 && combo.rx.hybrid,f);
            break;
        case SER_SBUS: case SER_SBUS_INV: case SER_DJI: if (ever && now-t_rc>=9 && (!lost || ser_last_pos)) { n=frame_sbus(ch,!fresh,lost,ser_now==SER_DJI,f); t_rc=now; } break;
        case SER_SUMD: if (ever && now-t_rc>=10 && (!lost || ser_last_pos)) { n=frame_sumd(ch,false,f); t_rc=now; } break;
        case SER_HOTT: hott_run(now); break;
        case SER_DISPLAYPORT: if (now-t_rc>=100) { const bool a=chan_armed && !lost; uart_write_bytes(SER_PORT,f,(size_t)frame_displayport(101,a,f)); n=frame_displayport(150,a,f); t_rc=now; } break;
        case SER_MAVLINK:
            if (fresh && now-t_rc>=10) { n=mavlink_channels(&ser_seq,ser_source,ser_target,ch,f); t_rc=now; }
            break;
        }
        if (n) { seen=ser_packets; ser_sent++; uart_write_bytes(SER_PORT,f,(size_t)n); }
        if ((ser_now==SER_CRSF || ser_now==SER_CRSF_INV) && now-t_link>=100) { t_link=now; link_info_t k=l; if (lost) k.lq=0; uart_write_bytes(SER_PORT,f,(size_t)frame_link(&k,f)); }
        if (ser_now==SER_MAVLINK && now-t_link>=10) { t_link=now; link_info_t k=l; if (lost) k.lq=0; uart_write_bytes(SER_PORT,f,(size_t)mavlink_radio(&ser_seq,ser_source,&k,(int)(MAV_BUF-(mav_in-mav_out))*100/MAV_BUF,f)); }
    }
}
static void ser_start(void) {
    nvs_handle_t h; if (nvs_open("elrs",NVS_READONLY,&h)==ESP_OK) { nvs_get_u8(h,"ser",&ser_proto); nvs_get_u8(h,"serfs",&ser_last_pos); nvs_get_u8(h,"txauto",&tx_auto); nvs_get_u16(h,"wifiafter",&wifi_after); nvs_get_u8(h,"teamch",&team_ch); nvs_get_u8(h,"teampos",&team_pos); nvs_get_u8(h,"bindst",&bind_store); if (team_ch>15) team_ch=5; nvs_get_u8(h,"mavsrc",&ser_source); nvs_get_u8(h,"mavdst",&ser_target); nvs_get_u32(h,"serbaud",&ser_baud); nvs_close(h); }
    ser_again=true; if (!ser_task) xTaskCreatePinnedToCore(ser_run,"serial",3584,NULL,3,&ser_task,1);
}
static bool cfg_u8(const char *key, uint8_t v) { nvs_handle_t h; if (nvs_open("elrs",NVS_READWRITE,&h)!=ESP_OK) return false; const bool ok=nvs_set_u8(h,key,v)==ESP_OK && nvs_commit(h)==ESP_OK; nvs_close(h); return ok; }
static void ser_set(uint8_t proto) { ser_proto=proto; cfg_u8("ser",proto); ser_again=true; }
// The settings menu (receiver_menu.h).
static uint8_t menu_out;
static bool menu_mav(int id) { return id==M_TARGET || id==M_SOURCE; }
static bool menu_hidden(int id) { return menu_mav(id) && ser_proto!=SER_MAVLINK; }
static int menu_get(int id) {
    const out_cfg_t c=out_cfg[menu_out];
    switch (id) {
    case M_PROTO: return ser_proto==SER_OFF ? 10 : ser_proto; case M_FAILSAFE: return ser_last_pos; case M_TARGET: return ser_target; case M_SOURCE: return ser_source;
    case M_TEAM_CH: return team_ch-5; case M_TEAM_POS: return team_pos; case M_OUT_N: return menu_out+1; case M_OUT_PAD: return c.ch ? c.gpio : 0; case M_OUT_CH: return c.ch ? c.ch : 1;
    case M_OUT_INV: return c.reverse; case M_OUT_ARM: return c.ch ? c.arm : 1; case M_OUT_FS: return c.fs_us!=0; case M_OUT_POS: return c.fs_us ? c.fs_us : 1500;
    case M_STORE: return bind_store; case M_BIND: return elrs_on_loan() ? 2 : 0; case M_MODEL: return elrs_model;
    }
    return 0;
}
static bool menu_set(int id, int v) {
    out_cfg_t c=out_cfg[menu_out];
    switch (id) {
    case M_PROTO: ser_set(v==10 ? SER_OFF : (uint8_t)v); return true;
    case M_FAILSAFE: ser_last_pos=(uint8_t)v; return cfg_u8("serfs",ser_last_pos);
    case M_TARGET: ser_target=(uint8_t)v; return cfg_u8("mavdst",ser_target); case M_SOURCE: ser_source=(uint8_t)v; return cfg_u8("mavsrc",ser_source);
    case M_TEAM_CH: team_ch=(uint8_t)(v+5); return cfg_u8("teamch",team_ch); case M_TEAM_POS: team_pos=(uint8_t)v; return cfg_u8("teampos",team_pos);
    case M_OUT_N: menu_out=(uint8_t)(v-1); return true;
    case M_OUT_PAD: if (!v) return out_apply(menu_out,(out_cfg_t){0}); if (!c.ch) c=(out_cfg_t){.ch=1,.arm=1}; c.gpio=(uint8_t)v; return out_apply(menu_out,c);
    case M_OUT_CH: if (!c.ch) return false; c.ch=(uint8_t)v; return out_apply(menu_out,c); case M_OUT_INV: if (!c.ch) return false; c.reverse=(uint8_t)v; return out_apply(menu_out,c);
    case M_OUT_ARM: if (!c.ch) return false; c.arm=(uint8_t)v; return out_apply(menu_out,c);
    case M_OUT_FS: if (!c.ch) return false; c.fs_us=v ? (c.fs_us ? c.fs_us : 1500) : 0; return out_apply(menu_out,c); case M_OUT_POS: if (!c.ch || !c.fs_us) return false; c.fs_us=(uint16_t)v; return out_apply(menu_out,c);
    case M_STORE: bind_store=(uint8_t)v; return cfg_u8("bindst",bind_store);
    case M_BIND: {
        const bool loan=elrs_on_loan(); if ((chan_armed && !out_lost) || (bind_store==3 && !loan)) return false;
        if (v==6 && menu_step) { if (loan) { elrs_loan_end(); vTaskDelay(pdMS_TO_TICKS(200)); esp_restart(); } bind_at=out_clock()+200; }
        return true; }
    }
    return false;
}
static void menu_send(const uint8_t *f, int n) { if (menu_local) { if (ser_open) uart_write_bytes(SER_PORT,f,(size_t)n); } else tlm_put(f,n); }
// After a packet that counts, outside the lock (elrs_cmd.h).
static void ser_packet(int rssi, int snr_q4) {
    const int64_t v=(int64_t)combo.rx.valid; const int denom=combo.rx.denom, expected=denom ? 64-64/denom : 64, lq=(100*__builtin_popcountll((uint64_t)v)+expected/2)/expected;
    ser_link.rssi=rssi>-1 ? -1 : rssi; ser_link.lq=lq>100 ? 100 : lq; ser_link.snr=snr_q4/4; ser_link.rate=rp->code; ser_link.power=chan_power;
    if (combo.rx.mavlink && ser_proto!=SER_OFF && ser_proto!=SER_MAVLINK) ser_set(SER_MAVLINK);       // as ELRS: the radio's link mode decides
    if (ser_task) xTaskNotifyGive(ser_task);
}
// TXSER protocol | TXSERFS 0/1 | TXSERLOOP 0/1 (test: own output as input) | TXSERIN hex (test: bytes as if from the flight controller) | TXSER?
static bool ser_command(const char *l) {
    int v;
    if (!strcmp(l,"TXSER?")) { ELRS_REPLY("TXS serial proto=%d open=%d loop=%d sent=%u inbytes=%u inframes=%u up=%u mavup=%u mavwait=%u mavlost=%u down=%u lq=%d rssi=%d stack=%u heap=%u\n",ser_now==SER_OFF ? -1 : ser_now,(int)ser_open,(int)ser_loop,ser_sent,ser_in_bytes,ser_in_frames,ser_ul_msgs,ser_mav_up,mav_in-mav_out,ser_mav_lost,ser_dl_msgs,ser_link.lq,ser_link.rssi,ser_task ? (unsigned)uxTaskGetStackHighWaterMark(ser_task) : 0,(unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL|MALLOC_CAP_8BIT)); return true; }
    if (!strcmp(l,"TXSERUL?")) { char t[220]; int n=0; for (int k=0; k<8; k++) { const uint8_t *q=ul_last[(ul_lastn+(unsigned)k)&7]; n+=snprintf(t+n,sizeof t-(size_t)n," %02x.%02x.%02x.%02x.%02x.%02x/%d",q[0],q[1],q[2],q[3],q[4],q[5],q[6]); } ELRS_REPLY("TXS up=%u%s\n",ul_lastn,t); return true; }
    if (!strcmp(l,"TXSERCH?")) { char t[160]; int n=0; for (int k=0; k<CHANNELS; k++) n+=snprintf(t+n,sizeof t-(size_t)n," %d",crsf_us(chan[k])); ELRS_REPLY("TXS channels us%s armed=%d power=%d team=%d mavlink=%d hybrid=%d hz=%d\n",t,(int)chan_armed,chan_power,(int)team_on,(int)combo.rx.mavlink,(int)combo.rx.hybrid,rp->hz); return true; }
    if (sscanf(l,"TXSERLOOP %d",&v)==1) { ser_loop=v!=0; ser_again=true; ELRS_REPLY("TXOK loop\n"); return true; }
    if (!strcmp(l,"TXSERWIFITEST")) { wifi_test=true; ELRS_REPLY("TXOK as if nothing was ever heard\n"); return true; }       // test, until the restart
    if (sscanf(l,"TXSERWIFI %d",&v)==1) {       // seconds without a transmitter until the Wi-Fi page, 0: never
        nvs_handle_t h; if ((v && v<30) || v<0 || v>3600) { ELRS_REPLY("TXERR range\n"); return true; }
        wifi_after=(uint16_t)v; bool ok=nvs_open("elrs",NVS_READWRITE,&h)==ESP_OK; if (ok) { ok=nvs_set_u16(h,"wifiafter",wifi_after)==ESP_OK && nvs_commit(h)==ESP_OK; nvs_close(h); }
        ELRS_REPLY(ok ? "TXOK saved\n" : "TXERR nvs\n"); return true; }
    if (sscanf(l,"TXSERFS %d",&v)==1) { ser_last_pos=v!=0; ELRS_REPLY(cfg_u8("serfs",ser_last_pos) ? "TXOK saved\n" : "TXERR nvs\n"); return true; }
    if (!strncmp(l,"TXSERIN ",8)) { uint8_t b[60]; int n=0; unsigned x; for (l+=8; n<60 && sscanf(l,"%2x",&x)==1; l+=2) b[n++]=(uint8_t)x; if (ser_open && ser_loop) uart_write_bytes(SER_PORT,b,(size_t)n); ELRS_REPLY("TXOK bytes=%d\n",n); return true; }
    if (sscanf(l,"TXSER %d",&v)==1) { if (v!=-1 && (v<0 || v>SER_GPS)) ELRS_REPLY("TXERR protocol\n"); else { ser_set(v<0 ? SER_OFF : (uint8_t)v); ELRS_REPLY("TXOK saved\n"); } return true; }
    return false;
}
