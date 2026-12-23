// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// A challenge prevents a stale serial transcript from starting another run.
// It is local operator confirmation, not authentication.
#define COMBO_BENCH_TAG "BENCH LINK"
static bool combo_confirm(const char *line, bool *rf) {
    static char expected[40];
    static int64_t expires;
    static bool spent;
    bool usb=burst_serial_port()==BURST_SERIAL_USB;
    bool confirmed=usb && !spent && expected[0] && esp_timer_get_time()<expires &&
                   !strcmp(line,expected);
    expected[0]=0;
    if (confirmed) {
        spent=true;  // even a rejected profile or a timeout consumes the request
        *rf=true;
        return true;
    }
    if (!strncmp(line,"BENCH",5)) {
        if (usb && !spent && !strcmp(line,"BENCH?")) {
            snprintf(expected,sizeof expected,"%s %08lx",COMBO_BENCH_TAG,(unsigned long)esp_random());
            expires=esp_timer_get_time()+8000000;
            ELRS_REPLY("IDLE %s\n",expected);
        } else ELRS_REPLY("ERR rejected\n");
        return true;
    }
    return false;
}

static bool combo_command(const char *line) {
    bool rf=false;
    if (combo_confirm(line,&rf) && !rf) return true;
    if (!rf && strcmp(line,"CHECKRX")) return false;
    if (frequency_mhz!=2440 || s3_fofs || !gain_applied ||
        gain_mode!=GAIN_MANUAL || gain_code!=63) {
        ELRS_REPLY("ERR profile\n"); return true;
    }
    uint8_t u[6];
    if (!elrs_uid_load(u)) { ELRS_REPLY("ERR no NVS binding\n"); return true; }
    // The decoder and chirp table both use the captured link's chirp orientation.
    memset(&combo,0,sizeof combo);
    prep_chirps();
    combo.active=true; combo.u4=u[4]; combo.rf=rf;
    combo.deadline=0x7fffffffffffffffLL;
    elrs_req_ring=false;
    elrs_req_hop=true;
    unsigned uid=((unsigned)u[2]<<24)|((unsigned)u[3]<<16)|((unsigned)u[4]<<8)|u[5];
    elrs_dual_run(0xFFFFFFFFu,uid,250,false);
    combo.active=false;
    ELRS_REPLY("STATS attempts=%u errors=%u resumed=%u\n",combo.attempts,combo.errors,combo.resumed);
    if (rf) {
        const char *state=!combo.attempts ? "SKIPPED" : combo.errors ? "ERROR" :
                          combo.resumed ? "PLAYED RX_RESUMED" : "PLAYED NO_FRESH_RX";
        ELRS_REPLY("LOCAL %s\n",state);
    }
    ELRS_REPLY("SUMMARY slots=%u planned=%u sync=%u reject=%u rc=%u armed=%u rssi=%d snrq=%d adc=%d\n",
               combo.candidates,combo.planned,combo.rx.match_count,combo.rx.rejected_sync,
               combo.rx.rc_count,combo.rx.armed_count,combo.rx.rssi,combo.rx.snr_q4,combo.rx.latency);
    return true;
}

static void combo_link_start(void) {
    uint8_t u[6];
    out_load(); ser_start(); bind_run=bind_wanted();
    if (bind_run) { const uint8_t k[6]={0,0,0,0,4,4}; memcpy(u,k,6); bind_end=esp_timer_get_time()+60000000; ELRS_REPLY("TXS bind mode\n"); }       // gives ELRS' checksum start for binding
    else if (!elrs_uid_load(u)) return;
    memset(&combo,0,sizeof combo);
    model_load(); if (bind_run) rate_force=21;
    prep_chirps();
    combo.active=true; combo.u4=u[4]; combo.rf=true;
    combo.deadline=0x7fffffffffffffffLL;
#if CONFIG_IDF_TARGET_ESP32S3
    if (tx_auto && !bind_run) { tune.on=1; combo.last_ack_time=esp_timer_get_time(); }       // replies from power-on, as an ordinary receiver: only in the telemetry slots of our own transmitter
#endif
    elrs_req_ring=false;
    elrs_req_hop=true;
    unsigned uid=((unsigned)u[2]<<24)|((unsigned)u[3]<<16)|((unsigned)u[4]<<8)|u[5];
    elrs_dual_run(0xFFFFFFFFu,uid,250,false);
    combo.active=false;
    ELRS_REPLY("STATS attempts=%u errors=%u resumed=%u\n",combo.attempts,combo.errors,combo.resumed);
    ELRS_REPLY("LINKDBG data_sent=%u acks=%u\n",combo.data_sent,combo.data_acks);
}
