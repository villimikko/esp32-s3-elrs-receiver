// SPDX-License-Identifier: GPL-3.0-or-later
// S3 split pipeline only. Ring bank 0 after the first two stage-1 buffers
// holds the chirps. The idle ADC's bank 2 is reused one symbol at a time.
#pragma once
#include "clean_tune.h"
#if CONFIG_SPIRAM || CONFIG_FREERTOS_NUMBER_OF_CORES != 2 || !defined(ELRS_STAGE1_SIMD)
#error "The bench target needs dual-core S3 SIMD burst mode without PSRAM"
#endif
#define WAVES ((uint32_t *)0x3fcb9400u)
enum { NSAMP=1728, NSYM=43, PERIOD=40960, FRAME_US=3328 };
static uint8_t plan[NSYM]; static unsigned plan_n;
static void plan_packet(const uint8_t pkt[8]) {
    unsigned n=0;
    while (n<(unsigned)rp->preamble) plan[n++]=0;
    plan[n++]=8; plan[n++]=16; plan[n++]=64; plan[n++]=64; plan[n++]=65; plan[n++]=1; plan[n++]=1;      // sync word, 2.25 down, 2 fixed
    plan_n=n+encode_li_any(pkt,plan+n,rp->sf,rp->cr);
}
_Static_assert(0x9400 + (3151 + NSAMP*2)*4 <= 0x10000, "bank 0 overrun");
_Static_assert(0x5000 + ELRS_S1_BYTES <= 0x9400, "stage 1 overlap");
_Static_assert(NSAMP <= IQ_WORDS && NSAMP % 4 == 0, "playback length");
_Static_assert(CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ == 240, "clock");
#include "s3_reply.h"

#include "clean.h"
static int slow_play(uint32_t first);
static bool reply_late=true, reply_now;       // reply between recording and filtering the packet before it (250 Hz); in that call now
enum { LATE_SETUP=560, LATE_KEEP=1728 };       // us kept for the setup in that case; words of the recording that playback overwrites
static int tx_setup, tx_setup_max, tx_back, tx_back_max;
#define late_keep CLEAN_BANK1                  // the second half of a whole packet; not in use during a half recording and the reply
static int combo_turnaround(int64_t launch, bool rf, int channel, int *elapsed) {
    int64_t now=esp_timer_get_time();
    if (ELRS_SERIAL_PENDING()) {
        COMBO_LOG("TURN pending now=%lld launch=%lld\n",(long long)now,(long long)launch);
        return -10;
    }
    if (now > launch-100) {
        COMBO_LOG("TURN late now=%lld launch=%lld left=%lld\n",(long long)now,(long long)launch,(long long)(launch-now));
        return -11;
    }
    uint32_t started=esp_cpu_get_cycle_count();
    combo_radio_state_t saved = {0};
    if (rf) {
        if (!combo_radio_idle(&saved)) return -8;
        if (!combo_radio_start(&saved,channel)) { combo_radio_stop(&saved); rx_ready=false; prepare_rx(); return -12; }     // wrong frequency: send nothing
        tx_setup=(esp_cpu_get_cycle_count()-started)/240; if (tx_setup>tx_setup_max) tx_setup_max=tx_setup;
    }
    now=esp_timer_get_time();
    if (ELRS_SERIAL_PENDING() || now > launch-60) {
        if (rf) combo_radio_stop(&saved);
        COMBO_LOG("TURN setup_late left=%lld\n",(long long)(launch-now));
        return -4;
    }
    if (launch-now > 500) elrs_wait_until(launch-500);
    if (ELRS_SERIAL_PENDING() || esp_timer_get_time()>launch-50) {
        if (rf) combo_radio_stop(&saved);
        return -5;
    }
    portDISABLE_INTERRUPTS();
    int64_t remaining=launch-esp_timer_get_time();
    if (remaining<50 || remaining>600 || ELRS_SERIAL_PENDING()) {
        portENABLE_INTERRUPTS();
        if (rf) combo_radio_stop(&saved);
        COMBO_LOG("TURN window remaining=%lld\n",(long long)remaining);
        return -5;
    }
    uint32_t first=esp_cpu_get_cycle_count()+(uint32_t)remaining*240;
    int result=-6;
    if ((int32_t)(first-esp_cpu_get_cycle_count())>12000)
        result=rp->slow ? slow_play(first) : combo_play(first,rf);
    const uint32_t played=esp_cpu_get_cycle_count();
    if (rf) combo_radio_stop(&saved);
    portENABLE_INTERRUPTS();
    if (rf) {
        static int64_t combo_last_recal;
        int64_t now_us=esp_timer_get_time();
        if (!combo_last_recal) combo_last_recal=now_us;
        else if (now_us-combo_last_recal > 300000000LL) {
            rx_recalibrate(2440);
            combo_last_recal=esp_timer_get_time();
        }
        rx_ready=false;
        s3_skip_tune=tx_quick && back_quick; prepare_rx(); s3_skip_tune=false;
        tx_back=(esp_cpu_get_cycle_count()-played)/240; if (tx_back>tx_back_max) tx_back_max=tx_back;
        if (!gain_applied && !result) result=-9;
    }
    *elapsed=(esp_cpu_get_cycle_count()-started)/240;
    return result;
}
