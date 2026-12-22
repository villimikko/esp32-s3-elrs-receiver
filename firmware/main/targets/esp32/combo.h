// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "telemetry.h"
#ifdef COMBO_RF_LINK
#include "esp_system.h"
#define COMBO_LOG(...) ((void)0)
#else
#define COMBO_LOG(...) ELRS_REPLY(__VA_ARGS__)
#endif
#include "turnaround.h"
static int slow_lead(void); static bool slow_prepare(const uint8_t pkt[8], int32_t slot);        // slow_reply.h
static struct {
    bool active, rf, inhibited;
    unsigned attempts;
    int64_t after;
    unsigned u4, candidates, planned, resumed, errors;
    int64_t deadline, last_plan;
    history_t rx;
#ifdef COMBO_RF_LINK
    unsigned data_state;      // pieces of the demo telemetry frame confirmed so far
    bool data_wait;
    uint8_t data_ack_prev;
    int64_t data_cooldown;
    unsigned data_sent[3], data_acks;
    int64_t started, last_ack_time;
#endif
} combo;

// Called with dual.mux held by the decoder. Never clear a session inhibit
// when the receiver drops lock and starts a new packet history.
static void combo_record(const uint8_t *p, int32_t slot, int64_t stamp, int index,
                         int rssi, int snr, int latency, bool complete) {
    if (!complete) {
        // Keep reconstructed packets out of the measured statistics.
#ifndef COMBO_RF_LINK
        if (combo.rf && (p[0]&3)==0 && (p[6]&128)) combo.inhibited=true;
#endif
        return;
    }
    record_frame(&combo.rx,p,slot,stamp,dual.base,combo.u4,dual.u5,index,rssi,snr,latency);
#ifdef COMBO_RF_LINK
    if (combo.rx.rejected_sync) combo.inhibited=true;
#else
    if (combo.rx.armed_count || combo.rx.rejected_sync) combo.inhibited=true;
#endif
}

static int combo_channel(int32_t slot, int32_t nref, int index) {
    int idx=(index+(slot>>rp->hop)-(nref>>rp->hop))%240;
    if (idx<0) idx+=240;
    return fhss_seq[idx];
}

// Packets received per second since the last call, for the demo texts; measured over 0.9 s or more.
static int link_rate(int64_t now) {
    static int64_t since; static unsigned valid; static int rate;
    if (now-since>900000) {
        if (since) rate=(int)((dual.valid-valid)*1000000LL/(now-since));
        since=now; valid=dual.valid;
    }
    return rate;
}

// For the 250 Hz profile the SFD is 1260 us after the slot edge.
// The previous 3328 us frame ends 672 us before the next edge.
static bool combo_slot(int64_t ref, int32_t nref, int index) {
    int64_t now=esp_timer_get_time();
    if (!tune.on || (rp->slow && !rp->launch)) return false;
#ifdef COMBO_RF_LINK
    if (!combo.started) combo.started=now;
    if ((combo.last_ack_time && now-combo.last_ack_time>15000000LL) ||
        (!combo.last_ack_time && now-combo.started>60000000LL)) {
        combo.data_wait=false; combo.data_state=0; combo.data_cooldown=0; clean_data_ch=-1;
        combo.started=combo.last_ack_time=now; clean_resets++;
        portENTER_CRITICAL(&dual.mux);
        combo.inhibited=false; combo.rx.rejected_sync=0;
        portEXIT_CRITICAL(&dual.mux);
    }
#endif
    if (combo.after) {
        portENTER_CRITICAL(&dual.mux);
        int64_t rc=combo.rx.rc_time;
        portEXIT_CRITICAL(&dual.mux);
        if (rc>combo.after-(reply_now ? 4*rp->us : 0)) {     // decoding runs behind in that case
            combo.resumed++;
            COMBO_LOG("RESUMED delay=%lld\n",(long long)(rc-combo.after));
            combo.after=0;
        }
    }
#ifdef COMBO_RF_LINK
    if (combo.rf && combo.inhibited) return false;
    if (combo.after) return false;
#else
    if (combo.errors || combo.after || (combo.rf && combo.attempts)) return false;
#endif
#ifdef COMBO_RF_LINK
    const int denom=combo.rx.denom;
    if (!denom || now-combo.last_plan<denom*rp->us*3/4) return false;
#else
    const int denom=64;
    if (now-combo.last_plan<500000) return false;
#endif
    int32_t slot=(nref+(int32_t)((now-ref)/rp->us)+denom)&~(denom-1);
    int ch;
#ifdef COMBO_RF_LINK
    ch=combo_channel(slot,nref,index);
    if (ch<0) return false;
#else
    if (combo_channel(slot,nref,index)!=40) return false;
    ch=40;
#endif
    int64_t sfd=ref+(int64_t)(slot-nref)*rp->us;
    const bool late=reply_late && tx_quick && rp->code==27 && !tune.dual;
    if (late!=reply_now) return false;
    const int lead=rp->slow ? slow_lead() : reply_now ? LATE_SETUP : tx_quick && rp->hz==500 ? 700 : clean_lead;
    if (sfd-now>(reply_now ? 4000 : rp->code!=27 ? rp->launch+lead+(rp->slow==2 ? 1500 : 500)+rp->us : tune.dual ? clean_plan_dual : clean_plan) || sfd-now<rp->launch+lead+(reply_now ? 0 : 100)) return false;   // must leave time for the radio setup
    history_t snap;
    bool blocked;
    portENTER_CRITICAL(&dual.mux);
    snap=combo.rx;
    blocked=combo.inhibited;
    portEXIT_CRITICAL(&dual.mux);
    combo.last_plan=now;
    combo.candidates++;
#ifdef COMBO_RF_LINK
    if (!msg_len) msg_next(0);
    const int parts=msg_parts(rp->nb==13 ? 10 : 5);
    if (combo.data_wait && snap.dl_ack_valid && snap.dl_ack != combo.data_ack_prev) {
        combo.data_wait=false;
        if (clean_data_ch>=0) { clean_power(true); clean_learn(true); } clean_prev=1; clean_misses=0;
        combo.data_acks++;
        combo.last_ack_time=now;
        if ((int)combo.data_state < parts - 1) combo.data_state++;
        else { combo.data_state=0; combo.data_cooldown=now+200000; msg_next(link_rate(now)); }
    }
    if (combo.data_wait && clean_data_ch>=0) { clean_power(false); clean_learn(false); clean_prev=0;
        if (++clean_misses>=8) { combo.data_wait=false; combo.data_state=0; clean_misses=0; clean_restarts++; } }
    bool stats_now = combo.data_state == 0 && !combo.data_wait &&
                     (now < combo.data_cooldown || (combo.attempts % 4) == 0);
    bool use_data = !stats_now && (combo.data_state!=0 || combo.data_wait || !clean_crowded(ch));
    const unsigned pkg = (int)combo.data_state < parts - 1 ? combo.data_state + 1 : 0;
#else
    const bool use_data=false;
    const unsigned pkg=0;
#endif
    int64_t launch=sfd+snap.latency-rp->launch;
    uint8_t pkt[8];
    const unsigned seed=combo.rf ? dual.base : 0x1234;
    bool ok=(!combo.rf || !blocked) && prepare_stats(&snap,slot,launch,seed,pkt);
#ifdef COMBO_RF_LINK
    if (ok && use_data) prepare_data(pkt,pkg,slot,seed);
#endif
    if (!ok || launch>=combo.deadline-40000 || ELRS_SERIAL_PENDING()) {
        COMBO_LOG("SLOT sync=%u reject=%u rc=%u armed=%d arm_count=%u ok=%d\n",
                  snap.match_count,snap.rejected_sync,snap.rc_count,snap.armed,
                  snap.armed_count,ok);
        return false;
    }

    if (combo.rf) {
#ifdef COMBO_RF_LINK
        // Continuous link: start PHY setup early; the SX1280 RX window is wide
        // enough that waiting for the worker to free both buffers is not needed.
        // Bank 1 may be lent to the DAC only while core 1 is idle.
        if (tune.dual) {
            elrs_job_t q;           // take back a decode that has not started
            if (xQueueReceive(dual_jobs, &q, 0) == pdTRUE && q.buf >= 0) { int b=q.buf; xQueueSend(dual_free, &b, 0); if (q.whole) { b=1; xQueueSend(dual_free, &b, 0); } }   /* a whole job holds both tokens */
            while ((clean_worker_busy || uxQueueMessagesWaiting(dual_jobs)) && esp_timer_get_time()<launch-1500) esp_rom_delay_us(5);
        }
        else if (!reply_now && esp_timer_get_time() < launch-lead) elrs_wait_until(launch-lead);
        clean_dual_ok=tune.dual && !clean_worker_busy && !uxQueueMessagesWaiting(dual_jobs);
        if (tune.dual && !clean_dual_ok) clean_fallback++;
        if (!reply_now && esp_timer_get_time() < launch-lead) elrs_wait_until(launch-lead);      // reply_now: start at once
#else
        elrs_wait_until(launch-2500);
        // Wait for the decoder to commit the current slot, then start RF setup
        // early enough for the PHY turnaround before the critical 500 us window.
        while (uxQueueMessagesWaiting(dual_free)!=2) {
            if (esp_timer_get_time() > launch-1200) return false;
        }
#endif
    } else {
        elrs_wait_until(launch-950);
        if (uxQueueMessagesWaiting(dual_free)!=2) return false;
    }
    portENTER_CRITICAL(&dual.mux);
    snap=combo.rx;
    bool locked=dual.phase && dual.locked && dual.hop && !dual.ring &&
                dual.nonce_stage==2 &&
                combo_channel(slot,dual.n_ref,dual.idx_ref)==ch;
    int64_t updated=dual.t_ref+(int64_t)(slot-dual.n_ref)*rp->us+snap.latency-rp->launch;
    blocked=combo.inhibited;
    portEXIT_CRITICAL(&dual.mux);
#ifdef COMBO_RF_LINK
    if (!locked || updated-launch>700 || launch-updated>700 || ELRS_SERIAL_PENDING())
        return false;
#else
    if (!locked || updated-launch>60 || launch-updated>60 || ELRS_SERIAL_PENDING())
        return false;
#endif
    if (combo.rf && (blocked || snap.latency<0 || snap.latency>400 ||
                     snap.sync_slot>=snap.rc_slot || snap.rc_slot>=slot)) return false;
    if (!prepare_stats(&snap,slot,updated,seed,pkt)) return false;
#ifdef COMBO_RF_LINK
    if (use_data) {
        prepare_data(pkt,pkg,slot,seed);
        combo.data_ack_prev=snap.dl_ack;
        combo.data_wait=true;
        clean_data_ch=ch;
    }
#endif
    if (rp->slow) { if (!slow_prepare(pkt,slot)) return false; } else plan_packet(pkt);
    combo.planned++;
    combo.attempts++;
    int elapsed=0;
    int status=combo_turnaround(updated+clean_shift,combo.rf,ch,&elapsed);
    clean_last_status=status;
    clean_launch=launch;
    clean_power_apply();
    if (clean_log) ELRS_REPLY("TXR slot=%d ch=%d st=%d data=%d pkg=%u prev=%d lat=%d move=%d rssi=%d lq=%u shift=%d level=%d\n",
        (int)slot,ch,status,(int)use_data,pkg,clean_prev,snap.latency,(int)(updated-launch),snap.rssi,pkt[4],clean_shift,clean_amp);
    clean_prev=-1;
    if (status) combo.errors++;
#ifdef COMBO_RF_LINK
    if (use_data) combo.data_sent[pkg==1?0:pkg==2?1:2]++;
#endif
    combo.after=esp_timer_get_time();
#ifdef COMBO_RF_LINK
    if (use_data)
        COMBO_LOG("FRAME data pkg=%u result=%d total_us=%d ch=%d\n",pkg,status,elapsed,ch);
    else
        COMBO_LOG("FRAME stats result=%d total_us=%d lq=%u rssi=%d snrq=%d age=%lld ch=%d\n",
                  status,elapsed,pkt[4],snap.rssi,snap.snr_q4,
                  (long long)(updated-snap.rc_time),ch);
#else
    COMBO_LOG("FRAME simulated=%d result=%d total_us=%d lq=%u rssi=%d snrq=%d age=%lld\n",
              !combo.rf,status,elapsed,pkt[4],snap.rssi,snap.snr_q4,
              (long long)(updated-snap.rc_time));
#endif
    return true;
}
