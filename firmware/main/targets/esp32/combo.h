// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "telemetry.h"
#include "esp_system.h"
#include "turnaround.h"
static const int lead500 = 860;          // us before a 500 Hz reply
static int flrc_lead = 1900, flrc_early = 500;       // us before an FLRC reply: samples and radio setup; extra time for the planning
static bool team_selected(void);
static bool data_busy(void);             // serial_port.h: more telemetry is waiting or will come
static int slow_lead(void); static bool slow_prepare(const uint8_t pkt[8], int32_t slot);        // slow_reply.h
static struct {
    bool active, rf, inhibited;
    unsigned attempts;
    int64_t after;
    unsigned u4, candidates, planned, resumed, errors;
    int64_t deadline, last_plan;
    history_t rx;
    unsigned data_state;      // pieces of the telemetry frame confirmed so far
    bool data_wait;
    uint8_t data_ack_prev;
    int64_t data_cooldown, stats_time;        // stats_time: last link report sent
    int64_t data_time;         // when the last data reply was sent: only a packet from later can confirm it
    unsigned data_sent, data_acks;
    int64_t started, last_ack_time;
} combo;

// Called with dual.mux held by the decoder. Never clear a session inhibit
// when the receiver drops lock and starts a new packet history.
static void combo_record(const uint8_t *p, int32_t slot, int64_t stamp, int index,
                         int rssi, int snr, int latency, bool complete) {
    record_frame(&combo.rx,p,slot,stamp,dual.base,combo.u4,dual.u5,index,rssi,snr,latency);
    if (combo.rx.rejected_sync) combo.inhibited=true;
}

static int combo_channel(int32_t slot, int32_t nref, int index) {
    int idx=(index+(slot>>rp->hop)-(nref>>rp->hop))%240;
    if (idx<0) idx+=240;
    return fhss_seq[idx];
}

// Sends a reply if the next telemetry slot is close. ref, nref, index: packet time, slot number and hop index of the last reference.
// Returns true when it used the radio.
static bool combo_slot(int64_t ref, int32_t nref, int index) {
    int64_t now=esp_timer_get_time();
    if (!tune.on || (rp->slow && !rp->launch)) return false;
    if (!combo.started) combo.started=now;
    if ((combo.last_ack_time && now-combo.last_ack_time>15000000LL) ||
        (!combo.last_ack_time && now-combo.started>60000000LL)) {
        combo.data_wait=false; combo.data_state=0; combo.data_cooldown=0; clean_data_ch=-1;
        combo.started=combo.last_ack_time=now; clean_resets++;
        portENTER_CRITICAL(&dual.mux);
        combo.inhibited=false; combo.rx.rejected_sync=0;
        portEXIT_CRITICAL(&dual.mux);
    }
    if (combo.after) {
        portENTER_CRITICAL(&dual.mux);
        int64_t rc=combo.rx.rc_time;
        portEXIT_CRITICAL(&dual.mux);
        if (rc>combo.after-(reply_now ? 4*rp->us : 0)) {     // decoding runs behind in that case
            combo.resumed++;
            combo.after=0;
        }
    }
    if (combo.rf && combo.inhibited) return false;
    if (!team_selected()) return false;             // team race: only the chosen vehicle answers
    if (combo.after) return false;
    if (combo.rx.rssi && (uint32_t)(now>>10)-combo.rx.rssi_ms>RSSI_BREAK_MS) return false;      // frequent replies: a short break every 2 s for a usable RSSI
    const int denom=combo.rx.denom;
    if (!denom || now-combo.last_plan<denom*rp->us*3/4) return false;
    int32_t slot=(nref+(int32_t)((now-ref)/rp->us)+denom)&~(denom-1);
    int ch;
    ch=combo_channel(slot,nref,index);
    if (ch<0) return false;
    int64_t sfd=ref+(int64_t)(slot-nref)*rp->us;
    const bool late=reply_late && tx_quick && rp->code==27 && !tune.dual;
    if (late!=reply_now) return false;
    const int lead=rp->slow ? slow_lead() : reply_now ? LATE_SETUP : tx_quick && rp->hz==500 ? lead500 : clean_lead;
    const int earliest=reply_now ? 4000 : rp->code!=27 ? rp->launch+lead+(rp->slow==2 ? flrc_early : 500)+rp->us : tune.dual ? clean_plan_dual : clean_plan;
    if (sfd-now>earliest || sfd-now<rp->launch+lead+(reply_now ? 0 : 100)) return false;      // must leave time for the radio setup
    history_t snap;
    bool blocked;
    portENTER_CRITICAL(&dual.mux);
    snap=combo.rx;
    blocked=combo.inhibited;
    portEXIT_CRITICAL(&dual.mux);
    combo.last_plan=now;
    combo.candidates++;
    if (!data_len) data_next();
    const int parts=data_parts(rp->nb==13 ? 10 : 5);
    // Nothing decoded since our last data reply (telemetry 1:2 while decoding runs behind): no news about it yet. Sending the piece again now
    // would flip the transmitter's confirmation bit twice (piece 1), and the next piece would count as confirmed without having arrived.
    const bool news = snap.rc_time > combo.data_time;
    if (combo.data_wait && news && snap.dl_ack_valid && snap.dl_ack != combo.data_ack_prev) {
        combo.data_wait=false;
        if (clean_data_ch>=0) { clean_power(true); clean_learn(true); } clean_prev=1; clean_misses=0;
        combo.data_acks++;
        combo.last_ack_time=now;
        if ((int)combo.data_state < parts - 1) combo.data_state++;
        else { combo.data_state=0; combo.data_cooldown=data_busy() ? 0 : now+1000000; data_next(); }
    }
    if (combo.data_wait && news && clean_data_ch>=0) { clean_power(false); clean_learn(false); clean_prev=0;
        if (++clean_misses>=8) { combo.data_wait=false; combo.data_state=0; clean_misses=0; clean_restarts++; } }
    bool stats_now = (combo.data_wait && !news) || (combo.data_state == 0 && !combo.data_wait &&
                     (now < combo.data_cooldown || (combo.attempts % 4) == 0));
    // A link report may go between two pieces: on a weak link a message takes seconds, do not let the radio wait that long.
    if (now-combo.stats_time>=1000000) stats_now=true;
    if (!data_len) stats_now=true;                      // nothing to tell
    bool use_data = !stats_now && (combo.data_state!=0 || combo.data_wait || !clean_crowded(ch));
    const unsigned pkg = (int)combo.data_state < parts - 1 ? combo.data_state + 1 : 0;
    int64_t launch=sfd+snap.latency-rp->launch;
    uint8_t pkt[8];
    const unsigned seed=combo.rf ? dual.base : 0x1234;
    bool ok=(!combo.rf || !blocked) && prepare_stats(&snap,slot,launch,seed,pkt);
    if (ok && use_data) prepare_data(pkt,pkg,slot,seed);
    if (!ok || launch>=combo.deadline-40000 || ELRS_SERIAL_PENDING()) return false;

    if (combo.rf) {
        // Continuous link: start PHY setup early; the SX1280 RX window is wide
        // enough that waiting for the worker to free both buffers is not needed.
        // Bank 1 may be lent to the DAC only while core 1 is idle.
        if (tune.dual) {
            elrs_job_t q;           // take back a decode that has not started
            if (xQueueReceive(dual_jobs, &q, 0) == pdTRUE && q.buf >= 0) {
                int b=q.buf; xQueueSend(dual_free, &b, 0);
                if (q.whole) { b=1; xQueueSend(dual_free, &b, 0); }      // a whole job holds both tokens
            }
            while ((clean_worker_busy || uxQueueMessagesWaiting(dual_jobs)) && esp_timer_get_time()<launch-1500) esp_rom_delay_us(5);
        }
        else if (!reply_now && esp_timer_get_time() < launch-lead) reply_wait_until(launch-lead);
        clean_dual_ok=tune.dual && !clean_worker_busy && !uxQueueMessagesWaiting(dual_jobs);
        if (tune.dual && !clean_dual_ok) clean_fallback++;
        if (!reply_now && esp_timer_get_time() < launch-lead) reply_wait_until(launch-lead);      // reply_now: start at once
    } else {
        reply_wait_until(launch-950);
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
    if (!locked || updated-launch>700 || launch-updated>700 || ELRS_SERIAL_PENDING())
        return false;
    if (combo.rf && (blocked || snap.latency<0 || snap.latency>400 ||
                     snap.sync_slot>=snap.rc_slot || snap.rc_slot>=slot)) return false;
    if (!prepare_stats(&snap,slot,updated,seed,pkt)) return false;
    if (use_data && combo.data_wait && snap.rc_time > combo.data_time && snap.dl_ack != combo.data_ack_prev) use_data=false;      // confirmed since the first look
    if (use_data) {
        prepare_data(pkt,pkg,slot,seed);
        combo.data_ack_prev=snap.dl_ack;
        combo.data_wait=true;
        clean_data_ch=ch;
    }
    if (rp->slow) { if (!slow_prepare(pkt,slot)) return false; } else plan_packet(pkt);
    combo.planned++;
    combo.attempts++;
    int status=combo_turnaround(updated+clean_shift,combo.rf,ch);
    if (combo.rf) { reply_before=reply_ms; reply_ms=(uint32_t)(esp_timer_get_time()>>10); }
    clean_last_status=status;
    clean_launch=launch;
    clean_power_apply();
    if (clean_log) ELRS_REPLY("TXR slot=%d ch=%d st=%d data=%d pkg=%u prev=%d lat=%d move=%d rssi=%d lq=%u shift=%d level=%d\n",
        (int)slot,ch,status,(int)use_data,pkg,clean_prev,snap.latency,(int)(updated-launch),snap.rssi,pkt[4],clean_shift,clean_amp);
    clean_prev=-1;
    if (status) combo.errors++;
    if (!use_data && !status) combo.stats_time=esp_timer_get_time();
    if (use_data) { combo.data_sent++; combo.data_time=esp_timer_get_time(); }
    combo.after=esp_timer_get_time();
    return true;
}
