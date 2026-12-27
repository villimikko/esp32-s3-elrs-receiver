// SPDX-License-Identifier: GPL-3.0-or-later
// Serial control while the link runs. For users: BIND, TXON, TXOFF, MODEL n, TXRATE n (number from rates.h, 0 = search),
// TXN? (packets, replies), TXACQ? (lock), TXHEAT? (chip temperature), TXSR? (slow and FLRC replies), TXFL? (last FLRC packet), TXST? (recording).
// The rest is for bench tests: settings are not stored, and TXT cannot raise the amplitude above the tested level.
#pragma once
static unsigned elrs_tuned_mhz;      // defined in elrs_cmd.h
static const elrs_rate_t *rate_last = &elrs_rates[0];       // the rate of the last link, stored
static void rate_store(void) {
    nvs_handle_t h; rate_last = rp;
    if (nvs_open("elrs", NVS_READWRITE, &h) == ESP_OK) { nvs_set_u8(h, "rate", rp->code); nvs_commit(h); nvs_close(h); }
}
static void model_load(void) {
    nvs_handle_t h; uint8_t r = 0;
    if (nvs_open("elrs", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "model", &elrs_model); nvs_get_u8(h, "rate", &r); nvs_close(h); }
    for (unsigned i = 0; i < sizeof elrs_rates / sizeof *elrs_rates; i++) if (elrs_rates[i].code == r) rp = rate_last = &elrs_rates[i];
}
static bool model_store(uint8_t m) {
    nvs_handle_t h; if (nvs_open("elrs", NVS_READWRITE, &h) != ESP_OK) return false;
    const bool ok = nvs_set_u8(h, "model", m) == ESP_OK && nvs_commit(h) == ESP_OK; nvs_close(h); elrs_model = m; return ok;
}
static float clock_diff;
#include "outputs.h"
#include "serial_port.h"
#include "hal/temperature_sensor_ll.h"
extern int16_t phy_get_tsens_value(void);
static int chip_temp(void) {                 // inside the chip, in C, with the factory correction
    static int fix, known; if (!known) { fix=temperature_sensor_ll_load_calib_param(); known=1; }
    return (int)lrintf(phy_get_tsens_value()-fix/10.f);
}
static int flrc_text(char *h, int n);          // elrs_cmd.h
static int rate_force; static volatile bool rate_again; static bool clean_quit;          // test: stay at this rate number (0 = search); leave the link for the raw commands
static __attribute__((noinline)) void clean_poll(void) {
    char l[128];
    int r=burst_serial_poll_line(l,sizeof l);
    if (r!=1) return;
    usb_used=true;
    if ((!strncmp(l,"BIND",4) || !strcmp(l,"SETUP")) && elrs_setup_command(l)) return;   /* BIND <phrase> | BIND? | BIND - while the link runs */
    if (!strncmp(l,"TXOUT",5) && out_command(l)) return;
    if (!strncmp(l,"TXSER",5) && ser_command(l)) return;
    if (joy_command(l)) return;
    clean_tune_t t=tune;
    t.gsel=0;
    if (!strcmp(l,"TXOFF")) { tune.on=0; ELRS_REPLY("TXOK off\n"); return; }
    if (!strcmp(l,"TXON")) { tune.on=1; combo.last_ack_time=esp_timer_get_time(); ELRS_REPLY("TXOK on\n"); return; }
    if (!strcmp(l,"TXW?")) {     // why are replies skipped? (UID bytes of the sync packet are never printed)
        portENTER_CRITICAL(&dual.mux);
        history_t h=combo.rx;
        const bool inh=combo.inhibited;
        portEXIT_CRITICAL(&dual.mux);
        ELRS_REPLY("TXS why t=%lld matched=%d match=%u reject=%u inhibited=%d cand=%u planned=%u tries=%u rc=%u last=%d rcslot=%d sync=%d good=%d after=%d wait=%d badsync=%u,%u,%u,%u uidok=%u idx=%d rssi=%d snrq=%d lat=%d gap=%d\n",
            (long long)esp_timer_get_time(),h.matched,h.match_count,h.rejected_sync,inh,combo.candidates,combo.planned,combo.attempts,h.rc_count,(int)h.last_slot,(int)h.rc_slot,(int)h.sync_slot,
            __builtin_popcountll(h.valid),combo.after!=0,combo.data_wait,clean_bad[0],clean_bad[1],clean_bad[2],clean_bad[3],clean_bad[4],clean_bad_idx,
            h.rssi,h.snr_q4,h.latency,(int)(h.last_slot-h.rc_slot));
        return;
    }
    int part;
    if (sscanf(l,"TXDEMO %d",&part)==1) { tlm_demo=part!=0; data_len=0; ELRS_REPLY("TXOK demo=%d\n",(int)tlm_demo); return; }
    if (sscanf(l,"TXAUTO %d",&part)==1) { tx_auto=part!=0; ELRS_REPLY(cfg_u8("txauto",tx_auto) ? "TXOK saved\n" : "TXERR nvs\n"); return; }       // replies from power-on (ESP32-S3); stored
    if (sscanf(l,"TXRATE %d",&part)==1) {
        bool ok=part==0;
        for (unsigned i=0; i<sizeof elrs_rates/sizeof *elrs_rates; i++) ok|=elrs_rates[i].code==part;
        if (ok) { rate_again=part && part==rate_force; rate_force=part; clock_diff=0; clock_seen=-1; }     // forgets the clock difference, so that a test starts from nothing
        ELRS_REPLY(ok ? "TXOK rate\n" : "TXERR rate\n"); return;
    }
    if (!strcmp(l,"TXQUIT")) { clean_quit=true; ELRS_REPLY("TXOK quit\n"); return; }
    if (sscanf(l,"TXNAP %d",&part)==1) { nap_on=part; ELRS_REPLY("TXOK nap=%d slept_ms=%d\n",nap_on,(int)(nap_us/1000)); return; }     // 0: wait in a loop instead of sleeping
    if (sscanf(l,"TXREST %d %d %d %d",&rx_rest_mode,&rx_rest_lead,&half_on,&half_level)>=1) { ELRS_REPLY("TXOK rest=%d lead=%d n=%u ms=%d chip=%d chan=%d half=%u\n",rx_rest_mode,rx_rest_lead,rx_rests,(int)(rx_rest_us/1000),chip_rssi,chan_db,half_n); return; }
    if (sscanf(l,"TXPROM %d",&part)==1) { esp_wifi_set_promiscuous(part!=0); ELRS_REPLY("TXOK prom\n"); return; }
    if (!strcmp(l,"TXHEAT?")) { ELRS_REPLY("TXS heat temp=%d raw=%d on=%d amp=%d\n",chip_temp(),(int)phy_get_tsens_value(),(int)tune.on,(int)tune.amp); return; }     // temperature inside the chip, C
    if (!strcmp(l,"TXSR?")) { char h[200]; burst_serial_send(h,slow_text(h,sizeof h)); return; }     // replies at the slow rates
    if (!strcmp(l,"TXFL?")) { char h[160]; burst_serial_send(h,flrc_text(h,sizeof h)); return; }     // last FLRC packet: clearness, offset, repaired errors
    if (!strcmp(l,"TXST?")) {
        ELRS_REPLY("TXS stream ok=%u fails=%u,%u,%u,%u,%u us=%d margin=%d turns=%d score=%.1f phase=%d locked=%d sfd=%u looks=%u tries=%u good=%u valid=%u misses=%u rate=%d dec=%u/%d heap=%u skipped=%u simd=%d ny=%d clock=%.1fppm locks=%u\n",stream_st.ok,stream_st.fail[0],stream_st.fail[1],
            stream_st.fail[2],stream_st.fail[3],stream_st.fail[4],stream_st.us_all,stream_st.late_min,stream_st.turns,(double)stream_score,(int)dual.phase,(int)dual.locked,(unsigned)dual.sfd_hits,clean_aq[0],clean_aq[2],clean_aq[3],
            dual.valid,dual.misses,rp->hz,(unsigned)(clean_cnt[8] ? clean_sum[8]/clean_cnt[8] : 0),clean_top[8],(unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT),clean_skipped,slow_ok,stream_want,(double)(clock_diff*1e6f),clean_synclocks);
        return;
    }
    if (sscanf(l,"MODEL %d",&part)==1 && part>=-1 && part<=63) {    // receiver number for Model Match, -1 = off; stored
        ELRS_REPLY(model_store(part<0 ? 255 : part) ? "TXOK model %d\n" : "TXERR nvs %d\n",part); return; }
    if (!strcmp(l,"TXBENCH")) {      // only with the remote off or on a lost slot: borrows both decode buffers
        int x, y; xQueueReceive(dual_free,&x,portMAX_DELAY); xQueueReceive(dual_free,&y,portMAX_DELAY);
        elrs_dsp_bench((const uint32_t *)ELRS_SAMPLES,16320,(int16_t *)chbuf[0]);
        xQueueSend(dual_free,&x,0); xQueueSend(dual_free,&y,0);
        ELRS_REPLY("TXS bench us: unpack=%d filter=%d old=%d packed=%d maxdiff=%d\n",elrs_bench[0]/240,elrs_bench[1]/240,elrs_bench[2]/240,elrs_bench[3]/240,elrs_bench[5]);
        return;
    }
    int part2;
    if (sscanf(l,"TXNOISE %d %d %d",&part,&part2,&clean_down)>=2) { clean_noise=0; clean_nmem=stream_small; if (rp->slow) { ELRS_REPLY("TXERR rate\n"); return; } clean_noise=part; clean_burst_us=part2; clean_noise_table(part2 ? 20000 : part);
        ELRS_REPLY("TXOK noise signal=%u quiet=%d table=%d\n",(unsigned)clean_sig,clean_low,clean_ntab!=NULL); clean_low=1<<20; return; }
    if (sscanf(l,"TXWHOLE %d",&part)==1) { clean_whole=part!=0; ELRS_REPLY("TXOK whole\n"); return; }
    if (!strcmp(l,"TXB?")) {
        ELRS_REPLY("TXS whole=%d ok=%u fails=%u,%u,%u,%u,%u,%u,%u w0=%d end=%d stop=%d halfdone=%d waited=%d all=%d soft=%u/%u\n",clean_whole,whole_st.ok,
            whole_st.fail[0],whole_st.fail[1],whole_st.fail[2],whole_st.fail[3],whole_st.fail[4],whole_st.fail[5],whole_st.fail[6],
            whole_st.w0,whole_st.end,whole_st.stop,whole_st.us_a,whole_st.us_wait,whole_st.us_all,clean_softs,clean_soft_tries);
        return;
    }
    if (!strcmp(l,"TXS?")) {
        char o[260]; int n=snprintf(o,sizeof o,"TXS steps skipped=%u avg/max",clean_skipped);
        n+=snprintf(o+n,sizeof o-n," simd=%d/%d vec=%d s1diff=%d s23err=%d/1000",elrs_simd_dechirp,elrs_simd_dechirp_ok,elrs_vec_ddc,elrs_vec_s1_diff,elrs_vec_s23_permille);
        for (int i=0; i<9; i++) n+=snprintf(o+n,sizeof o-n," %d:%u/%d",i,(unsigned)(clean_cnt[i] ? clean_sum[i]/clean_cnt[i] : 0),clean_top[i]);
        memset(clean_sum,0,sizeof clean_sum); memset(clean_cnt,0,sizeof clean_cnt); memset(clean_top,0,sizeof clean_top);
        ELRS_REPLY("%s\n",o); return;
    }
    if (sscanf(l,"TXFS4 %d",&part)==1) { clean_fs4=part!=0; elrs_tuned_mhz=0; ELRS_REPLY("TXOK fs4\n"); return; }
    if (sscanf(l,"TXFAST %d",&part)==1) { elrs_fast=part!=0; ELRS_REPLY("TXOK fast=%d\n",elrs_fast); return; }       // the lighter filters
    if (sscanf(l,"TXVEC %d",&part)==1) { elrs_vec_ddc=part!=0; ELRS_REPLY("TXOK vec\n"); return; }
    if (sscanf(l,"TXSIMD %d",&part)==1) { elrs_simd_dechirp=part!=0; ELRS_REPLY("TXOK simd\n"); return; }
    if (sscanf(l,"TXONCE %d",&part)==1) { clean_tune_once=part!=0; ELRS_REPLY("TXOK once\n"); return; }
    if (sscanf(l,"TXSKIP %d",&part)==1) { clean_skip=part!=0; ELRS_REPLY("TXOK skip\n"); return; }
    if (sscanf(l,"TXLATE %d",&part)==1) { reply_late=part!=0; ELRS_REPLY("TXOK late\n"); return; }
    if (sscanf(l,"TXBQ %d",&part)==1) { back_quick=part!=0; ELRS_REPLY("TXOK quick return\n"); return; }
    if (sscanf(l,"TXQT %d",&part)==1) { tx_quick=part!=0; ELRS_REPLY("TXOK quick transmit tuning\n"); return; }
    if (sscanf(l,"TXQUICK %d",&part)==1) { s3_quick=part!=0; ELRS_REPLY("TXOK quick\n"); return; }
    if (!strcmp(l,"TXQ?")) {     // receive retunes: with the stored code, stored code refused, full; steps 0 and 1 in us
        ELRS_REPLY("TXS tune quick=%u refused=%u full=%u avg=%u max=%d skipped=%u unlocked=%u setup=%d/%d back=%d/%d\n",s3_quick_ok,s3_quick_bad,s3_full,
            (unsigned)(clean_cnt[0] ? clean_sum[0]/clean_cnt[0] : 0),clean_top[0],clean_skipped,tx_unlocked,tx_setup,tx_setup_max,tx_back,tx_back_max);
        tx_setup_max=tx_back_max=0; s3_quick_ok=s3_quick_bad=s3_full=clean_skipped=0; clean_sum[0]=clean_cnt[0]=0; clean_top[0]=0; return;
    }
    if (!strcmp(l,"TXMISS?")) {     // where the missing packets went (lost.h), then cleared
        const int64_t now=esp_timer_get_time(); char o[420]; int n=snprintf(o,sizeof o,
            "TXS miss ms=%d good=%u ratio=%d | notrec tlm=%u reply=%u serial=%u idle=%u tune=%u whole=%u late=%u other=%u | rec tlm=%u quiet=%u half=%u whole=%u begun=%u | drops=%u level=%d\nTXS missat pos",
            (int)((now-lost.since)/1000),lost.good,combo.rx.denom,lost.gap_tlm,lost.gap[LOST_REPLY],lost.gap[LOST_SERIAL],lost.gap[LOST_IDLE],lost.gap[LOST_TUNE],lost.gap[LOST_WHOLE],
            lost.gap[LOST_LATE],lost.gap[LOST_OTHER],lost.tlm,lost.quiet,lost.half,lost.whole,lost.begun,dual.dbg_reset-lost.resets,lost_usual);
        for (int i=0; i<4; i++) n+=snprintf(o+n,sizeof o-n," %u",lost.pos[i]);
        ELRS_REPLY("%s",o); n=snprintf(o,sizeof o," sec");
        for (int i=0; i<16; i++) n+=snprintf(o+n,sizeof o-n," %u",lost.sec[i]);
        n+=snprintf(o+n,sizeof o-n," arrive");
        for (int i=0; i<10; i++) n+=snprintf(o+n,sizeof o-n," %u",lost.late[i]);
        n+=snprintf(o+n,sizeof o-n," ch");
        for (int k=0; k<8; k++) { int b=0; for (int i=1; i<80; i++) if (lost.ch[i]>lost.ch[b]) b=i; if (!lost.ch[b]) break; n+=snprintf(o+n,sizeof o-n," %d:%u",b,lost.ch[b]); lost.ch[b]=0; }
        ELRS_REPLY("%s\n",o);
        memset(&lost,0,sizeof lost); lost.since=esp_timer_get_time(); lost.resets=dual.dbg_reset; lost_why=LOST_SERIAL; return;
    }
    if (!strcmp(l,"TXM?")) {     // packets per position after the last reply slot, then cleared
        char o[260]; int n=snprintf(o,sizeof o,"TXS pos");
        for (int i=0; i<16; i++) n+=snprintf(o+n,sizeof o-n," %u",(unsigned)clean_pos[i]);
        memset(clean_pos,0,sizeof clean_pos); ELRS_REPLY("%s\n",o); return;
    }
    if (sscanf(l,"TXREC %d",&part)==1) { ELRS_REPLY("TXOK rec\n"); clean_dump=part; return; }
    if (!strcmp(l,"TXN?")) {     // short receive counters (the full status does not fit in one reply)
        ELRS_REPLY("TXS t=%lld valid=%u misses=%u fixed=%u fixtries=%u gain=%d rssi=%d resets=%u acks=%u tries=%u data=%u err=%u sync=%u reject=%u ratio=%d uplink=%u model=%d/%d rate=%d\n",
            (long long)esp_timer_get_time(),dual.valid,dual.misses,clean_fixed,clean_fix_tries,(int)gain_code,combo.rx.rssi,clean_resets,combo.data_acks,combo.attempts,
            combo.data_sent,combo.errors,combo.rx.match_count,combo.rx.rejected_sync,combo.rx.denom,combo.rx.ul_count,
            combo.rx.model==255 ? -1 : combo.rx.model,elrs_model==255 ? -1 : elrs_model,rp->hz);
        return;
    }
    if (!strcmp(l,"TXT?")) {
        ELRS_REPLY("TXS t=%lld on=%d dual=%d ns=%d amp=%d backoff=%d taper=%d tries=%u err=%u last=%d data=%u acks=%u dualused=%u fallback=%u slack=%d valid=%u misses=%u fill=%d over=%d failat=%d sw=%d launch=%lld own=%d,%d now=%d,%d dyn=%d level=%d changes=%u resets=%u moved=%u restarts=%u avoid=%d lead=%d fix=%d fixtries=%u fixed=%u gain=%d\n",
            (long long)esp_timer_get_time(),tune.on,tune.dual,tune.ns,tune.amp,tune.backoff,tune.taper,combo.attempts,combo.errors,clean_last_status,
            combo.data_sent,combo.data_acks,clean_dual_used,clean_fallback,clean_min_slack,dual.valid,dual.misses,clean_fill_max,clean_dac_over,clean_fail_at,clean_switch,(long long)clean_launch,
            clean_trim_own[0],clean_trim_own[1],clean_trim_now[0],clean_trim_now[1],clean_dyn,clean_amp,clean_changes,clean_resets,clean_moved,clean_restarts,clean_avoid,clean_lead,clean_fix,clean_fix_tries,clean_fixed,(int)gain_code);
        clean_switch=0;
        clean_fill_max=clean_dac_over=0; clean_fail_at=-1;
        clean_min_slack=1<<30;
        return;
    }
    if (sscanf(l,"TXL %d",&clean_log)==1) { ELRS_REPLY("TXOK log\n"); return; }
    int minutes;
    if (sscanf(l,"TXAGE %d",&minutes)==1 && minutes>0 && minutes<=1500) {   // test: make the running link look older
        const int32_t n=minutes*15000/960*960;                              // whole hop cycles keep the channel order
        portENTER_CRITICAL(&dual.mux);
        dual.n_ref-=n; dual.t_ref-=(int64_t)n*4000;
        portEXIT_CRITICAL(&dual.mux);
        ELRS_REPLY("TXOK aged\n"); return;
    }
    int us;
    if (!strcmp(l,"TXFA?")) { char b[160]; snprintf(b,sizeof b,"TXS fa hard=%lu/%lu soft=%lu/%lu sync=%lu/%lu (hits/tries; seeds 1023,1023,63) realsync=%lu full14=%lu\n",
        (unsigned long)clean_sh_hit[0],(unsigned long)clean_sh_n[0],(unsigned long)clean_sh_hit[1],(unsigned long)clean_sh_n[1],
        (unsigned long)clean_sync_hit,(unsigned long)clean_sync_n,(unsigned long)clean_sync_ok,(unsigned long)clean_sync_full);
        ELRS_REPLY(b); snprintf(b,sizeof b,"TXS list on=%d tries=%u ok=%u implausible=%u shadow=%u/%u dmax=%d\n",elrs_list,elrs_list_tries,elrs_list_ok,elrs_list_implaus,elrs_list_shadow_hit,elrs_list_shadow_n,elrs_list_dmax); ELRS_REPLY(b); return; }
    if (sscanf(l,"TXLIST %d",&us)==1 && us>=0 && us<=1) { elrs_list=us; ELRS_REPLY("TXOK list\n"); return; }
    if (!strcmp(l,"TXUNLOCK")) {   // drop the lock, as after a long fade, to time re-acquisition (TXHOLD 0 first: a real search)
        portENTER_CRITICAL(&dual.mux); hold_keep();
        combo.rx = (history_t){0}; dual.phase = false; dual.locked = false; dual.nonce_stage = 0; dual.fail_run = 0; dual.dbg_reset++;
        portEXIT_CRITICAL(&dual.mux);
        ELRS_REPLY("TXOK unlock\n"); return; }
    if (sscanf(l,"TXFINE %d %d %d %d",&fine_on,&fine_flags,&fine_list,&fine_wide)>=1) { ELRS_REPLY("TXOK fine=%d flags=%d ok=%u miss=%u quick=%u predicted=%u full=%u listed=%u n=%d offset=%.2f dt=%.1f noise=%u again=%u again_us=%d left=%d leftmin=%d moves=%u e=%.3f,%.3f\n",fine_on,fine_flags,fine_ok,fine_miss,fine_look[0],fine_look[1],fine_look[2],fine_listed,fine_track.n,(double)fine_track.cfo,(double)fine_track.dt,fine_noise,fine_rounds,fine_us,fine_left,fine_left_min,fine_moves,(double)(fine_e[0]/(fine_e[1]+1)),(double)(fine_e[2]/(fine_e[1]+1))); return; }
    if (sscanf(l,"TXLONG %d",&part)==1) { clean_long=part!=0; prep_chirps(); ELRS_REPLY("TXOK long=%d\n",clean_long); return; }
    if (sscanf(l,"TXMIRROR %d",&part)==1) { elrs_mirror=part; ELRS_REPLY("TXOK mirror=%d\n",(int)elrs_mirror); return; }       // test: with the wrong value nothing may be received
    if (sscanf(l,"TXBLANK %d",&part)==1) { clean_blank_on=part!=0; ELRS_REPLY("TXOK blank=%d blocks=%u recordings=%u\n",clean_blank_on,clean_blanked,clean_blank_runs); return; }       // clearing of short bursts
    if (sscanf(l,"TXHOLD %d %d",&hold_on,&hold_max)>=1) { ELRS_REPLY("TXOK hold=%d max=%d on=%d kept=%u tries=%u hits=%u back=%u lost_ms=%d clock=%.1fppm/%d run=%d\n",hold_on,hold_max,(int)hold.on,hold_kept,hold_tries,hold_hits,hold_back,hold_ms,(double)(clock_diff*1e6f),clock_seen,good_run); return; }     // coming back to the old lock (hold.h): 0 off; how many s
    if (!strcmp(l,"TXPRB?")) { ELRS_REPLY("TXS probe on=%d started=%u passed=%u next=%u givenup=%u placed=%u pattern=%u held=%u\n",(int)probe,probe_stat[0],probe_stat[1],probe_stat[2],probe_stat[3],places_fixed,pattern_drops,proof_held); return; }     // trial of a new lock
    if (!strcmp(l,"TXACQ?")) { char b[200]; snprintf(b,sizeof b,"TXS acq phase=%d locked=%d stage=%d sfd=%u acq=%u resets=%u synclocks=%u caps=%u inphase=%u tries=%u found=%u payload=%u got=%u crc=%u valid=%llu t=%lld\n",
        (int)dual.phase,(int)dual.locked,(int)dual.nonce_stage,(unsigned)dual.sfd_hits,(unsigned)dual.acq_pkts,(unsigned)dual.dbg_reset,clean_synclocks,clean_aq[0],clean_aq[1],clean_aq[2],clean_aq[3],clean_aq[4],(unsigned)dual.dbg_got,(unsigned)dual.dbg_crc,
        (unsigned long long)dual.valid,(long long)esp_timer_get_time()); ELRS_REPLY(b); return; }
    if (sscanf(l,"TXACQ %d %d",&us,&clean_synclock)==2 && us>=4 && us<=250) { clean_acq_fails=us; ELRS_REPLY("TXOK acq\n"); return; }
    if (sscanf(l,"TXSYNC14 %d",&us)==1 && us>=0 && us<=1) { clean_sync14=us; ELRS_REPLY("TXOK sync14\n"); return; }
    if (sscanf(l,"TXRSSIMID %d",&us)==1 && us>=0 && us<=1) { clean_rssi_mid=us; ELRS_REPLY("TXOK rssimid\n"); return; }
    if (sscanf(l,"TXEARLY %d",&us)==1 && us>=0 && us<=80) { clean_early=us; ELRS_REPLY("TXOK early\n"); return; }
    if (sscanf(l,"TXSETTLE %d",&us)==1 && us>=100 && us<=3000) { clean_settle=us; ELRS_REPLY("TXOK settle\n"); return; }
    if (sscanf(l,"TXPLAN %d",&us)==1 && us>=4500 && us<=12000) { clean_plan=us; ELRS_REPLY("TXOK plan\n"); return; }
    if (sscanf(l,"TXPLAND %d",&us)==1 && us>=4500 && us<=17000) { clean_plan_dual=us; ELRS_REPLY("TXOK pland\n"); return; }
    if (sscanf(l,"TXE %d",&us)==1 && us>=1500 && us<=3500) { clean_lead=us; ELRS_REPLY("TXOK lead\n"); return; }
    if (sscanf(l,"TXG %d",&us)==1 && us>=30 && us<=82) {
        gain_code=us; gain_applied=false; rx_ready=false; prepare_rx(); elrs_tuned_mhz=0;
        ELRS_REPLY(gain_applied ? "TXOK gain\n" : "TXERR gain\n"); return;
    }
    if (sscanf(l,"TXF %d",&us)==1) { clean_fix=us!=0; ELRS_REPLY("TXOK repair\n"); return; }
    if (sscanf(l,"TXA %d",&us)==1) { clean_avoid=us!=0; ELRS_REPLY("TXOK avoid\n"); return; }
    if (sscanf(l,"TXO %d",&us)==1 && us>=-300 && us<=300) { clean_shift=us; ELRS_REPLY("TXOK shift\n"); return; }
    if (sscanf(l,"TXP %d",&clean_dyn)==1) { clean_step=clean_want=clean_win_n=clean_win_ok=clean_miss_run=0; clean_hold=0; prep_chirps(); ELRS_REPLY("TXOK dynamic power\n"); return; }
    if (sscanf(l,"TXD %d %d",&clean_trim_set[0],&clean_trim_set[1])==2) { ELRS_REPLY("TXOK trim\n"); return; }
    if (sscanf(l,"TXT %d %d %d %d %d %d %d %d %d %d %d",&t.dual,&t.ns,&t.amp,&t.backoff,&t.taper,&t.mi,&t.mq,&t.di,&t.dq,&t.gsel,&t.gval)<9) { ELRS_REPLY("TXERR args\n"); return; }
    t.ns&=~7;
    // Measured 2026-12-20: backoff does not change IQ playback level, amplitude does (32 -> 128 was +12 dB).
    // So amplitude itself is the level limit. gsel/gval (analog gain trials) are only accepted at reduced amplitude.
    if (t.dual<0||t.dual>1||t.ns<800||t.ns>(t.dual?3120:2600)||t.amp<1||t.amp>32||t.backoff<80||t.backoff>139||
        (t.gsel && t.amp>8)||t.gsel<0||t.gsel>3||t.gval<0||t.gval>1023||
        t.taper<0||t.taper>CLEAN_TMAX||abs(t.mi)>1000||abs(t.mq)>1000||abs(t.di)>2000||abs(t.dq)>2000) { ELRS_REPLY("TXERR range\n"); return; }
    tune=t;
    prep_chirps();
    ELRS_REPLY("TXOK set\n");
}
