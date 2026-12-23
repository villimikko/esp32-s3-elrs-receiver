// SPDX-License-Identifier: GPL-3.0-or-later
// 250 and 500 Hz: coming back after a loss. When the lock is given up (250 failures), its time, slot number and hop place are kept. The search starts as always,
// but every HOLD_EVERY it is interrupted for one slot at the place where the old link would be now, and for up to four more after a packet there. Two within 100 ms, each with the
// expected slot number in the 14-bit checksum, bring the old lock back; neither of them counts as control data. In noise a slot passes by chance
// once in about 8000, so two of them in about one of 75000 losses of 10 s.
#pragma once
enum { HOLD_EVERY=50000, HOLD_MIN=100 };         // us; packets a lock needs before it is worth keeping
static struct {
    volatile bool on; const elrs_rate_t *rate; int64_t t_ref, t_last; int32_t n_ref; int idx; history_t rx;     // written by core 1 while no slot of it is in the works
    int64_t hit_t; int32_t hit_n;                // first of the two packets
    volatile int more;                           // slots to try right after the first packet
    volatile bool busy;                          // a slot is being recorded or decoded
} hold;
static int hold_on=1, hold_max=12; static unsigned hold_kept, hold_tries, hold_hits, hold_back; static int hold_ms;       // hold_max: s after the last packet; hold_ms: length of the last loss
static float clock_diff; static int32_t clock_n; // clean_cmd.h, elrs_cmd.h
static volatile int32_t ref_n; static int32_t good_from; static int good_run;      // slot in which t_ref was last corrected; first slot of this lock, packets since then
static int hold_left; static int32_t hold_slot;  // core 0: slots left in this turn, last one tried
static int clock_seen=-1;                        // how far clock_diff can be trusted: -1 unknown, 0 one measurement, more: they agree
static inline int64_t hold_drift(int32_t slots) { return (int64_t)((float)slots*rp->us*clock_diff); }
// Core 1, dual.mux held, before the lock is cleared.
static void hold_keep(void) {
    if (!hold_on || rp->slow || !dual.locked || dual.nonce_stage!=2 || good_run<HOLD_MIN || good_run*3<ref_n-good_from || hold.busy) return;
    hold.rate=rp; hold.t_ref=dual.t_ref; hold.n_ref=dual.n_ref; hold.idx=dual.idx_ref; hold.rx=combo.rx;
    hold.t_last=dual.t_ref+(int64_t)(ref_n-dual.n_ref)*rp->us; hold.hit_t=-1000000; hold.more=0; hold.on=true; hold_kept++;
}
// Core 0, while searching: is the next slot one for the old link? Returns how far to move the window, us, or -1.
static int hold_turn(int64_t now, int *shift) {
    static int64_t next; static unsigned turn; static int move;
    if (!hold.on) return -1;
    const int64_t age=now-hold.t_last;
    if (hold.rate!=rp || !hold_on || age>(int64_t)hold_max*1000000) { hold.on=false; return -1; }
    if (hold.busy) {
        if (hold_left<=0) return -1;
        while (hold.busy) vTaskDelay(1);          // the decoder still has the last one, a few ms
        if (!hold.on) { hold_left=0; return -1; }       // the lock is back
    }
    if (hold.more>0) { hold_left=hold.more; hold.more=0; }
    if (hold_left<=0) {
        if (now<next) return -1;
        next=now+HOLD_EVERY; hold_left=1;
        // Where the packet can be by now, against what one recording finds (+-33 us at 250 Hz, +-17 at 500): more places in turn if that is not enough
        const int unsure=6+(int)(age/1000*(clock_seen>0 ? 5 : clock_seen==0 ? 24 : 70)/2000), reach=rp->sf==5 ? 17 : 33, step=rp->sf==5 ? 32 : 60;
        int m=0; while (m<4 && reach+m*step<unsure) m++;
        const int at=(int)(turn++%(unsigned)(2*m+1)); move=(at+1)/2*step*(at&1 ? 1 : -1);
    }
    hold_left--; *shift=move; return 0;
}
// Core 1: result of such a slot.
static void hold_result(bool got, int32_t slot, int64_t t_sfd) {
    hold_tries++;
    if (got) {
        hold_hits++;
        portENTER_CRITICAL(&dual.mux);
        if (hold.on && !dual.locked) {
            if (slot>hold.hit_n && t_sfd-hold.hit_t<100000) {
                dual.t_ref=t_sfd-(int64_t)(slot-hold.n_ref)*rp->us; dual.n_ref=hold.n_ref; dual.idx_ref=hold.idx; combo.rx=hold.rx;
                dual.nonce_stage=2; dual.fail_run=0; dual.phase=true; dual.locked=true; dual.lock_t=t_sfd;
                probe=false; probe_id++; watch_n=watch_ok=0; hop_cur=hop_empty=hop_lone=0; hop_full=false; watch_sync=combo.rx.match_count;
                proof_t=t_sfd; ref_n=slot; good_from=slot-HOLD_MIN; good_run=HOLD_MIN; clock_n=0x7fffffff; hold_ms=(int)((t_sfd-hold.t_last)/1000); hold.on=false; hold_back++;
            } else { hold.hit_n=slot; hold.hit_t=t_sfd; hold.more=4; }
        }
        portEXIT_CRITICAL(&dual.mux);
    }
    __asm__ volatile("memw" ::: "memory"); hold.busy=false;
}
