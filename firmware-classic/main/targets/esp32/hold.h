// SPDX-License-Identifier: GPL-3.0-or-later
// 250 and 500 Hz: coming back after a loss (from the ESP32-S3). When the lock is given up (250 failures), its time, slot number and hop place are kept. The
// search starts as always, but every HOLD_EVERY it is interrupted for one slot at the place where the old link would be now, and for up to four more after a
// packet there. Two within 100 ms, each with the expected slot number in the 14-bit checksum, bring the old lock back; neither of them counts as control data.
#pragma once
enum { HOLD_EVERY = 50000, HOLD_MIN = 100 };     // us; packets a lock needs before it is worth keeping
static struct {
    volatile bool on; const elrs_rate_t *rate; int64_t t_ref, t_last; int32_t n_ref; int idx; history_t rx;     // written by core 1 while no slot of it is in the works
    int64_t hit_t; int32_t hit_n;                // first of the two packets
    volatile int more;                           // slots to try right after the first packet
    volatile bool busy;                          // a slot is being recorded or decoded
} hold;
static int hold_on = 1, hold_max = 12;           // hold_max: s after the last packet
static unsigned hold_kept, hold_tries, hold_hits, hold_back;
static volatile int32_t ref_n; static int good_run;              // slot of the last packet, packets since the lock
static int64_t proof_t = -1000000, proof_first = -1000000; static unsigned proof_held;      // last packet that counted, last one that waits for a second
static int hold_left; static int32_t hold_slot;  // core 0: slots left in this turn, last one tried
// How much longer the transmitter's slot is than ours (two crystals), as a fraction.
static float clock_diff; static int clock_seen = -1;             // how far it can be trusted: -1 unknown, 0 one measurement, more: they agree
static int64_t clock_at; static int32_t clock_n = 0x7fffffff;
static void clock_learn(int64_t t, int32_t n) {  // t: smoothed packet time in slot n
    const int64_t want = (int64_t)(n - clock_n) * rp->us, got = t - clock_at; static int code;
    if (code != rp->code || n <= clock_n || got > 8000000 || got - want > 2000 || want - got > 2000) { clock_at = t; clock_n = n; code = rp->code; return; }
    if (got < (clock_seen < 0 ? 2000000 : 6000000)) return;         // the packet times waver by some us: a longer time is more exact
    const float d = (float)(got - want) / (float)want;
    if (fabsf(d) < 150e-6f) { if (clock_seen >= 0 && fabsf(d - clock_diff) < 4e-6f) { clock_seen++; clock_diff += (d - clock_diff) / 2; } else { clock_seen = 0; clock_diff = d; } }
    clock_at = t; clock_n = n;
}
static inline int64_t hold_drift(int32_t slots) { return (int64_t)((float)slots * rp->us * clock_diff); }
// Core 1, dual.mux held, before the lock is cleared.
static void hold_keep(void) {
    if (!hold_on || !dual.locked || dual.nonce_stage != 2 || good_run < HOLD_MIN || hold.busy) return;
    hold.rate = rp; hold.t_ref = dual.t_ref; hold.n_ref = dual.n_ref; hold.idx = dual.idx_ref; hold.rx = combo.rx;
    hold.t_last = dual.t_ref + (int64_t)(ref_n - dual.n_ref) * rp->us; hold.hit_t = -1000000; hold.more = 0; hold.on = true; hold_kept++;
}
// Core 0, while searching: is the next slot one for the old link? shift: how far to move the recording, us.
static bool hold_turn(int64_t now, int *shift) {
    static int64_t next; static unsigned turn; static int move;
    if (!hold.on) return false;
    const int64_t age = now - hold.t_last;
    if (!hold_on || hold.rate != rp || age > (int64_t)hold_max * 1000000) { hold.on = false; return false; }
    if (hold.busy) {
        if (hold_left <= 0) return false;
        while (hold.busy) vTaskDelay(1);          // the decoder still has the last one, a few ms
        if (!hold.on) { hold_left = 0; return false; }      // the lock is back
    }
    if (hold.more > 0) { hold_left = hold.more; hold.more = 0; }
    if (hold_left <= 0) {
        if (now < next) return false;
        next = now + HOLD_EVERY; hold_left = 1;
        // Where the packet can be by now, against what one recording finds (+-33 us at 250 Hz, +-17 at 500): more places in turn if that is not enough
        const int unsure = 12 + (int)(age / 1000 * (clock_seen > 0 ? 10 : clock_seen == 0 ? 24 : 70) / 2000), reach = rp->sf == 5 ? 17 : 33, step = rp->sf == 5 ? 32 : 60;
        int m = 0; while (m < 4 && reach + m * step < unsure) m++;
        const int at = (int)(turn++ % (unsigned)(2 * m + 1)); move = (at + 1) / 2 * step * (at & 1 ? 1 : -1);
    }
    hold_left--; *shift = move; return true;
}
// Core 1: result of such a slot.
static void hold_result(bool got, int32_t slot, int64_t t_sfd) {
    hold_tries++;
    if (got) {
        hold_hits++;
        portENTER_CRITICAL(&dual.mux);
        if (hold.on && !dual.locked) {
            if (slot > hold.hit_n && t_sfd - hold.hit_t < 100000) {
                dual.t_ref = t_sfd - (int64_t)(slot - hold.n_ref) * rp->us; dual.n_ref = hold.n_ref; dual.idx_ref = hold.idx; combo.rx = hold.rx;
                dual.nonce_stage = 2; dual.fail_run = 0; dual.phase = true; dual.locked = true; dual.lock_t = t_sfd;
                proof_t = t_sfd; ref_n = slot; good_run = HOLD_MIN; clock_n = 0x7fffffff; hold.on = false; hold_back++;
            } else { hold.hit_n = slot; hold.hit_t = t_sfd; hold.more = 4; }
        }
        portEXIT_CRITICAL(&dual.mux);
    }
    __asm__ volatile("memw" ::: "memory"); hold.busy = false;
}
