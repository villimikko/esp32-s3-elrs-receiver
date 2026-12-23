// SPDX-License-Identifier: GPL-3.0-or-later
// Bench tests; nothing here transmits. TXMISS?: where the missing packets of a locked link go. Every slot is received, not recorded (core 0 was late, by what it did
// before) or recorded without a packet. TXHIDE: recordings are replaced by noise for a while, as if the transmitter were gone; measures the way back.
#pragma once
enum { LOST_OTHER, LOST_REPLY, LOST_SERIAL, LOST_IDLE, LOST_WAIT, LOST_WHYS };
static struct {
    int64_t since; unsigned good, resets, gap[LOST_WHYS], gap_tlm;       // not recorded: by reason; telemetry slots apart
    unsigned tlm, nothing, begun;                // recorded without a packet: telemetry slot, other; recording started > 20 us late
    unsigned late[10], busy[8];                  // received: time against the prediction, 8 us steps from -20. Decoding time, 500 us steps
    int slack, begin;                            // least time left before a recording, us; latest start of one
} lost;
static int lost_why; static int32_t lost_last; static bool lost_on;     // core 0 only
static void lost_clear(void) { memset(&lost, 0, sizeof lost); lost.since = esp_timer_get_time(); lost.resets = dual.dbg_reset; lost.slack = 1 << 20; lost_on = false; }
// Core 0: slot n is recorded next.
static void lost_slot(int32_t n, bool locked) {
    const unsigned denom = combo.rx.denom;
    if (locked && lost_on && n - lost_last < 100)
        for (int32_t s = lost_last + 1; s < n; s++) { if (denom && !(s & (denom - 1))) lost.gap_tlm++; else lost.gap[lost_why]++; }
    lost_on = locked; lost_last = n; lost_why = LOST_OTHER;
}
static struct {
    int ms, gap, how; volatile int left;         // length, pause between two (+ 0..255 ms), 0 a loss, 1 the old link is forgotten, 2 noise that never loses the lock, 10..99 only so many percent of the recordings
    int64_t from, until; bool on, wait;
    unsigned n, sum, max; uint16_t each[12];                       // way back, ms
    volatile unsigned slots, fit, held, wrong;   // decoded noise while locked, the checksum fits, the same at the place of the old link, became control data
} hide;
static uint32_t hide_rand(void) { static uint32_t r = 2463534242u; r ^= r << 13; r ^= r >> 17; r ^= r << 5; return r; }
// Core 0, after a recording. True if it now holds noise.
static bool hide_over(uint32_t *w, unsigned n, int64_t now) {
    if (hide.wait && dual.last_t > hide.until) {
        const unsigned ms = (unsigned)((dual.last_t - hide.until) / 1000); if (hide.n < 12) hide.each[hide.n] = ms;
        hide.n++; hide.sum += ms; if (ms > hide.max) hide.max = ms;
        hide.wait = false; hide.from = now + hide.gap * 1000 + (hide_rand() >> 14);
    }
    if (!hide.left && !hide.on) return false;
    if (!hide.on) {
        if (hide.wait || now < hide.from || !dual.locked) return false;
        hide.on = true; hide.left--; hide.until = now + (int64_t)hide.ms * 1000;
    }
    if (now > hide.until) { hide.on = false; hide.wait = true; if (hide.how == 1) hold.on = false; return false; }
    if (hide.how >= 10 && (int)(hide_rand() >> 8) % 100 >= hide.how) return false;
    for (uint32_t *e = w + n; w < e; w++) *w = hide_rand();
    return true;
}
// Last locks: place in the hop list at time 0 (slots, 0..959; the same for every right lock), how it was found, packets received.
static struct { int16_t place; uint8_t how; int run; } lock_log[8]; static unsigned lock_logs;
static void lock_note(int how) {
    const int64_t at0 = dual.idx_ref * 4 + (dual.n_ref & 3) - dual.t_ref / rp->us;
    lock_log[lock_logs % 8].place = (int16_t)((at0 % 960 + 960) % 960); lock_log[lock_logs % 8].how = (uint8_t)how; lock_logs++; good_run = 0;
}
static bool lost_command(const char *l) {
    if (!strcmp(l, "TXMISS?")) {
        char o[250]; int n = 0; snprintf(o, sizeof o, "TXS miss ms=%d good=%u ratio=%u gap tlm=%u reply=%u serial=%u idle=%u wait=%u other=%u none tlm=%u other=%u begun=%u resets=%u slack=%d latest=%d",
            (int)((esp_timer_get_time() - lost.since) / 1000), lost.good, combo.rx.denom, lost.gap_tlm, lost.gap[LOST_REPLY], lost.gap[LOST_SERIAL], lost.gap[LOST_IDLE], lost.gap[LOST_WAIT],
            lost.gap[LOST_OTHER], lost.tlm, lost.nothing, lost.begun, dual.dbg_reset - lost.resets, lost.slack, lost.begin);
        ELRS_REPLY("%s\n", o); n = snprintf(o, sizeof o, "TXS late");
        for (int i = 0; i < 10; i++) n += snprintf(o + n, sizeof o - n, " %u", lost.late[i]);
        n += snprintf(o + n, sizeof o - n, " busy");
        for (int i = 0; i < 8; i++) n += snprintf(o + n, sizeof o - n, " %u", lost.busy[i]);
        ELRS_REPLY("%s\n", o); lost_clear(); lost_why = LOST_SERIAL; return true;
    }
    int ms, times = 1, gap = 2000, how = 0;
    if (sscanf(l, "TXHIDE %d %d %d %d", &ms, &times, &gap, &how) >= 1 && ms > 0 && ms <= 60000) {      // ms, times, pause, how
        memset(&hide, 0, sizeof hide); hide.ms = ms; hide.gap = gap; hide.how = how; hide.left = times; ELRS_REPLY("TXOK hide\n"); return true;
    }
    if (!strcmp(l, "TXA?")) {
        char o[250]; int n = 0;
        ELRS_REPLY("TXS acq rate=%d sfd=%u packets=%u resets=%u jobs=%u wrongslot=%u phase=%d stage=%d locked=%d locks=%u\n", rp->hz, dual.sfd_hits, dual.acq_pkts, dual.dbg_reset, dual.done_jobs, dual.nonce_err, dual.phase, dual.nonce_stage, dual.locked, lock_logs);
        for (unsigned i = lock_logs > 8 ? lock_logs - 8 : 0; i < lock_logs; i++) n += snprintf(o + n, sizeof o - n, " %d/%d/%d", lock_log[i % 8].place, lock_log[i % 8].how, lock_log[i % 8].run);
        o[n] = 0; ELRS_REPLY("TXS locks%s now %d\n", o, good_run); return true;
    }
    if (!strcmp(l, "TXHIDE?")) {
        char o[250]; int n = 0; snprintf(o, sizeof o, "TXS hide n=%u avg=%u max=%u left=%d waiting=%d noise slots=%u fit=%u held=%u wrong=%u hold kept=%u tries=%u hits=%u back=%u single=%u clock=%.1f/%d", hide.n,
            hide.n ? hide.sum / hide.n : 0, hide.max, hide.left + hide.on, hide.wait, hide.slots, hide.fit, hide.held, hide.wrong, hold_kept, hold_tries, hold_hits, hold_back, proof_held, (double)(clock_diff * 1e6f), clock_seen);
        ELRS_REPLY("%s\n", o); n = snprintf(o, sizeof o, "TXS each");
        for (unsigned i = 0; i < hide.n && i < 12; i++) n += snprintf(o + n, sizeof o - n, " %u", hide.each[i]);
        ELRS_REPLY("%s\n", o); return true;
    }
    if (sscanf(l, "TXHOLD %d %d", &hold_on, &hold_max) >= 1) { ELRS_REPLY("TXOK hold=%d max=%d\n", hold_on, hold_max); return true; }
    return false;
}
