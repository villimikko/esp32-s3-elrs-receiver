// SPDX-License-Identifier: GPL-3.0-or-later
// The ESP32-C3 as a receiver: runs without end, finds 250 or 500 Hz by itself, comes back after a loss, gives channel values with a failsafe.
// Commands, start at power-on, serial output: c3serial.h. This file also builds on a PC (tests/).
// Everything runs in one loop with the interrupts off, apart from a moment in every slot: the chip has one core, and recordings start on the microsecond.
#pragma once
#include "c3find.h"
#include "rcout.h"
enum { RUN_FAILSAFE = 500, RUN_LOST = 150, HOLD_FOR = 12000, HOLD_EVERY = 50 };        // ms; packets; ms; ms
typedef struct { uint32_t t; int perf, frac, n, idx, c16, rate; } place_t;            // where the link is: time of slot n's first down-chirp, interval in 1/64 cycles, hop, frequency offset
static struct {
    place_t at; int state, perf_mean, cals, csum; uint32_t last_ms, hold_ms, since, deaf_ms, cut_ms, busy_max, late; int next, lost_ms, turn, centre;      // state 0 searching, 1 locked, 2 searching with the old place kept
    bool deaf, hybrid, stop, seen, fresh, ok; unsigned packets, sticks, locks, back, losses, failsafes, changes, catches, places, hits, sec_n, sec_i, first_ms, ctrl_ms, relock; int32_t hit_n; uint32_t hit_ms, up_ms;
    uint16_t chan[CHANNELS]; uint8_t power; link_info_t link; gate_t gate;
} R;
static inline uint32_t run_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static bool run_pump(void);                                       // the rest of the work between two slots: c3serial.h. False: stop
#define SLOT_OF(rate) (160000000 / (rate))
#define NREC_OF(rate) ((rate) == 500 ? 9600u : 16000u)
#define STEP_OF(rate) ((rate) == 500 ? 2 : 1)
#define LEAD_U (24 * 2 * 13 - 6)                                   // first sample to the second fixed chirp
#define TO_REC (UNIT(13 * SYM / 4) - 24 * 160)                     // first down-chirp to first sample
static void run_rate(int rate) { L_SF = rate == 500 ? 5 : 6; L_N = 1 << L_SF; }
static void run_forward(place_t *p) { const int v = p->perf + p->frac; p->t += (uint32_t)(v >> 6); p->frac = v & 63; p->n++; if ((p->n & 3) == 0) p->idx = (p->idx + 1) % 240; }
static bool run_deaf(void) { if (R.deaf && (int32_t)(run_ms() - R.deaf_ms) >= 0) R.deaf = false; return R.deaf; }

// A SYNC packet of our transmitter: its slot number and place in the hop sequence.
static bool run_sync(const lora_pkt_t *o) { return (o->p[0] & 3) == 2 && o->init == c3_seed && o->p[5] == c3_u4 && !((o->p[6] ^ c3_u5) & 0xc0) && o->p[1] < 240; }
static bool run_right(const lora_pkt_t *o, int n, int idx) {
    return (o->p[0] & 3) == 2 ? run_sync(o) && o->p[1] == idx && o->p[2] == (n & 255) : (o->init ^ c3_seed) == (n & 255);
}
// Record and decode the slot at p. False: too late or nothing there. *early: 1/16 chips.
static bool run_slot(const place_t *p, lora_pkt_t *o, int *early) {
    c3_hop(c3_seq[p->idx]);
    if ((int32_t)(p->t + TO_REC - CYC()) < 1500 || !c3_rec(p->t + TO_REC, NREC_OF(p->rate), 1)) return false;
    c3_filter(NREC_OF(p->rate), STEP_OF(p->rate), 1);
    return lora_track(LEAD_U, p->c16, -1, o, early) && !run_deaf();
}
// Two recordings without a gap, 2 ms: a whole packet that has just started on channel ch. Tells the rate, the time and the slot number (and the hop from a SYNC).
static bool run_catch(int ch, uint32_t start, int first, place_t *p) {
    const uint32_t cut = 2020 * 80;                                 // cycles from the start of one to the start of the other: 2020 samples at 2 MS/s
    uint32_t *const b = IQ_BUFFER; c3_hop(ch); R.catches++;
    if ((int32_t)(start - CYC()) < 1600) start = CYC() + 1600;
    if (!c3_rec(start, 16000, 1)) return false;
    const uint32_t r0 = c3_rec0; if (!c3_rec(r0 + cut, 16000, 0) || run_deaf()) return false;
    c3_box(b, b, 504, 1); L_buf = b; L_n = 504;
    const int sf = find_sf(first);
    c3_box(b + 4032, b + 504, 2000 - 504, 1); memset(b + 2000, 0, 20 * 4); c3_box(b - 16384, b + 2020, 2000, 1);
    if (!sf) run_rate(first == 5 ? 500 : 250);                       // perhaps it started a little later
    int32_t s; int c16, early; lora_pkt_t o; L_n = L_SF == 6 ? 3000 : 2000; if (!lora_sfd(&s, &c16)) return false;
    L_n = 4020;
    for (int a = 0; a < 3; a++) {
        const int sh = a == 0 ? 0 : a == 1 ? -SYM / 2 : SYM / 2; const int32_t at = s + 13 * SYM / 4 + sh;
        if (at < 40 || !lora_track(at, c16, -1, &o, &early)) continue;
        const bool sync = run_sync(&o); if (!sync && !c3_good(&o)) continue;
        *p = (place_t){.t = r0 + (uint32_t)(UNIT(s + sh) - early * 12), .n = sync ? o.p[2] : (o.init ^ c3_seed) & 255, .idx = sync && c3_seq[o.p[1]] == ch ? o.p[1] : -1, .c16 = c16, .rate = L_SF == 5 ? 500 : 250};
        p->perf = (SLOT_OF(p->rate) - (L_mirror ? -c16 : c16) / 5) * 64; return true;
    }
    return false;
}
// The channel comes three times in the hop sequence. Follow all three places at once until one of them has packets on three more hops: that is the link.
// (A wrong place gets one only by a neighbouring channel, about 1 in 15 hops, and control data also needs a SYNC packet with the right place.)
static bool run_place(place_t *p, int ch) {
    struct { int idx, got, hops, bad, last; } c[4]; int n = 0, turn = 0; R.places++;
    for (int i = 0; i < 240 && n < 4; i++) if (p->idx >= 0 ? i == p->idx : c3_seq[i] == ch) { c[n].idx = i; c[n].got = c[n].hops = c[n].bad = 0; c[n++].last = -1; }
    const int start = p->n; if (!n) return false;
    p->idx = 0;
    while (p->n - start < 48) {
        do { run_forward(p); if ((p->n & 3) == 0) for (int i = 0; i < n; i++) c[i].idx = (c[i].idx + 1) % 240; } while ((int32_t)(p->t + TO_REC - CYC()) < 40000 || p->n >> 2 == start >> 2);
        if (!run_pump()) return false;
        int k = -1; for (int i = 0; i < n; i++) if (c[i].bad < 6 && c[i].got && (k < 0 || c[i].got > c[k].got)) k = i;
        for (int j = 0; j < n && k < 0; j++) { const int i = turn++ % n; if (c[i].bad < 6) k = i; }
        if (k < 0) return false;
        place_t q = *p; q.idx = c[k].idx; lora_pkt_t o; int early;
        if (!run_slot(&q, &o, &early) || !run_right(&o, q.n, q.idx)) { c[k].bad++; continue; }
        p->t -= (uint32_t)(early * 12); c[k].bad = 0; c[k].got++; if (c[k].last != q.n >> 2) { c[k].last = q.n >> 2; c[k].hops++; }
        if (c[k].hops >= 3 && c[k].got >= 5) { p->idx = c[k].idx; return true; }
    }
    return false;
}
static void run_begin(const place_t *p) {                           // a new link: control data needs a SYNC packet first
    R.at = *p; run_rate(p->rate); c3_reply_reset(p->rate); R.state = 1; R.locks++; R.next = 0; R.perf_mean = p->perf * 32; R.cals = R.csum = 0; R.gate.last = p->n; R.gate.have = false; R.relock = run_ms() - R.last_ms;
    if (!R.first_ms) R.first_ms = run_ms() - R.up_ms;
}
// The next slot of the lost link: is it there again? Two good packets within 100 ms, neither counts. In noise that happens in about one of 100000 losses.
static void run_hold(void) {
    const uint32_t now = run_ms(); if (now - R.last_ms > HOLD_FOR) { R.state = 0; return; }
    if ((int32_t)(now - R.hold_ms) < 0) return;
    R.hold_ms = now + HOLD_EVERY; run_rate(R.at.rate);
    for (int left = 1; left > 0; left--) {
        const unsigned d = H.denom;
        do run_forward(&R.at); while ((int32_t)(R.at.t + TO_REC - CYC()) < 40000 || (d > 1 && !(R.at.n & (int)(d - 1))));
        lora_pkt_t o; int early; const bool ok = run_slot(&R.at, &o, &early) && run_right(&o, R.at.n, R.at.idx); (void)run_pump();
        if (!ok) continue;
        if (R.at.n > R.hit_n && now - R.hit_ms < 100) {
            R.at.t -= (uint32_t)(early * 12); R.at.perf = R.perf_mean / 32; R.state = 1; R.back++; R.relock = run_ms() - R.last_ms; R.gate.last = R.at.n; return;
        }
        R.hits++; R.hit_n = R.at.n; R.hit_ms = now; left = 5;
    }
}
// One step of the search, a few ms. Turns: all channels fast (strong signals), then one channel thoroughly for each rate (weak ones; the link comes by every 1.3 or 0.64 s).
static void run_search(void) {
    const int want = R.next == 250 || R.next == 500 ? R.next : R.at.rate == 500 ? 500 : 250, sf = want == 500 ? 5 : 6;
    const uint32_t age = (run_ms() - R.since) % 4000; place_t p; int ch = -1; bool got = false;
    if (age < 1000 || (age >= 2400 && age < 3200)) {
        const int centre = 8 + 16 * (R.centre / 4 % 5); R.centre++; c3_hop(centre);
        for (int k = 0; k < 40 && ch < 0; k++) {
            if (!c3_rec(CYC() + 800, FIND_WORDS, 1)) return;
            const int off = find_channel(IQ_BUFFER, FIND_WORDS); if (off != 99) ch = centre + off;
        }
        if (ch >= 0) got = run_catch(ch, CYC(), sf, &p);
    } else {
        const int this = age < 2400 ? sf : 11 - sf; const unsigned words = this == 6 ? 4032 : 2000; L_SF = this; L_N = 1 << this; c3_hop(HOME);
        for (int k = 0; k < 12 && !got && ch < 0; k++) {
            if (!c3_rec(CYC() + 800, words, 1)) return;
            const uint32_t r0 = c3_rec0; c3_filter(words, 1, 1);
            if (lora_preamble()) { ch = HOME; got = run_catch(ch, this == 6 ? CYC() : r0 + SLOT_OF(500) - 300 * 160, this, &p); }       // at 500 Hz the start of this packet is gone: take the next
        }
    }
    if (got) { const place_t old = R.at; run_rate(p.rate); if (run_place(&p, ch)) { run_begin(&p); return; } R.at.rate = old.rate; }
}
// A good packet in its slot.
static void run_packet(const lora_pkt_t *o, int early, bool repaired) {
    const place_t *p = &R.at; const uint32_t now = run_ms(); R.last_ms = now; R.packets++; R.sec_n++; R.seen = true;
    if ((o->p[0] & 3) == 2 && o->p[3] != rp->code) {                  // SYNC packets before a change name the new rate
        for (unsigned i = 0; i < sizeof elrs_rates / sizeof *elrs_rates; i++) if (elrs_rates[i].code == o->p[3]) R.next = elrs_rates[i].hz;
        return;
    }
    if ((o->p[0] & 3) == 2) R.next = 0;
    if (!repaired) c3_record(o->p, p->n, p->idx);
    if ((o->p[0] & 3) == 2 && H.sync_slot == p->n) R.hybrid = o->p[4] & 1;
    const bool counts = gate_packet(&R.gate, p->n, -early * 12 / 160, repaired, o->p);
    if (!counts || (o->p[0] & 3) != 0 || !H.matched || ((H.model ^ elrs_model) & 63)) return;
    uint16_t c[CHANNELS]; memcpy(c, R.chan, sizeof c); const int power = channels_unpack(o->p, (uint8_t)p->n, R.hybrid, c);
    memcpy(R.chan, c, (repaired ? 4 : CHANNELS) * sizeof *c); if (power >= 0 && !repaired) R.power = (uint8_t)power;
    const int expected = H.denom ? 64 - 64 / H.denom : 64, lq = (100 * __builtin_popcountll(H.valid) + expected / 2) / expected;
    R.link = (link_info_t){H.rssi > -1 ? -1 : H.rssi, lq > 100 ? 100 : lq, H.snr_q4 / 4, rp->code, R.power};
    if (!R.sticks++) R.ctrl_ms = now - R.up_ms;
    R.cut_ms = now; R.fresh = R.ok = true;
}
static void run_follow(void) {
    place_t *const p = &R.at; const int rate = p->rate, ncal = rate == 500 ? 3520 : 6016; const unsigned nrec = NREC_OF(rate); lora_pkt_t o; int early = 0;
    int miss = 0, ws = 0, wv = 0, lastcal = p->n, calbad = 0, cur = -1; run_rate(rate);
    while (run_pump()) {
        do { run_forward(p); if ((int32_t)(p->t + TO_REC - CYC()) >= 6000) break; R.late++; miss++; } while (miss < RUN_LOST);
        const uint32_t c0 = CYC(); if (miss >= RUN_LOST || (R.next && miss > 8)) break;
        if (H.denom > 1 && !T.mode && !(p->n & (H.denom - 1))) continue;       // the transmitter listens in this slot
        const bool ours = c3_ours(p->n + 1); if (T.mode && c3_ours(p->n)) continue;
        if (c3_seq[p->idx] != cur) { cur = c3_seq[p->idx]; c3_hop(cur); if ((int32_t)(p->t + TO_REC - CYC()) < 1500) { R.late++; miss++; continue; } }
        if (!ours && (R.cals < 8 || p->n - lastcal > 512) && (int32_t)(p->t - 24 * 160 - CYC()) >= 1500) {        // measure the frequency offset again, as c3_follow(); costs this packet
            int c; lastcal = p->n; if (!c3_rec(p->t - 24 * 160, (unsigned)ncal, 1)) continue;
            c3_filter((unsigned)ncal, STEP_OF(rate), 1);
            if (lora_offset(LEAD_U, &c) && abs(c - p->c16) <= 16) { R.csum = R.cals ? R.csum + (16 * c - R.csum) / (R.cals < 8 ? R.cals + 1 : 8) : 16 * c; R.cals++; p->c16 = (R.csum + (R.csum >= 0 ? 8 : -8)) / 16; }
            else { miss++; if (++calbad > 40) R.cals = 8; }
            continue;
        }
        const bool re = ours && c3_plan(p->n + 1);
        if (!c3_rec(p->t + TO_REC, nrec, re ? 0 : 1)) { miss++; continue; }
        if (re) { cur = c3_seq[(p->idx + 1 * !((p->n + 1) & 3)) % 240]; c3_turnaround(p->t + (uint32_t)(p->perf >> 6) - T.launch, cur); }       // reply first, decode this packet afterwards
        c3_filter(nrec, STEP_OF(rate), re ? 0 : 1);
        const unsigned fixed = L_repaired; const bool ok = lora_track(LEAD_U, p->c16, c3_seed ^ (p->n & 255), &o, &early) && run_right(&o, p->n, p->idx) && !run_deaf();
        if (ok) {
            miss = 0; wv++; int e = abs(early) > 160 ? 0 : early * 12; if (e > 300) e = 300; if (e < -300) e = -300;
            p->t -= (uint32_t)(e / 4); p->perf -= e / 4; R.perf_mean += p->perf - R.perf_mean / 32;
            run_packet(&o, early, L_repaired != fixed);
        } else miss++;
        if (++ws == 250) { if (wv < 40) break; ws = wv = 0; }         // hears too little: perhaps not our place
        const uint32_t busy = (CYC() - c0) / 160; if (busy > R.busy_max) R.busy_max = busy;
    }
    if (R.stop) return;
    R.losses++; R.since = R.hold_ms = run_ms(); R.hit_ms = 0; R.state = 0;
    if (R.next) { R.changes++; return; }
    if (H.rc_count >= 50) { R.state = 2; p->perf = R.perf_mean / 32; }
}
// One turn of the main loop.
static void run_turn(void) {
    if (R.state == 1) { run_follow(); return; }
    if (R.state == 2) run_hold();
    if (R.state != 1) run_search();
    (void)run_pump();
}
