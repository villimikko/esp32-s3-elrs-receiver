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
    place_t at; int state, perf_mean, cals, csum, guess; uint32_t last_ms, hold_ms, since, deaf_ms, cut_ms, busy_max, late; int next, lost_ms, turn, centre;      // state 0 searching, 1 locked, 2 searching with the old place kept
    bool deaf, hybrid, stop, fresh, ok; unsigned fixed, tried, packets, sticks, locks, back, losses, failsafes, changes, catches, places, hits, sec_n, sec_i, first_ms, ctrl_ms, relock, ghosts; int32_t hit_n; uint32_t hit_ms, up_ms;
    uint16_t chan[CHANNELS]; uint8_t power; link_info_t link; gate_t gate;
} R;
static inline uint32_t run_ms(void) { return (uint32_t)(esp_timer_get_time() / 1000); }
static bool run_pump(void);                                       // the rest of the work between two slots: c3serial.h. False: stop
#define SLOT_OF(rate) (160000000 / (rate))
#define NREC_OF(rate) ((rate) == 500 ? 9600u : 16000u)
#define STEP_OF(rate) ((rate) == 500 ? 2 : 1)
#define LEAD_U (24 * 2 * 13 - 6)                                   // first sample to the second fixed chirp
#define TO_REC (UNIT(13 * SYM / 4) - 24 * 160)                     // first down-chirp to first sample
static void run_clock(uint32_t now) {                               // from run_pump()
    static uint32_t sec; if (now - sec >= 1000) { sec = now; R.sec_i = R.sec_n; R.sec_n = 0; }
    if (R.ok && now - R.cut_ms >= RUN_FAILSAFE) { R.ok = false; R.failsafes++; }
}
static void run_rate(int rate) { L_SF = rate == 500 ? 5 : 6; L_N = 1 << L_SF; }
static void run_forward(place_t *p) { const int v = p->perf + p->frac; p->t += (uint32_t)(v >> 6); p->frac = v & 63; p->n++; if ((p->n & 3) == 0) p->idx = (p->idx + 1) % 240; }
static bool run_deaf(void) { if (R.deaf && (int32_t)(run_ms() - R.deaf_ms) >= 0) R.deaf = false; return R.deaf; }

// A SYNC packet of our transmitter: its slot number and place in the hop sequence.
static bool run_sync(const lora_pkt_t *o) { return (o->p[0] & 3) == 2 && o->init == c3_seed && o->p[5] == c3_u4 && !((o->p[6] ^ c3_u5) & 0xc0) && o->p[1] < 240; }
static bool run_right(const lora_pkt_t *o, int n, int idx) {
    return (o->p[0] & 3) == 2 ? run_sync(o) && o->p[1] == idx && o->p[2] == (n & 255) : (o->init ^ c3_seed) == (n & 255);
}
// A strong transmitter is also heard 16 channels away, with nothing odd about it: the chip samples at 16 MS/s and its filter lets some through. For a loud
// packet those channels' places are tried too.
static bool run_ghost(int a, int b, bool loud) { return a == b || (loud && (a - b == 16 || b - a == 16)); }
// Record and decode the slot at p. False: too late or nothing there. *early: 1/16 chips. fix: with error correction (takes up to 3 ms more).
static bool run_slot(const place_t *p, lora_pkt_t *o, int *early, bool fix) {
    const uint32_t at = p->t + (uint32_t)(UNIT(9 * SYM / 4) - 24 * 160); W.on = false; c3_hop(c3_seq[p->idx]);
    if ((int32_t)(at - CYC()) < 1500 || !c3_rec(at, p->rate == 500 ? 14576 : 15600, 1)) return false;
    const uint32_t r0 = c3_rec0; fine_t f = {{IQ_BUFFER, IQ_BUFFER - 16384}, {0, 0}, {p->rate == 500 ? 14576 : 15600, 0}, 24 * 16 * 13 - (int32_t)(r0 - at) * 13 / 10, p->c16, 0, 0, 0, 0, 0, 0, 0, 0, 0};
    if (p->rate == 250) { if (!c3_rec(CYC(), 15400, 0)) return false; f.from[1] = (int32_t)(c3_rec0 - r0 + 5) / 10; f.len[1] = 15400; }
    if (run_deaf()) return false;
    fine_open(&f); fine_time(&f); bool ok = fine_quick(&f, c3_seed, p->n, o); *early = f.err;
    if (!ok && fix) { int r; fine_keep(&f, p->rate == 500 ? 6 : 8, c3_seed, p->n); while (!(r = fine_step(o))) {} ok = r > 0; }
    return ok;
}
// Two recordings without a gap, 2 ms from `start` on: a packet that has just begun on channel ch, from its preamble to the last bit needed. Tells the rate,
// the time and the slot number (and from a SYNC packet the hop). If only its start could be read, the same is tried once more with a later packet.
static bool run_catch(int ch, uint32_t start, int first, bool weak, place_t *p) {
    enum { PART = 16380 / 8 * 8, NEXT = PART / 8 + 20 };            // words; samples at 2 MS/s from the start of one to the start of the other
    uint32_t *const b = IQ_BUFFER; c3_hop(ch); R.catches++;
    for (int go = 0; go < 2; go++) {
        if ((int32_t)(start - CYC()) < 1600) start = CYC() + 1600;
        if (!c3_rec(start, PART, 1)) return false;
        const uint32_t r0 = c3_rec0; if (!c3_rec(r0 + NEXT * 80, PART, 0) || run_deaf()) return false;
        c3_box(b, b, 504, 1); L_buf = b; L_n = 504; const int sf = find_sf(first);
        if (!sf) run_rate(first == 5 ? 500 : 250);                 // perhaps it began a little later
        c3_box(b + 4032, b + 504, PART / 8 - 504, 1); memset(b + PART / 8, 0, (NEXT - PART / 8) * 4); c3_box(b - 16384, b + NEXT, PART / 8, 1);
        int32_t s; int c16, early; lora_pkt_t o; L_n = L_SF == 6 ? 3000 : 2000; if (!(!weak && lora_sfd(&s, &c16)) && !find_sfd(&s, &c16)) return false;
        L_n = NEXT + PART / 8; const int rate = L_SF == 5 ? 500 : 250; R.guess = L_SF; first = L_SF;
        for (int a = 0; a < 3; a++) {
            const int sh = a == 0 ? 0 : a == 1 ? -SYM / 2 : SYM / 2; const int32_t at = s + 13 * SYM / 4 + sh;
            if (at < 40 || !lora_track(at, c16, &o, &early)) continue;
            const bool sync = run_sync(&o); if (!sync && !c3_good(&o)) continue;
            *p = (place_t){.t = r0 + (uint32_t)(UNIT(s + sh) - early * 12), .n = sync ? o.p[2] : (o.init ^ c3_seed) & 255, .idx = sync && run_ghost(c3_seq[o.p[1]], ch, L_q >= 128) ? o.p[1] : -1, .c16 = c16, .rate = rate};
            p->perf = (SLOT_OF(rate) - (L_mirror ? -c16 : c16) / 5) * 64; return true;
        }
        start = r0 + (uint32_t)UNIT(s - 10 * SYM); do start += SLOT_OF(rate); while ((int32_t)(start - CYC()) < 1600);
    }
    return false;
}
// The channel comes three times in the hop sequence. Follow all three places at once until one of them has packets on three more hops: that is the link.
// (A wrong place gets one only by a neighbouring channel, about 1 in 15 hops, and control data also needs a SYNC packet with the right place.)
static bool run_place(place_t *p, int ch, bool loud) {
    struct { int idx, got, hops, bad, last; bool ghost; } c[10]; int n = 0, turn = 0; R.places++;
    for (int g = 0; g <= loud; g++) for (int i = 0; i < 240 && n < 10; i++) if ((c3_seq[i] != ch) == g && (p->idx >= 0 ? i == p->idx : run_ghost(c3_seq[i], ch, loud))) {
        c[n].idx = i; c[n].got = c[n].hops = c[n].bad = 0; c[n].ghost = g; c[n++].last = -1; }
    const int start = p->n; if (!n) return false;
    p->idx = 0;
    while (p->n - start < (n > 4 ? 96 : 48)) {
        do { run_forward(p); if ((p->n & 3) == 0) for (int i = 0; i < n; i++) c[i].idx = (c[i].idx + 1) % 240; } while ((int32_t)(p->t + TO_REC - CYC()) < 55000 || p->n >> 2 == start >> 2);
        if (!run_pump()) return false;
        int k = -1; for (int i = 0; i < n; i++) if (c[i].bad < 6 && c[i].got && (k < 0 || c[i].got > c[k].got)) k = i;
        for (int j = 0; j < n && k < 0; j++) { const int i = turn++ % n; if (c[i].bad < 6) k = i; }
        if (k < 0) return false;
        place_t q = *p; q.idx = c[k].idx; lora_pkt_t o; int early;
        if (!run_slot(&q, &o, &early, true) || !run_right(&o, q.n, q.idx)) { c[k].bad++; continue; }
        p->t -= (uint32_t)(early * 12); c[k].bad = 0; c[k].got++; if (c[k].last != q.n >> 2) { c[k].last = q.n >> 2; c[k].hops++; }
        if (c[k].hops >= 3 && c[k].got >= 5) { p->idx = c[k].idx; R.ghosts += c[k].ghost; return true; }
    }
    return false;
}
static void run_begin(const place_t *p) {                           // a new link: control data needs a SYNC packet first
    R.at = *p; run_rate(p->rate); c3_reply_reset(p->rate); R.state = 1; R.locks++; R.next = 0; R.perf_mean = p->perf * 32; R.cals = R.csum = 0; R.gate.last = p->n; R.gate.have = false; R.relock = run_ms() - R.last_ms;
    if (!R.first_ms) R.first_ms = run_ms() - R.up_ms;
}
static void run_back(void) { R.state = 1; R.back++; R.relock = run_ms() - R.last_ms; R.gate.last = R.at.n; }
// The next slot of the lost link: is it there again? Two good packets within 100 ms, neither counts. In noise that happens in about one of 100000 losses.
static void run_hold(void) {
    const uint32_t now = run_ms(); if (now - R.last_ms > HOLD_FOR) { R.state = 0; return; }
    if ((int32_t)(now - R.hold_ms) < 0) return;
    R.hold_ms = now + HOLD_EVERY; run_rate(R.at.rate);
    for (int left = 1; left > 0; left--) {
        const unsigned d = H.denom;
        do run_forward(&R.at); while ((int32_t)(R.at.t + TO_REC - CYC()) < 55000 || (d > 1 && !(R.at.n & (int)(d - 1))));
        lora_pkt_t o; int early; const bool ok = run_slot(&R.at, &o, &early, false) && run_right(&o, R.at.n, R.at.idx); (void)run_pump();
        if (!ok) continue;
        if (R.at.n > R.hit_n && now - R.hit_ms < 100) {
            R.at.t -= (uint32_t)(early * 12); R.at.perf = R.perf_mean / 32; run_back(); return;
        }
        R.hits++; R.hit_n = R.at.n; R.hit_ms = now; left = 5;
    }
}
// The search found a link: is it the lost one, at its time, slot number and hop? Then nothing has changed and no new SYNC packet is needed.
static bool run_same(const place_t *p) {
    place_t o = R.at; if (R.state != 2 || o.rate != p->rate) return false;
    while ((int32_t)(p->t - o.t) > SLOT_OF(o.rate) / 2) run_forward(&o);
    if (abs((int32_t)(p->t - o.t)) > 50 * 160 || (o.n & 255) != (p->n & 255) || o.idx != p->idx) return false;
    o.t = p->t; o.perf = R.perf_mean / 32; R.at = o; run_rate(o.rate); return true;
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
        if (ch >= 0) got = run_catch(ch, CYC() + (R.guess == 6 ? 300 * 160 : 0), sf, false, &p);       // a packet at 250 Hz is longer than the recordings: leave out its first part
    } else {
        const int this = age < 2400 ? sf : 11 - sf; const unsigned words = this == 6 ? 4032 : 2000; L_SF = this; L_N = 1 << this; c3_hop(HOME);
        for (int k = 0; k < 12 && !got && ch < 0; k++) {
            if (!c3_rec(CYC() + 800, words, 1)) return;
            const uint32_t r0 = c3_rec0; c3_filter(words, 1, 1);
            if (find_preamble()) { ch = HOME; got = run_catch(ch, this == 6 ? CYC() : r0 + SLOT_OF(500) - 300 * 160, this, true, &p); }       // at 500 Hz the start of this packet is gone: take the next
        }
    }
    if (!got) return;
    run_rate(p.rate); if (!run_place(&p, ch, L_q >= 128)) return;
    if (run_same(&p)) run_back(); else run_begin(&p);
}
// A good packet in its slot.
static void run_packet(const lora_pkt_t *o, bool repaired, int n, int idx) {              // n, idx: its slot and hop, one behind for a corrected one
    const struct { int n, idx; } at = {n, idx}, *p = &at; const uint32_t now = run_ms(); R.last_ms = now; R.packets++; R.sec_n++;
    if ((o->p[0] & 3) == 2 && o->p[3] != rp->code) {                  // SYNC packets before a change name the new rate
        for (unsigned i = 0; i < sizeof elrs_rates / sizeof *elrs_rates; i++) if (elrs_rates[i].code == o->p[3]) R.next = elrs_rates[i].hz;
        return;
    }
    if ((o->p[0] & 3) == 2) R.next = 0;
    // signal strength from every fourth packet: it takes 70 us, and at 500 Hz there is no time to waste
    if (!repaired) { if ((p->n & 3) && H.rc_count) record_frame(&H, o->p, p->n, esp_timer_get_time(), (unsigned)c3_seed, c3_u4, c3_u5, p->idx, H.rssi, H.snr_q4, 0); else c3_record(o->p, p->n, p->idx); }
    if ((o->p[0] & 3) == 2 && H.sync_slot == p->n) R.hybrid = o->p[4] & 1;
    const bool counts = gate_packet(&R.gate, p->n, repaired, o->p);
    if (!counts || !H.matched || ((H.model ^ elrs_model) & 63)) return;
    uint16_t c[CHANNELS]; memcpy(c, R.chan, sizeof c); const int power = channels_unpack(o->p, (uint8_t)p->n, R.hybrid, c);
    memcpy(R.chan, c, (repaired ? 4 : CHANNELS) * sizeof *c); if (power >= 0 && !repaired) R.power = (uint8_t)power;
    const int expected = H.denom ? 64 - 64 / H.denom : 64, lq = (100 * __builtin_popcountll(H.valid) + expected / 2) / expected;
    R.link = (link_info_t){H.rssi > -1 ? -1 : H.rssi, lq > 100 ? 100 : lq, H.snr_q4 / 4, rp->code, R.power};
    if (!R.sticks++) R.ctrl_ms = now - R.up_ms;
    R.cut_ms = now; R.fresh = R.ok = true;
}
// Recordings and decoding as in c3_follow() (c3link.h); there the reasons are explained.
static void run_follow(void) {
    place_t *const p = &R.at; const int rate = p->rate; const int32_t LEAD = 24 * 160; int miss = 0, ws = 0, wv = 0, lastcal = p->n, early = 0, cur = -1; run_rate(rate); W.on = false;
    const int32_t START = UNIT(9 * SYM / 4) - LEAD; const int S = 2 * L_N * HALF;
    while (run_pump()) {
        do { run_forward(p); if ((int32_t)(p->t + START - CYC()) >= 2400) break; if (!c3_ours(p->n)) { R.late++; miss++; } } while (miss < RUN_LOST);
        if (miss >= RUN_LOST || (R.next && miss > 8)) break;
        if (H.denom > 1 && !T.mode && !(p->n & (H.denom - 1))) continue;       // the transmitter listens in this slot
        if (T.mode && c3_ours(p->n)) continue;
        if (c3_agc && c3_gain && miss > 20) c3_set_gain(0);
        if (c3_seq[p->idx] != cur) { cur = c3_seq[p->idx]; c3_hop(cur); }
        const bool re = c3_ours(p->n + 1) && c3_plan(p->n + 1), cal = !re && (R.cals < 8 || p->n - lastcal > 64) && (int32_t)(p->t - LEAD - CYC()) >= 1500;
        const uint32_t at = p->t + (re ? TO_REC : cal ? -LEAD : START); if ((int32_t)(at - CYC()) < 1500) { R.late++; miss++; continue; }
        fine_t f = {{re ? IQ_BUFFER - 16384 : IQ_BUFFER, IQ_BUFFER - 16384}, {0, 0}, {re ? (int32_t)NREC_OF(rate) : cal ? 16380 : rate == 500 ? 14576 : 15600, 0}, 24 * 16 * 13 + (re ? -S : cal ? 9 * S / 4 : 0), p->c16, 0, 0, 0, 0, 0, 0, 0, 0, 0};
        bool ok = c3_rec(at, (unsigned)f.len[0], !re); const uint32_t r0 = c3_rec0; f.t -= (int32_t)(r0 - at) * 13 / 10;
        if (ok && !re && rate == 250) { ok = c3_rec(CYC(), cal ? 16380 : 15400, 0); f.from[1] = (int32_t)(c3_rec0 - r0 + 5) / 10; f.len[1] = cal ? 16380 : 15400; }
        if (re) { cur = c3_seq[(p->idx + 1 * !((p->n + 1) & 3)) % 240]; c3_turnaround(p->t + (uint32_t)(p->perf >> 6) - T.launch, cur); }       // reply first, decode this packet afterwards
        const uint32_t c0 = CYC(); struct { lora_pkt_t o; int n, idx, err, level, q; uint32_t power; bool fixed; } g[2]; int ng = 0; const bool deaf = run_deaf();
        if (W.on) {                                               // the packet before, if it needed error correction
            W.on = false; R.tried++; if (W.res > 0 && !deaf) { g[ng].o = W.o; g[ng].n = W.n; g[ng].idx = W.idx; g[ng].err = FM->f.err; g[ng].level = FM->f.level; g[ng].power = FM->f.power; g[ng].q = FM->f.q; g[ng++].fixed = true; }
            W.res = -1;
        }
        if (ok) {
            lora_pkt_t o; int e; fine_open(&f); fine_time(&f); const bool quick = fine_quick(&f, c3_seed, p->n, &o);
            if (cal && (quick || R.cals < 8) && !deaf && fine_offset(&f, &e)) {
                const int d = 16 * (p->c16 + e) - R.csum; R.csum = !R.cals ? 16 * (p->c16 + e) : R.csum + (R.cals < 8 ? d / (R.cals + 1) : d > 128 ? 16 : d < -128 ? -16 : d / 8);
                R.cals++; lastcal = p->n; p->c16 = (R.csum + (R.csum >= 0 ? 8 : -8)) / 16;
            }
            if (quick) { if (!deaf) { g[ng].o = o; g[ng].n = p->n; g[ng].idx = p->idx; g[ng].err = f.err; g[ng].level = f.level; g[ng].power = f.power; g[ng].q = f.q; g[ng++].fixed = false; } }
            else if (!re && miss < 8) { fine_keep(&f, rate == 500 ? 6 : 8, c3_seed, p->n); W.on = true; W.res = 0; W.idx = p->idx; W.n = p->n; }       // not after a loss: noise is not worth correcting
        }
        int good = 0;
        for (int k = 0; k < ng; k++) {
            if (!run_right(&g[k].o, g[k].n, g[k].idx)) continue;
            good++; miss = 0; wv++; R.fixed += g[k].fixed; c3_power = g[k].power; L_q = g[k].q; run_packet(&g[k].o, g[k].fixed, g[k].n, g[k].idx); if (c3_agc) c3_gain_step(g[k].level);
            int e = g[k].err * 12;                                // a packet far too late says nothing. Four in a row: the first one was itself late
            if (abs(e) > 1900) { if (++early >= 4) { p->t -= (uint32_t)e; early = 0; } continue; }
            early = 0; if (e > 300) e = 300; if (e < -300) e = -300;
            p->t -= (uint32_t)(e / 4); p->perf -= e / 4; R.perf_mean += p->perf - R.perf_mean / 32;
        }
        if (!good) miss++;
        if (++ws == 250) { if (wv < 40) break; ws = wv = 0; }         // hears too little: perhaps not our place
        const uint32_t busy = (CYC() - c0) / 160; if (busy > R.busy_max) R.busy_max = busy;
    }
    W.on = false; if (c3_agc) c3_set_gain(0);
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
