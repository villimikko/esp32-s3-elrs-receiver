// SPDX-License-Identifier: GPL-3.0-or-later
// ELRS 250 / 500 Hz receiver for the bare ESP32-C3 (one core, no FPU). Replies: c3reply.h. Commands:
// UID8 <last four UID bytes, hex> (else the stored binding is used) | LINK <seconds> <250|500> [step 1|2]
#pragma once
#include "esp_cpu.h"
#define HOT IRAM_ATTR
#define C3TAB DRAM_ATTR
#define C3_SWAP
#include "c3lora.h"
#define CYC() ((uint32_t)esp_cpu_get_cycle_count())
#define c3_box_buf ((uint32_t *)0x3fca0000)               // 2048 words in the lower half of the reserved dump bank; not touched while recording
static uint32_t c3_rec0;
static uint8_t c3_seq[240]; static int c3_seed = -1; static uint8_t c3_u4, c3_u5;
static struct { uint32_t slots, tried, valid, sync, badcrc, other, nofix, late, locks, lost, sfd_n, sfd_ok, got1, tests, acq, hop_n, hop_sum, hop_max, rec_max, box_max, dec_max, dec_sum, err_sum, tmo; int cfo, cfo2, cals, per, bias; uint32_t pos[16]; } F;
static void c3_uid(const uint8_t *u) {                    // hop sequence and CRC seed, as ExpressLRS 4.0
    uint32_t r = (uint32_t)u[2] << 24 | (uint32_t)u[3] << 16 | (uint32_t)u[4] << 8 | (uint8_t)(u[5] ^ 4);
    for (int i = 0; i < 240; i++) c3_seq[i] = i % 80 == 0 ? 40 : i % 80 == 40 ? 0 : i % 80;
    for (int i = 0; i < 240; i++) if (i % 80) { r = (214013u * r + 2531011u) & 0x7fffffffu; const int j = i / 80 * 80 + (int)((r >> 16) % 79) + 1; const uint8_t t = c3_seq[i]; c3_seq[i] = c3_seq[j]; c3_seq[j] = t; }
    c3_u4 = u[4]; c3_u5 = u[5]; L_mirror = !(u[5] & 1); c3_seed = (((int)u[4] << 8 | u[5]) ^ 0x0400) & 0x3fff;
}
// Retune with a remembered capacitor code, as on the S3: phy_set_freq() recalibrates every time (0.6 ms). After one full tune per channel,
// load the divider and the stored code and check that the PLL is in range; if not, and every 256th time, tune fully.
extern void rfpll_set_freq(unsigned mhz, unsigned xtal, int khz, uint8_t code[4]), write_rfpll_sdm(const uint8_t code[4]), rom2_write_pll_cap(unsigned);
extern unsigned rom2_read_pll_cap(void);
extern uint32_t (**g_phyFuns)(unsigned, unsigned, unsigned);
static uint16_t c3_cap[80]; static uint8_t c3_uses[80]; static unsigned c3_quick, c3_refused, c3_full;
static bool c3_pll_ok(void) { return !((g_phyFuns[428/4](98, 1, 12) >> 2) & 3); }
static void c3_tune(int ch) {
    if (c3_cap[ch] && ++c3_uses[ch]) {
        uint8_t code[4] = {0}; rfpll_set_freq(2400 + ch, 0, 400, code); write_rfpll_sdm(code); rom2_write_pll_cap(c3_cap[ch]); esp_rom_delay_us(30);
        if (c3_pll_ok()) { c3_quick++; return; }
        c3_refused++;
    }
    phy_set_freq(2400 + ch, 400); c3_full++; c3_uses[ch] = 0; c3_cap[ch] = c3_pll_ok() ? rom2_read_pll_cap() : 0;
}
static void c3_hop(int ch) { const uint32_t c = CYC(); c3_tune(ch); const uint32_t d = CYC() - c; F.hop_n++; F.hop_sum += d / 160; if (d > F.hop_max) F.hop_max = d; }
// Record n dump words at 16 MS/s from cycle count t0 on.
// bank 1 is IQ_BUFFER; bank 0 (64 KB below it) is used for the packet before a reply, which plays from bank 1.
static bool HOT c3_rec(uint32_t t0, unsigned n, int bank) {
    const uint32_t owner = REG_READ(SRAM_OWNER_REG), ctrl = 0x80000000u | n | (1u << 16);
    REG_WRITE(0x60033d5c, 0); REG_WRITE(0x60033d90, (1u << 6) | (2u << 12) | (3u << 18));
    REG_WRITE(SRAM_OWNER_REG, (owner & ~15u) | 2u | (bank ? 8u : 0u)); __asm__ volatile("fence rw,rw" ::: "memory");
    REG_WRITE(0x60033d5c, ctrl);
    while ((int32_t)(CYC() - t0) < 0) {}
    c3_rec0 = CYC(); REG_WRITE(0x60033d5c, ctrl | (1u << 19)); REG_WRITE(0x60033d5c, ctrl);
    bool ok; while (!(ok = REG_READ(0x60033d5c) & (1u << 18)) && CYC() - c3_rec0 < 320000) {}
    REG_WRITE(0x60033d5c, 0); REG_WRITE(SRAM_OWNER_REG, owner); __asm__ volatile("fence rw,rw" ::: "memory");
    if (!ok) F.tmo++;
    const uint32_t d = (CYC() - c3_rec0) / 160; if (d > F.rec_max) F.rec_max = d;
    return ok;
}
static void HOT c3_filter(unsigned n, int step, int bank) { const uint32_t c = CYC(); uint32_t *const out = bank ? c3_box_buf : IQ_BUFFER; c3_box(bank ? IQ_BUFFER : IQ_BUFFER - 16384, out, n / 8, step); L_buf = out; L_n = n / 8; const uint32_t d = (CYC() - c) / 160; if (d > F.box_max) F.box_max = d; }
#include "c3reply.h"
#define UNIT(u) ((int32_t)((int64_t)(u) * 80 / 13))        // 1/13 sample at 2 MS/s in CPU cycles
static bool c3_good(const lora_pkt_t *o) { return (o->p[0] & 3) == 2 ? false : ((o->init ^ c3_seed) & 0x3f00) == 0; }
#define HOME 50
static void HOT c3_follow(int seconds, int rate, int step, bool repair) {
    memset(&F, 0, sizeof F); L_repaired = L_repair_tries = 0; c3_reply_reset(rate); L_SF = rate == 500 ? 5 : 6; L_N = 1 << L_SF;
    const int SLOT = 160000000 / rate, LEAD = 24 * 160; const unsigned NREC = rate == 500 ? 9600 : 16000;
    const int32_t LEADU = (24 * 2 - 0) * 13 - 6, OFF = UNIT(13 * SYM / 4) - LEAD;          // first sample to the second fixed chirp; SFD to first sample
    uint32_t used = 0, mark = CYC(); const uint32_t total = (uint32_t)seconds * 156250u;
#define TICK() do { const uint32_t c_ = CYC(); used += (c_ - mark) >> 10; mark += (c_ - mark) & ~1023u; } while (0)
    while (used < total) {
        TICK(); c3_hop(HOME); bool heard = false;           // short recordings until a preamble shows up, then a long one with the down-chirps
        while (used < total && !heard) { TICK(); F.acq++; if (!c3_rec(CYC() + 1600, 4032, 1)) break; c3_filter(4032, 1, 1); heard = lora_preamble(); }
        if (!heard || !c3_rec(CYC() + 1600, 16000, 1)) continue;
        const uint32_t r0 = c3_rec0; int32_t s; int c16; c3_filter(16000, 1, 1); F.sfd_n++;
        if (!lora_sfd(&s, &c16)) continue;
        F.sfd_ok++; F.cfo = c16; uint32_t t = r0 + UNIT(s); lora_pkt_t o; int fr, nref = -1; uint32_t tref = 0;
        for (int k = 0; k < 4 && nref < 0; k++) {          // the next packets on this channel give the slot number
            do t += SLOT; while ((int32_t)(t + OFF - UNIT(SYM / 2) - CYC()) < 8000);
            const uint32_t at = t + OFF; if (!c3_rec(at, NREC, 1)) break;
            c3_filter(NREC, step, 1);
            for (int a = 0; a < 3 && nref < 0; a++) { const int sh = a == 0 ? 0 : a == 1 ? -SYM / 2 : SYM / 2; if (LEADU + sh < 40) continue; if (lora_track(LEADU + sh, c16, -1, &o, &fr) && c3_good(&o)) { nref = (o.init ^ c3_seed) & 255; tref = t + UNIT(sh) - fr * 12; } }
        }
        if (nref < 0) continue;
        F.got1++; bool locked = false;
        for (int cand = 0; cand < 240 && !locked && used < total; cand++) {
            if (c3_seq[cand] != HOME) continue;
            int idx = cand, n = nref, miss = 0, got = 0, cur = -1, lim = 30, ws = 0, wv = 0, ncal = 0, lastcal = 0, calbad = 0, csum = 0, perf = (SLOT - (L_mirror ? -c16 : c16) / 5) << 6; uint32_t tt = tref;
            for (;;) {
                do { tt += perf >> 6; n++; if ((n & 3) == 0) idx = (idx + 1) % 240; F.slots += locked; if (locked && !c3_ours(n) && (int32_t)(tt + OFF - CYC()) < 6000) F.late++; } while ((int32_t)(tt + OFF - CYC()) < 6000);
                TICK(); if (used >= total) break;
                if (c3_seq[idx] != cur) { cur = c3_seq[idx]; c3_hop(cur); }
                if ((int32_t)(tt + OFF - CYC()) < 1500) { F.late += locked; miss++; continue; }
                if (locked && !c3_ours(n + 1) && (ncal < 8 || n - lastcal > 512)) {     // measure the frequency offset again, precisely; costs this packet
                    int c; const int32_t at = tt - LEAD; if ((int32_t)(at - CYC()) < 1500 && ncal < 8) continue;
                    if ((int32_t)(at - CYC()) >= 1500) {
                        lastcal = n; if (!c3_rec(at, rate == 500 ? 3520 : 6016, 1)) continue;
                        c3_filter(rate == 500 ? 3520 : 6016, step, 1); F.cals++;
                        if (lora_offset(LEADU, &c) && abs(c - c16) <= 16) { csum = ncal ? csum + (16 * c - csum) / (ncal < 8 ? ncal + 1 : 8) : 16 * c; ncal++; c16 = (csum + (csum >= 0 ? 8 : -8)) / 16; F.cfo2 = c16; }
                        else if (++calbad > 40) ncal = 8;
                        continue;
                    }
                }
                const bool re = locked && c3_ours(n + 1) && c3_plan(n + 1); const int bank = re ? 0 : 1;
                if (!c3_rec(tt + OFF, NREC, bank)) { miss++; continue; }
                if (re) { cur = c3_seq[(idx + 1) % 240]; c3_turnaround(tt + (perf >> 6) - T.launch, cur); }       // reply first, decode this packet afterwards
                c3_filter(NREC, step, bank); F.tried += locked;
                const uint32_t c = CYC(); const bool ok = lora_track(LEADU, c16, repair && locked ? c3_seed ^ (n & 255) : -1, &o, &fr); const uint32_t d = (CYC() - c) / 160; if (d > F.dec_max) F.dec_max = d; F.dec_sum += locked ? d : 0;
                const int x = o.init ^ c3_seed, want = n & 255; bool v = false;
                if (!ok) F.nofix += locked;
                else if (((o.p[0] & 3) != 2 && x == want) || ((o.p[0] & 3) == 2 && x == 0)) v = true;
                else { F.badcrc += locked; if ((x & 0x3f00) == 0) F.other += locked; }
                if (v && locked) c3_record(o.p, n, idx);
                if (v) {
                    got++; miss = 0; wv++; if (locked) { F.valid++; F.sync += (o.p[0] & 3) == 2; F.pos[n & 15]++; }
                    int e = abs(fr) > 160 ? 0 : fr * 12; if (e > 300) e = 300; if (e < -300) e = -300;
                    tt -= e / 4; perf -= e / 4; F.err_sum += abs(e); F.bias += e;
                } else miss++;
                // A wrong place in the hop sequence still gets a few packets (neighbouring channels, about 1 in 15), so ask for many
                if (!locked && got >= 10) { locked = true; F.locks++; ws = wv = 0; }
                if (locked && ++ws == 250) { if (wv < 40) miss = 999; ws = wv = 0; }      // and drop a lock that hears too little
                if (!locked) { F.tests += ok; if (--lim <= 0) break; }
                if (locked && miss > 150) { locked = false; F.lost++; cand = 240; break; }
            }
            F.per = perf >> 6;
        }
    }
}
// CHIRPS <channel> <recordings> : how many recordings hold 5 or more clear up- or down-chirps in a row, and their bins (test)
static void c3_chirps(int ch, int count) {
    int up = 0, dn = 0, bu = 0, bd = 0, best = 0; int64_t pw = 0; L_SF = 6; L_N = 64; L_rot = 0; c3_hop(ch); uint32_t rnd = CYC();
    for (int k = 0; k < count; k++) {
        rnd = rnd * 1103515245u + 12345u; if (!c3_rec(CYC() + 8000 + (rnd >> 12) % 640000, 16000, 1)) continue;
        c3_filter(16000, 1, 1); int ru = 0, rd = 0, mu = 0, md = 0, lu = -1, ld = -1, q;
        for (int i = 0; i < L_n; i += 16) { const int32_t w = (int32_t)c3_box_buf[i]; pw += abs(w >> 16) + abs((int16_t)w); }
        for (int32_t t = 40; t + SYM < (L_n - 8) * 13; t += SYM) {
            int b = lora_peak(t, true, &q); if (q > best) best = q;
            ru = q > 90 && (ru == 0 || ((b - lu + 1) & 63) <= 2) ? ru + 1 : q > 90; lu = b; if (ru > mu) { mu = ru; if (mu >= 5) bu = b; }
            b = lora_peak(t, false, &q); if (q > best) best = q; rd = q > 90 && (rd == 0 || ((b - ld + 1) & 63) <= 2) ? rd + 1 : q > 90; ld = b; if (rd > md) { md = rd; if (md >= 5) bd = b; }
        }
        up += mu >= 5; dn += md >= 5;
    }
    elrs_replyf("OK CHIRPS ch=%d n=%d up=%d (bin %d) down=%d (bin %d) best=%d/256 level=%d\n", ch, count, up, bu, dn, bd, best, (int)(pw / count / 125));
}
#include "c3find.h"
#include "c3scan.h"
static bool c3_link_command(const char *l) {
    if (c3_reply_command(l)) return true;
    if (c3_scan_command(l)) return true;
    unsigned a, b, c, d; int sec, rate, step = 0, rep = 1;
    if (sscanf(l, "UID8 %2x%2x%2x%2x", &a, &b, &c, &d) == 4) { const uint8_t u[6] = {0, 0, a, b, c, d}; c3_uid(u); reply("OK UID8\n"); return true; }
    int ch, cnt; if (sscanf(l, "CHIRPS %d %d", &ch, &cnt) == 2 && cnt > 0 && cnt <= 2000) {
        if (frequency_mhz != 2440) { frequency_mhz = 2440; rx_ready = false; }
        prepare_rx(); esp_wifi_set_promiscuous(false); vTaskDelay(20); portDISABLE_INTERRUPTS(); c3_chirps(ch, cnt); portENABLE_INTERRUPTS(); esp_wifi_set_promiscuous(true); rx_ready = false; return true;
    }
    if (sscanf(l, "LINK %d %d %d %d", &sec, &rate, &step, &rep) < 2) return false;
    if (c3_seed < 0) { uint8_t u[6]; if (!elrs_uid_load(u)) { reply("ERR not bound\n"); return true; } c3_uid(u); }
    if (sec < 1 || sec > 300 || (rate != 250 && rate != 500)) { reply("ERR LINK seconds 250|500 [step]\n"); return true; }
    // the chip's own gain control follows Wi-Fi bursts: fixed gain 45-60 gave 228-234 packets/s one floor away, automatic 0-205
    if (gain_mode != GAIN_MANUAL) { gain_mode = GAIN_MANUAL; gain_code = 52; rx_ready = false; }
    if (frequency_mhz != 2440) { frequency_mhz = 2440; rx_ready = false; }
    if (step != 1 && step != 2) step = rate == 500 ? 2 : 1;        // 500 Hz leaves time for every other sample only
    prepare_rx(); esp_wifi_set_promiscuous(false); vTaskDelay(20);
    portDISABLE_INTERRUPTS(); c3_follow(sec, rate, step, rep); portENABLE_INTERRUPTS();
    esp_wifi_set_promiscuous(true); rx_ready = false;
    elrs_replyf("LINK %d s %d Hz: slots=%lu tried=%lu valid=%lu (%lu/s) sync=%lu badcrc=%lu other=%lu nofix=%lu late=%lu locks=%lu lost=%lu repaired=%u/%u\n", sec, rate, F.slots, F.tried, F.valid, F.slots ? (uint32_t)((uint64_t)F.valid * rate / F.slots) : 0, F.sync, F.badcrc, F.other, F.nofix, F.late, F.locks, F.lost, L_repaired, L_repair_tries);
    char o[290]; int n = snprintf(o, sizeof o, "pos"); for (int i = 0; i < 16; i++) n += snprintf(o + n, sizeof o - n, " %lu", F.pos[i]); elrs_replyf("%s\n", o);
    elrs_replyf("OK acq=%lu sfd=%lu/%lu first=%lu tests=%lu cfo=%d->%d (%d) per=%d err=%lu bias=%d tmo=%lu | us: retune (quick %u refused %u full %u) avg=%lu max=%lu rec=%lu box=%lu decode avg=%lu max=%lu\n", F.acq, F.sfd_ok, F.sfd_n, F.got1, F.tests, F.cfo, F.cfo2, F.cals, F.per, F.valid ? F.err_sum / F.valid : 0, F.valid ? F.bias / (int)F.valid : 0, F.tmo, c3_quick, c3_refused, c3_full, F.hop_n ? F.hop_sum / F.hop_n : 0, F.hop_max / 160, F.rec_max, F.box_max, F.tried ? F.dec_sum / F.tried : 0, F.dec_max);
    c3_reply_report(); return true;
}
