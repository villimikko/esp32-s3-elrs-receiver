// SPDX-License-Identifier: GPL-3.0-or-later
// A bare ESP8266EX as a two-way ExpressLRS 2.4 GHz link (250 Hz): raw samples in, chirps from the tone generator out (reply.h; off at boot).
// While it follows the link, interrupts are off, so it is a demonstration and not a usable receiver.
// The IQ estimator registers (0x6000057C, 0x600005DC, 0x600005E0), tuning and gain calls come from ESP-AnalogRadio
// (kaboom748, GPL-3.0) and ESP8266_2.4GHz_SSB_TRX (SP8ESA, MIT). The hop sequence and CRC seed follow ExpressLRS 4.0 (GPL-3.0).
// Commands, 921600 baud: BIND <binding phrase> | UID <12 hex digits> | BIND - (forget) | RUN [seconds] [threshold] | G rf vga (gain) | ?
#include <Arduino.h>
#include <EEPROM.h>
#include <ESP8266WiFi.h>
#include <MD5Builder.h>
extern "C" {
#include "user_interface.h"
void set_rf_freq_offset(int xtal, int mhz, int off);
extern uint8_t chip6_phy_init_ctrl[];
}
#define HOT IRAM_ATTR
#include "lora8266.h"
#define CTRL 0x6000057Cu
#define SUMI 0x600005DCu
#define SUMQ 0x600005E0u
#define DONE 0x80000000u
static const int MAXN = 5200;
static uint32_t *buf; static uint32_t est;
#define RD(a) (*(volatile uint32_t *)(a))
#define WR(a, v) (*(volatile uint32_t *)(a) = (v))
static inline __attribute__((always_inline)) uint32_t cyc() { uint32_t r; asm volatile("rsr %0, ccount" : "=a"(r)); return r; }
static void prep(int len) { WR(CTRL, RD(CTRL) | 1u); est = (RD(CTRL) & 0x7FFA0001u) | ((uint32_t)(len - 1) << 2) | 1u; WR(CTRL, est); }

// One window per `period` cycles. The sums of a window are read when it is done; period 0 = as fast as it goes.
static uint32_t late, worst, tmo, rec0, rec_at;      // rec_at: start at this cycle count, 0 = now
// noipa: the loop's own length sets the sample rate, 128 cycles. A copy the compiler specialises for constant arguments is faster and wrong.
static __attribute__((noipa)) uint32_t IRAM_ATTR record(int n, uint32_t period, int shift) {
    uint32_t *p = buf, *e = buf + n; late = worst = tmo = 0;
    uint32_t t0 = rec_at ? rec_at : cyc() + 200, next = t0; rec0 = t0; rec_at = 0;
    while ((int32_t)(cyc() - t0) < 0) {}
    while (p < e) {
        if (period) {
            uint32_t d; while ((int32_t)(d = cyc() - next) < 0) {}
            if (d > worst) worst = d;
            if (d > 16) late++;
            next += period;
        }
        WR(CTRL, est | 2u);
        int g = 40; while (!(RD(CTRL) & DONE) && --g) {}
        if (!g) tmo++;
        int32_t i = (int32_t)RD(SUMI), q = (int32_t)RD(SUMQ);
        WR(CTRL, est);
        *p++ = ((uint32_t)(i >> shift) << 16) | ((uint32_t)(q >> shift) & 0xffffu);
    }
    return cyc() - t0;
}
// Wait until |I|+|Q| (mean over 8 windows, after a slow DC estimate) passes the threshold.
static bool IRAM_ATTR trigger(int thr, int shift, uint32_t limit, int *peak) {
    int32_t di = 0, dq = 0; *peak = 0; uint32_t t0 = cyc(); int k = 0;
    while (cyc() - t0 < limit) {
        int32_t s = 0;
        for (int j = 0; j < 8; j++) {
            WR(CTRL, est | 2u); int g = 40; while (!(RD(CTRL) & DONE) && --g) {}
            int32_t i = (int32_t)RD(SUMI) >> shift, q = (int32_t)RD(SUMQ) >> shift; WR(CTRL, est);
            di += ((i << 8) - di) >> 9; dq += ((q << 8) - dq) >> 9;
            i -= di >> 8; q -= dq >> 8; s += (i < 0 ? -i : i) + (q < 0 ? -q : q);
        }
        if (++k < 400) continue;
        s >>= 3; if (s > *peak) *peak = s;
        if (s > thr) return true;
    }
    return false;
}
static uint8_t seq[240]; static int seed = -1;           // this link's hop sequence and CRC seed, made from the UID
static bool good(const lora_pkt_t *o) { const int x = o->init ^ seed; return seed >= 0 && ((o->p[0] & 3) == 2 ? x == 0 : (x & 0x3f00) == 0); }
static uint32_t record_at(uint32_t t0, int n) { rec_at = t0; record(n, 0, 5); return cyc(); }     // same loop, so the same 128 cycles per sample
static void hop(int ch) { set_rf_freq_offset(chip6_phy_init_ctrl[1], 2400 + ch, 410); }      // ELRS: 2400.4 + ch MHz
#include "reply.h"
static uint8_t last_rc[8]; static int64_t now_us;
static struct { uint32_t tests, slots, tried, valid, sync, badcrc, nofix, other, late, locks, lost, hop_max, dec_max, dec_sum, acq, err_sum; int cfo, per, err_mean; } F;
#define HOME 50
#define SLOT 640000                                     // 4 ms in CPU cycles
// Packet history for the replies. Signal numbers are rough and not calibrated; measured for one packet in 16 to save time.
static void note(const uint8_t *p, int n, int idx) {
    static int rssi = -60, snr = 20;
    if (T.mode && (n & 15) == 14) {
        uint32_t s = 0; for (int i = 0; i < 128; i++) { const int32_t w = (int32_t)buf[100 + 8 * i], a = w >> 16, b = (int16_t)w; s += (uint32_t)(a * a + b * b) >> 7; }
        int l = 31 - __builtin_clz(s | 1); rssi = -120 + 3 * l + (l && (s >> (l - 1) & 1)); if (rssi > -26) rssi = -26;
    }
    record_frame(&H, p, n, now_us, (unsigned)seed, uid4, uid5, idx, rssi, snr, 0);
}
static void follow(int seconds, int thr) {
    const int NREC = 1350, LEAD = 30; memset(&F, 0, sizeof F); bool locked = false; prep(8);
    const uint32_t ps = xt_rsil(15); uint32_t used = 0, mark = cyc();     // 32-bit cycle counter: add it up in pieces, in units of 1024 cycles
    const uint32_t total = (uint32_t)seconds * 156250u;
#define TICK() do { const uint32_t c_ = cyc(); used += (c_ - mark) >> 10; mark += (c_ - mark) & ~1023u; } while (0)
    while (used < total) {
        // 1. wait on one channel for a packet (not 40, the sync channel: hardly any normal packets were seen there)
        hop(HOME); int pk; TICK(); ESP.wdtFeed(); F.acq++;
        prep(32); const bool heard = trigger(thr, 7, 16000000, &pk); prep(8); if (!heard) continue;      // 32-sample windows hear mostly the tuned channel
        record(5200, 0, 5); L_buf = buf; L_n = 5200; const uint32_t r0 = rec0; int32_t pos = 40; lora_pkt_t o; bool hit = false;
        while (!hit && lora_find(&pos, &o)) hit = good(&o) && (o.p[0] & 3) != 2 && (L_mirror ? -o.cfo16 : o.cfo16) > -16 && (L_mirror ? -o.cfo16 : o.cfo16) < 64;
        if (!hit) continue;
        // SFD time in cycles: 128 cycles per sample, 13 units per sample
        uint32_t tref = r0 + (uint32_t)((int64_t)o.sfd * 128 / 13); int nref = (o.init ^ seed) & 255, per = SLOT - (L_mirror ? -o.cfo16 : o.cfo16) / 4; F.cfo = o.cfo16; const int c16 = o.cfo16;
        // 2. that channel comes three times per cycle: try each place
        for (int cand = 0; cand < 240 && !locked && used < total; cand++) {
            if (seq[cand] != HOME) continue;
            int idx = cand, n = nref, miss = 0, got = 0, cur = -1; uint32_t t = tref; int lim = 30, ws = 0, wv = 0; int perf = per << 6;
            for (;;) {
                // next slot that can still be reached
                const uint32_t start_off = (uint32_t)(9 * SYM / 4 * 128 / 13) - LEAD * 128;
                do { t += perf >> 6; n++; if ((n & 3) == 0) idx = (idx + 1) % 240; F.slots += locked; if (locked && !ours(n) && (int32_t)(t + start_off - cyc()) < 6000) F.late++; } while ((int32_t)(t + start_off - cyc()) < 6000);
                TICK(); if (used >= total) break;
                if (seq[idx] != cur) { cur = seq[idx]; const uint32_t c = cyc(); hop(cur); const uint32_t d = cyc() - c; if (d > F.hop_max) F.hop_max = d; }
                const int32_t room = (int32_t)(t + start_off - cyc()); if (room < 0) { F.late += locked; continue; }
                now_us = (int64_t)used * 32 / 5; bool re = false;
                if (locked && ours(n + 1)) { const uint32_t c = cyc(); re = reply_plan(n + 1, now_us); if (re && T.mark && seq[(idx + 1) % 240] >= 33 && seq[(idx + 1) % 240] <= 46) USF(0) = '!'; const uint32_t d = cyc() - c; if (d > T.plan_max) T.plan_max = d; if ((int32_t)(t + start_off - cyc()) < 0) { F.late++; continue; } }
                uint32_t c = record_at(t + start_off, NREC);
                if (re) { cur = seq[(idx + 1) % 240]; turnaround(t + (perf >> 6) - (1732 - T.shift) * 160, cur); c = cyc(); }       // reply first, decode this packet afterwards
                L_buf = buf; L_n = NREC; int fr = 0; F.tried += locked;
                const bool ok = lora_track(LEAD * 13, c16, &o, &fr); const uint32_t d = cyc() - c; if (d > F.dec_max) F.dec_max = d; F.dec_sum += d / 160;
                const int x = o.init ^ seed, want = n & 255; bool v = false;
                if (!ok) F.nofix += locked;
                else if (((o.p[0] & 3) != 2 && x == want) || ((o.p[0] & 3) == 2 && x == 0)) v = true;
                else { F.badcrc += locked; if ((x & 0x3f00) == 0) F.other += locked; }
                if (v) {
                    got++; miss = 0; wv++; if (locked) { F.valid++; F.sync += (o.p[0] & 3) == 2; if ((o.p[0] & 3) == 0) memcpy(last_rc, o.p, 8); note(o.p, n, idx); }
                    int e = abs(fr) > 160 ? 0 : fr * 12; if (e > 300) e = 300; if (e < -300) e = -300;   // cycles: tone high = we are late
                    t -= e / 4; perf -= e / 4; F.err_sum += abs(e); F.err_mean += e;
                } else miss++;
                // A wrong place in the hop sequence still gets a few packets (neighbouring channels, about 1 in 15), so ask for many
                if (!locked && got >= 12) { locked = true; F.locks++; ws = wv = 0; }
                if (locked && ++ws == 250) { if (wv < 50) miss = 999; ws = wv = 0; }      // and drop a lock that hears too little
                if (!locked) { F.tests += ok; if (--lim <= 0) break; }
                if (locked && miss > 150) { locked = false; F.lost++; cand = 240; break; }
                ESP.wdtFeed();
            }
            F.per = perf >> 6;
        }
        locked = false;
    }
    xt_wsr_ps(ps); WR(CTRL, RD(CTRL) & 0x7FFA0000u);
    const uint32_t sent = F.slots;
    Serial.printf("OK RUN %d s: slots=%u valid=%u (%u/s) sync=%u badcrc=%u nothing=%u late=%u locks=%u lost=%u acq=%u | us: retune<=%u decode avg=%u max=%u\n", seconds, sent, F.valid, sent ? (uint32_t)((uint64_t)F.valid * 250 / sent) : 0, F.sync,
        F.badcrc, F.nofix, F.late, F.locks, F.lost, F.acq, F.hop_max / 160, F.tried ? F.dec_sum / F.tried : 0, F.dec_max / 160);
    if (F.valid > F.sync) {                              // four 10-bit channels of the last control packet
        uint32_t c[4]; for (int k = 0; k < 4; k++) c[k] = ((last_rc[1 + k] | (uint32_t)last_rc[2 + k] << 8) >> (2 * k)) & 1023;
        Serial.printf("last sticks: %u %u %u %u (0-1023)\n", c[0], c[1], c[2], c[3]);
    }
}
static void gain(int rf, int vga) {
    if (rf < 0) { if (RD(0x60000594u) & 1u) ((void (*)())0x40007648u)(); return; }
    static const uint8_t t[] = {0, 0x40, 0x60, 0x70, 0x78, 0x7c, 0x7f};
    ((void (*)())0x4000737cu)();
    auto rd = (uint32_t (*)(uint32_t, uint32_t))0x400074d8u; auto f = (void (*)(uint32_t, uint32_t, uint32_t))0x4000747cu;
    f(3, 1, t[rf]); f(3, 2, (rd(3, 2) & 0x1c7u) | ((uint32_t)vga << 3));
}
// ---- binding: UID -> hop sequence and CRC seed, as ExpressLRS 4.0 does ----
static void link_from_uid(const uint8_t *u) {
    uint32_t r = (uint32_t)u[2] << 24 | (uint32_t)u[3] << 16 | (uint32_t)u[4] << 8 | (uint8_t)(u[5] ^ 4);
    for (int i = 0; i < 240; i++) seq[i] = i % 80 == 0 ? 40 : i % 80 == 40 ? 0 : i % 80;
    for (int i = 0; i < 240; i++) if (i % 80) {
        r = (214013u * r + 2531011u) & 0x7fffffffu; const int j = i / 80 * 80 + (int)((r >> 16) % 79) + 1;
        const uint8_t t = seq[i]; seq[i] = seq[j]; seq[j] = t;
    }
    seed = (((int)u[4] << 8 | u[5]) ^ 0x0400) & 0x3fff; uid4 = u[4]; uid5 = u[5]; L_mirror = !(u[5] & 1);
}
static int g_rf = 4, g_vga = 4;
static void radio() { wifi_set_channel(7); delay(40); set_rf_freq_offset(chip6_phy_init_ctrl[1], 2442, -1638); gain(g_rf, g_vga); }     // right before listening: the Wi-Fi code changes the gain
static void store(const uint8_t *u) {                    // u = nullptr: forget
    for (int i = 0; i < 6; i++) EEPROM.write(1 + i, u ? u[i] : 255);
    EEPROM.write(0, u ? 0xE1 : 255); const bool ok = EEPROM.commit(); seed = -1; if (u) link_from_uid(u);
    Serial.printf(ok ? "OK stored\n" : "ERR flash\n");
}
void setup() {
    Serial.begin(921600); WiFi.persistent(false); wifi_station_set_auto_connect(0); WiFi.setAutoReconnect(false);
    WiFi.mode(WIFI_STA); wifi_station_set_auto_connect(0); wifi_station_set_reconnect_policy(false); wifi_station_disconnect();
    wifi_set_sleep_type(NONE_SLEEP_T); delay(100);          // no scan, no connection: the station has nothing to send
    buf = (uint32_t *)malloc(4 * MAXN); EEPROM.begin(16);
    if (EEPROM.read(0) == 0xE1) { uint8_t u[6]; for (int i = 0; i < 6; i++) u[i] = EEPROM.read(1 + i); link_from_uid(u); }
    Serial.printf("\nREADY %s, %s\n", buf ? "ELRS 250 Hz two-way, transmit off" : "ERR no memory", seed >= 0 ? "bound: type RUN" : "not bound: type BIND <binding phrase>");
}
void loop() {
    static char l[160]; static unsigned n = 0;
    if (!Serial.available()) return;
    const char c = Serial.read(); if (c == '\r') return; if (c != '\n') { if (n < sizeof l - 1) l[n++] = c; return; }
    l[n] = 0; n = 0; int a = 10, b = 1000;
    if (!strcmp(l, "BIND -")) store(nullptr);
    else if (!strncmp(l, "BIND ", 5) && l[5]) {
        MD5Builder m; uint8_t h[16]; m.begin(); m.add(String("-DMY_BINDING_PHRASE=\"") + (l + 5) + "\""); m.calculate(); m.getBytes(h); store(h);
        Serial.printf("UID %u,%u,%u,%u,%u,%u (compare with your radio's; keep it private)\n", h[0], h[1], h[2], h[3], h[4], h[5]);
    } else if (!strncmp(l, "UID ", 4) && strlen(l) == 16) {
        uint8_t u[6]; for (int i = 0; i < 6; i++) { const char h[3] = {l[4 + 2 * i], l[5 + 2 * i], 0}; u[i] = strtol(h, 0, 16); } store(u);
    } else if (reply_command(l)) {
    } else if (!strncmp(l, "RUN", 3)) {
        sscanf(l + 3, "%d %d", &a, &b); if (seed < 0) Serial.printf("ERR not bound\n"); else { Serial.printf("listening for %d s\n", a = constrain(a, 1, 300)); Serial.flush(); radio();
            prep(8); const uint32_t ps = xt_rsil(15), t = record(4000, 0, 5); xt_wsr_ps(ps); const uint32_t c100 = t / 40;      // cycles per sample * 100
            if (c100 < 12790 || c100 > 12810) Serial.printf("ERR %u.%02u cycles per sample, 128 needed: compiled differently?\n", c100 / 100, c100 % 100); else { if (T.mode == 2) a = min(a, 60); radio(); reply_begin(); radio(); follow(a, b); if (T.mode) reply_report(); if (T.mode == 2) T.mode = 0; } }
    } else if (sscanf(l, "G %d %d", &a, &b) == 2 && a >= 0 && a <= 6 && b >= 0 && b <= 7) { g_rf = a; g_vga = b; Serial.printf("OK gain\n"); }
    else Serial.printf("%s | BIND <binding phrase>, UID <12 hex>, BIND -, RUN [seconds] [threshold], G rf vga\n", seed >= 0 ? "bound" : "not bound");
}
