// SPDX-License-Identifier: GPL-3.0-or-later
// Serial commands while the link runs: BIND <phrase>, MODEL n, TXON, TXOFF, TXN?, TXO us (launch shift), TXSER and TXOUT (serial_port.h, outputs.h).
#pragma once
static const elrs_rate_t *rate_last;     // the rate of the last link, stored: the search starts there
static void rate_store(void) {
    nvs_handle_t h; rate_last = rp;
    if (nvs_open("elrs", NVS_READWRITE, &h) == ESP_OK) { nvs_set_u8(h, "rate", rp->code); nvs_commit(h); nvs_close(h); }
}
static void model_load(void) {
    nvs_handle_t h; uint8_t r = elrs_rates[0].code;
    if (nvs_open("elrs", NVS_READONLY, &h) == ESP_OK) { nvs_get_u8(h, "model", &elrs_model); nvs_get_u8(h, "rate", &r); nvs_close(h); }
    for (unsigned i = 0; i < sizeof elrs_rates / sizeof *elrs_rates; i++) if (elrs_rates[i].code == r) rp = rate_last = &elrs_rates[i];
}
static bool model_store(uint8_t m) {
    nvs_handle_t h; if (nvs_open("elrs", NVS_READWRITE, &h) != ESP_OK) return false;
    const bool ok = nvs_set_u8(h, "model", m) == ESP_OK && nvs_commit(h) == ESP_OK; nvs_close(h); elrs_model = m; return ok;
}
static void link_poll(void) {
    char l[96]; int v;
    if (burst_serial_poll_line(l, sizeof l) != 1) return;
    if (!strncmp(l, "BIND", 4) && elrs_setup_command(l)) return;   // BIND <phrase> | BIND - ; reset afterwards
    if (rest_command(l) || ser_command(l)) return;                                     // serial port and servo outputs (serial_port.h)
    if (sscanf(l, "MODEL %d", &v) == 1 && v >= -1 && v <= 63) {              // receiver number for Model Match, -1 = off; stored
        ELRS_REPLY(model_store(v < 0 ? 255 : v) ? "TXOK model %d\n" : "TXERR nvs %d\n", v); return; }
    if (sscanf(l, "TXLATE %d", &v) == 1) { reply_late = v != 0; ELRS_REPLY("TXOK late\n"); return; }
    if (!strcmp(l, "TXM?")) {        // packets per position after the reply slot, then cleared
        char o[200]; int n = snprintf(o, sizeof o, "TXS pos");
        for (int i = 0; i < 16; i++) n += snprintf(o + n, sizeof o - n, " %u", (unsigned)slot_pos[i]);
        memset(slot_pos, 0, sizeof slot_pos); ELRS_REPLY("%s\n", o); return;
    }
    if (lost_command(l)) return;     // TXMISS?, TXHIDE, TXA?, TXHOLD (lost.h)
    if (!strcmp(l, "TXON")) { ctx.on = true; combo.started = combo.last_ack_time = esp_timer_get_time(); ELRS_REPLY("TXOK on\n"); return; }
    if (!strcmp(l, "TXOFF")) { ctx.on = false; ELRS_REPLY("TXOK off\n"); return; }
    if (sscanf(l, "TXO %d", &v) == 1 && v >= -1500 && v <= 1500) { ctx.shift = v; ELRS_REPLY("TXOK shift %d\n", v); return; }
    if (sscanf(l, "TXFIX %d", &v) == 1) { ctx.fix = v != 0; ELRS_REPLY("TXOK fix %d\n", v); return; }
    if (sscanf(l, "TXWEAK %d", &v) == 1) { weak_on = v; ELRS_REPLY("TXOK weak %d\n", v); return; }      // see weak_on
    if (sscanf(l, "TXNOISE %d %d", &v, &weak_burst) == 2) { weak_noise = v; ELRS_REPLY("TXOK noise\n"); return; }      // see weak_test.h
    if (sscanf(l, "TXTUNE %d", &v) == 1 && abs(v) <= 400) { tune_auto = v == 1; tune_shift = v == 1 ? 0 : v; weak_reset(); weak_track.wait = 3; ELRS_REPLY("TXOK tune %d\n", v); return; }      // 1/1024 MHz, 1: by itself
    if (sscanf(l, "TXTWO %d", &v) == 1) { two_on = v; ELRS_REPLY("TXOK two %d\n", v); return; }      // see two_parts.h
    if (!strcmp(l, "TXWEAK?")) {     // packets by each part of the weak-signal decoder, then cleared
        ELRS_REPLY("TXS weak quick=%u wide=%u cleared=%u,%u corrected=%u swapped=%u search=%u two=%u offset=%d n=%d tune=%d\n", weak_count[0], weak_count[1], weak_count[2], weak_count[3],
            weak_count[4], weak_count[5], weak_count[6], two_count, (int)(1000 * weak_track.cfo), weak_track.n, tune_shift);
        memset(weak_count, 0, sizeof weak_count); two_count = 0; return;
    }
    if (!strcmp(l, "TXN?")) {
        ELRS_REPLY("TXS t=%lld on=%d valid=%u misses=%u resets=%u sync=%u reject=%u cand=%u tries=%u err=%u data=%u acks=%u rssi=%d snrq=%d lat=%d ratio=%d uplink=%u model=%d/%d rate=%d\n",
            (long long)esp_timer_get_time(), ctx.on, dual.valid, dual.misses, dual.dbg_reset, combo.rx.match_count, combo.rx.rejected_sync, combo.candidates,
            combo.attempts, combo.errors, combo.data_sent[0] + combo.data_sent[1] + combo.data_sent[2], combo.data_acks, combo.rx.rssi, combo.rx.snr_q4, combo.rx.latency, combo.rx.denom, combo.rx.ul_count,
            combo.rx.model == 255 ? -1 : combo.rx.model, elrs_model == 255 ? -1 : elrs_model, rp->hz);
        ELRS_REPLY("TXS2 setup=%d/%d back=%d late=%d att=%d shift=%d good=%d fixed=%u/%u st=%d,%d,%d,%d,%d,%d\n", ctx.setup_us, ctx.setup_max, ctx.back_us, ctx.late, ctx.att,
            ctx.shift, __builtin_popcountll(combo.rx.valid), ctx.fixed, ctx.fix_tries, ctx.status[0], ctx.status[1], ctx.status[4], ctx.status[5], ctx.status[8], ctx.status[11]);
        return;
    }
    if (!strcmp(l, "TXP?")) {      // average us per packet since the last TXP?; most: the longest decoding
        const unsigned a = profn[0] ? profn[0] : 1, c = profn[1] ? profn[1] : 1;
        ELRS_REPLY("TXP capture=%u wait_buffer=%u stage1=%u | core1 all=%u most=%u n=%u,%u\n", (unsigned)(prof[0] / a), (unsigned)(prof[1] / a), (unsigned)(prof[2] / a),
            (unsigned)(prof[4] / c), prof_max, a, c); prof_max = 0;
        memset(prof, 0, sizeof prof); memset(profn, 0, sizeof profn); return;
    }
    if (!strcmp(l, "TXF?")) {      // fast filter against the plain one on pseudo-random samples
        static uint32_t w[FIR_L + 4]; unsigned bad = 0, r = 1; uint32_t cyc = 0;
        for (int n = 0; n < 130; n++) {
            for (int i = 0; i < FIR_L + 4; i++) { r = r * 1103515245u + 12345u; w[i] = r; }
            int32_t a, b; const uint32_t t = esp_cpu_get_cycle_count(); fir_once(w, n % 13, &a, &b); cyc += esp_cpu_get_cycle_count() - t;
            bad += a != fir_plain(w, fir_c[n % 13][0], 0); bad += b != fir_plain(w, fir_c[n % 13][1], 1);
        }
        ELRS_REPLY("TXF wrong=%u of 260, cycles per output=%u\n", bad, (unsigned)(cyc / 130)); return;
    }
    ELRS_REPLY("TXERR\n");
}
