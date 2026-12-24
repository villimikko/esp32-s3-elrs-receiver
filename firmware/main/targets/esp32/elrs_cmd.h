// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
/* On-chip ELRS LoRa receive benchmark: "ELRS <captures> [sf cr inverted]".
 * Captures 16380 samples at 16 MS/s, screens the ELRS channels inside the window, decodes
 * candidate channels on the ESP32 itself and reports timing and decoded packets. */
#include "elrs_lora.h"
#include "esp_heap_caps.h"
#include <math.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "driver/gptimer.h"
// Stops this core until shortly before time t (us): cooler than waiting in a loop. A timer interrupt wakes it.
static int chip_rssi;               // the chip's own figure, for comparison (TXREST)
static int nap_on = 1; static bool nap_rate; static int64_t nap_us;      // nap_rate: too fast a rate, decoding needs all the time (TXNAP 2: sleep all the same)
static bool IRAM_ATTR nap_wake(gptimer_handle_t h, const gptimer_alarm_event_data_t *e, void *a) { return false; }
static void core_nap(int64_t t) {
    static gptimer_handle_t h; static bool failed;
    if (!nap_on || (nap_rate && nap_on < 2) || failed) return;
    if (!h) {
        const gptimer_config_t c = {.clk_src = GPTIMER_CLK_SRC_DEFAULT, .direction = GPTIMER_COUNT_UP, .resolution_hz = 1000000};
        const gptimer_event_callbacks_t cb = {.on_alarm = nap_wake};
        if (gptimer_new_timer(&c, &h) || gptimer_register_event_callbacks(h, &cb, NULL) || gptimer_enable(h) || gptimer_start(h)) { failed = true; return; }
    }
    for (;;) {
        const int64_t now = esp_timer_get_time(), left = t - now - 25;
        if (left < 30) return;
        uint64_t n; const unsigned old = XTOS_SET_INTLEVEL(3);           // the alarm must not come before the core sleeps
        gptimer_get_raw_count(h, &n);
        const gptimer_alarm_config_t al = {.alarm_count = n + (uint64_t)left};
        gptimer_set_alarm_action(h, &al);
        __asm__ volatile("waiti 0" ::: "memory"); XTOS_RESTORE_INTLEVEL(old);
        nap_us += esp_timer_get_time() - now;
    }
}
/* Wait for a capture time: sleep through the scheduler for the bulk (CPU free for other tasks), spin only the
   last ~1.5 ms for timing precision. */
static void elrs_wait_until(int64_t t) {
    const int64_t tick_us = 1000000 / configTICK_RATE_HZ;
    int64_t left = t - esp_timer_get_time();
    if (left > 1500 + tick_us) vTaskDelay((TickType_t)((left - 1500) / tick_us));
    core_nap(t);
    while (esp_timer_get_time() < t) {}
}
static void reply_wait_until(int64_t t) {                 // before a reply: awake, a late wake-up would cost the reply
    const int on = nap_on; nap_on = 0; elrs_wait_until(t); nap_on = on;
}
#ifndef ELRS_ACQ
#define ELRS_ACQ(n, us) acquire_iq((n), 0, 0, (us))
#endif
#ifndef ELRS_SAMPLES
#define ELRS_SAMPLES samples
#endif
#ifndef ELRS_REPLY
#define ELRS_REPLY reply
#endif
static inline int32_t elrs_slots(int64_t dt, int64_t p) { return (int32_t)((dt + (dt < 0 ? -p/2 : p/2)) / p); }
static uint32_t elrs_now(void) { return (uint32_t)esp_timer_get_time(); }

static bool elrs_command(const char *line) {
    unsigned count, sf = 5, cr = 6, inv = 0;
    int got = sscanf(line, "ELRS %u %u %u %u", &count, &sf, &cr, &inv);
    if (got < 1 || strncmp(line, "ELRS ", 5)) return false;
    if (count < 1 || count > 100000 || (sf != 5 && sf != 6) || (cr != 5 && cr != 6 && cr != 8)) {
        ELRS_REPLY("ERR args\n");
        return true;
    }
    elrs_lora_now_us = elrs_now;
    elrs_lora_cfg_t cfg = {(uint8_t)sf, (uint8_t)cr, 8, inv != 0, 0, 0, false};
    float offs[16], chans[16];
    int nch = 0;
    for (int i = 0; i < 80 && nch < 16; i++) {
        float c = 2400.4f + i, d = c - (float)frequency_mhz;
        if (d > -7.45f && d < 7.45f) { chans[nch] = c; offs[nch++] = d * 1e6f; }
    }
    uint64_t acq = 0, pack = 0, screen = 0, dec = 0, worst_dec = 0;
    elrs_lora_timing_t tm = {0};
    unsigned attempts = 0, valid = 0, withpl = 0, fails = 0;
    int64_t start = esp_timer_get_time();
    for (unsigned k = 0; k < count; k++) {
        unsigned el;
        int64_t t0 = esp_timer_get_time();
        if (!ELRS_ACQ(16380, &el)) { fails++; continue; }
        int64_t t1 = esp_timer_get_time();
        pack_iq8(16380);
        int64_t t2 = esp_timer_get_time();
        float pwr[16], noise;
        const int8_t *iq = (const int8_t *)ELRS_SAMPLES;
        elrs_lora_band_power(iq, 16380, offs, nch, pwr, &noise);
        int64_t t3 = esp_timer_get_time();
        for (int c = 0; c < nch; c++) {
            if (pwr[c] < 4 * noise) continue;   /* ~6 dB: the demodulator works to ~0 dB SNR */
            // a packet leaks into the neighbouring 1 MHz channels: only try local maxima
            if ((c > 0 && pwr[c - 1] > pwr[c]) || (c + 1 < nch && pwr[c + 1] > pwr[c])) continue;
            attempts++;
            elrs_lora_decode_t d[2];
            int64_t td = esp_timer_get_time();
            int nd = elrs_lora_decode_channel(iq, 16380, offs[c], &cfg, d, 2, &tm);
            uint64_t dt = esp_timer_get_time() - td;
            dec += dt;
            if (dt > worst_dec) worst_dec = dt;
            for (int i = 0; i < nd; i++) {
                if (!d[i].have_payload) continue;
                withpl++;
                int init = elrs_ota4_solve_init(d[i].payload);
                bool ok = d[i].parity_ok == d[i].parity_total && d[i].parity_total > 0;
                if (ok) valid++;
                if (!ok) continue;
                uint16_t ch[4];
                elrs_ota4_channels(d[i].payload, ch);
                ELRS_REPLY("PKT %u %.1f %02x%02x%02x%02x%02x%02x%02x%02x init=%04x par=%d/%d ch=%u,%u,%u,%u t=%lld\n",
                      k, chans[c], d[i].payload[0], d[i].payload[1], d[i].payload[2], d[i].payload[3],
                      d[i].payload[4], d[i].payload[5], d[i].payload[6], d[i].payload[7], init,
                      d[i].parity_ok, d[i].parity_total, ch[0], ch[1], ch[2], ch[3], (long long)(t0 - start));
            }
        }
        acq += t1 - t0; pack += t2 - t1; screen += t3 - t2;
        if ((k & 15) == 15) vTaskDelay(1);   /* let the idle task feed the watchdog */
    }
    int64_t wall = esp_timer_get_time() - start;
    ELRS_REPLY("ELRSTIME caps=%u fails=%u wall_us=%lld acq_us=%llu pack_us=%llu screen_us=%llu decode_us=%llu ddc_us=%u search_demod_us=%u\n",
          count, fails, (long long)wall, acq, pack, screen, dec, (unsigned)tm.us_ddc, (unsigned)tm.us_search);
    ELRS_REPLY("ELRSDONE attempts=%u worst_decode_us=%llu with_payload=%u parity_ok=%u static_bytes=%d free_heap=%u min_free_heap=%u\n",
          attempts, worst_dec, withpl, valid, elrs_lora_static_bytes(),
          (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT), (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT));
    return true;
}

#ifdef ELRS_STAGE1_SIMD
/* "ELRSS1CMP": one raw burst through the scalar and the SIMD stage 1, compare outputs (2.4 MHz offset). */
static bool elrs_s1cmp_command(const char *line) {
    if (strcmp(line, "ELRSS1CMP")) return false;
    unsigned el;
    if (!ELRS_ACQ(16380, &el)) { ELRS_REPLY("ERR capture\n"); return true; }
    int16_t *a = (int16_t *)0x3fcb0000u, *b = (int16_t *)0x3fcb5000u;
    int64_t t0 = esp_timer_get_time();
    int ma = elrs_lora_stage1_words((const uint32_t *)ELRS_SAMPLES, 16380, 2.4e6f, false, a);
    int64_t t1 = esp_timer_get_time();
    int mb = elrs_lora_stage1_words_simd((const uint32_t *)ELRS_SAMPLES, 16380, 2.4e6f, false, b);
    int64_t t2 = esp_timer_get_time();
    int n = ma < mb ? ma : mb; int64_t se = 0, sa = 0; int maxd = 0, maxa = 0;
    for (int k = 0; k < 2 * n; k++) { int d = a[k] - b[k]; if (d < 0) d = -d; if (d > maxd) maxd = d; se += (int64_t)d * d; sa += (int64_t)a[k] * a[k]; if (abs(a[k]) > maxa) maxa = abs(a[k]); }
    ELRS_REPLY("S1CMP scalar_us=%lld simd_us=%lld m=%d/%d maxdiff=%d rms_err=%d rms_sig=%d maxabs=%d\n", (long long)(t1 - t0), (long long)(t2 - t1),
               ma, mb, maxd, (int)sqrtf((float)se / (2 * n)), (int)sqrtf((float)sa / (2 * n)), maxa);
    return true;
}
#endif
static bool elrs_bench_command(const char *line) {
#ifdef ELRS_STAGE1_SIMD
    if (elrs_s1cmp_command(line)) return true;
#endif
    if (strcmp(line, "ELRSBENCH")) return false;
    unsigned el;
    if (!ELRS_ACQ(16380, &el)) { ELRS_REPLY("ERR capture\n"); return true; }
    pack_iq8(16380);
    const volatile int8_t *iq = (const volatile int8_t *)ELRS_SAMPLES;
    int64_t t0 = esp_timer_get_time();
    int32_t acc = 0;
    for (int i = 0; i < 2 * 16380; i++) acc += iq[i];            /* read the reserved SRAM bank */
    int64_t t1 = esp_timer_get_time();
#ifdef ELRS_WORKBUF
    int8_t *copy = (int8_t *)ELRS_WORKBUF;
#else
    int8_t *copy = malloc(2 * 16380);
#endif
    if (!copy) { ELRS_REPLY("ERR nomem\n"); return true; }
    memcpy(copy, (const void *)ELRS_SAMPLES, 2 * 16380);
    int64_t t2 = esp_timer_get_time();
    for (int i = 0; i < 2 * 16380; i++) acc += copy[i];          /* read normal DRAM */
    int64_t t3 = esp_timer_get_time();
    elrs_lora_cfg_t cfg = {5, 6, 8, false, 0, 0, false};
    elrs_lora_decode_t d[1];
    elrs_lora_timing_t tm = {0};
    elrs_lora_now_us = elrs_now;
    elrs_lora_decode_channel((const int8_t *)ELRS_SAMPLES, 16380, 0, &cfg, d, 1, &tm);
    uint32_t ddc_reserved = tm.us_ddc, srch = tm.us_search;
    {   /* stage profile on the DRAM copy */
        extern int elrs_prof_mode; unsigned pm[3];
        for (int mode = 2; mode >= 0; mode--) {
            elrs_prof_mode = mode; elrs_lora_timing_t t2 = {0};
            elrs_lora_decode_channel(copy, 16380, 0, &cfg, d, 1, &t2); pm[mode] = t2.us_ddc;
        }
        elrs_prof_mode = 0;
        {   /* memory speed: 4 KB in the work buffer vs 4 KB on the stack */
            static volatile int32_t msink; int8_t stk[4096]; memcpy(stk, copy, sizeof stk);
            int64_t m0 = esp_timer_get_time(); int32_t s = 0;
            for (int r = 0; r < 8; r++) for (int i = 0; i < 4096; i += 4) s += *(const int32_t *)(copy + i);
            int64_t m1 = esp_timer_get_time();
            for (int r = 0; r < 8; r++) for (int i = 0; i < 4096; i += 4) s += *(const int32_t *)(stk + i);
            int64_t m2 = esp_timer_get_time(); msink = s;
            ELRS_REPLY("MEMSPEED workbuf_32KB_us=%lld stack_32KB_us=%lld\n", (long long)(m1 - m0), (long long)(m2 - m1));
        }
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
        {   /* split pieces on this core with the other core idle: SF6 channelise + timed search (narrow / wide) */
#ifdef ELRS_CHBUF2_ADDR
            void *cb = (void *)ELRS_CHBUF2_ADDR; const bool cb_heap = false;
#else
            void *cb = heap_caps_malloc(elrs_lora_ch_bytes(), MALLOC_CAP_8BIT); const bool cb_heap = true;
#endif
            if (cb) {
                elrs_lora_cfg_t c6 = {6, 8, 8, false, 0, 0, false}; elrs_lora_decode_t d6;
                int64_t a0 = esp_timer_get_time();
                int ny = elrs_lora_channelise(copy, 16380, 0, false, cb);
                int64_t a1 = esp_timer_get_time();
                extern volatile unsigned elrs_fft_calls; unsigned f0 = elrs_fft_calls;
                elrs_lora_decode_timed_ch(cb, ny, 0, &c6, -64, 24, &d6);
                int64_t a2 = esp_timer_get_time(); unsigned f1 = elrs_fft_calls;
                ELRS_REPLY("SPLITFFT narrow_calls=%u\n", f1 - f0);
                { extern void elrs_lora_fft_profile(unsigned us[4]); unsigned u4[4]; elrs_lora_fft_profile(u4);
                  ELRS_REPLY("FFTPROF x100 sym_fft_us=%u fft_us=%u bitrev_us=%u dechirp_us=%u\n", u4[0], u4[1], u4[2], u4[3]); }
#ifdef ELRS_SC16_BENCH
                { extern void elrs_lora_sc16_profile(unsigned us[2]); unsigned u2[2]; elrs_lora_sc16_profile(u2);
                  ELRS_REPLY("SC16PROF x100 sym_sc16_us=%u s3_fft_us=%u\n", u2[0], u2[1]); }
#endif
                elrs_lora_decode_timed_ch(cb, ny, 0, &c6, -64, 72, &d6);
                int64_t a3 = esp_timer_get_time();
                ELRS_REPLY("SPLITBENCH chan_us=%lld search24_us=%lld search72_us=%lld\n", (long long)(a1 - a0), (long long)(a2 - a1), (long long)(a3 - a2));
                if (cb_heap) heap_caps_free(cb);
            } else ELRS_REPLY("SPLITBENCH nomem\n");
        }
#endif
        ELRS_REPLY("BENCHDDC read_only_us=%u stage1_us=%u full_us=%u\n", pm[2], pm[1], pm[0]);
    }
    memset(&tm, 0, sizeof tm);
    elrs_lora_decode_channel(copy, 16380, 0, &cfg, d, 1, &tm);
    ELRS_REPLY("BENCH read_reserved_us=%lld memcpy_us=%lld read_dram_us=%lld ddc_from_reserved_us=%u ddc_from_dram_us=%u search_us=%u/%u acc=%d\n",
          (long long)(t1 - t0), (long long)(t2 - t1), (long long)(t3 - t2), ddc_reserved, tm.us_ddc, srch, tm.us_search, (int)acc);
#ifndef ELRS_WORKBUF
    free(copy);
#endif
    return true;
}

/* FHSS-aware tracking: "ELRSF <captures> <uid2..5 as 8 hex digits>".
 * Waits for a SYNC packet (sync channel 2440.4 MHz) to learn sequence index + nonce, then captures only
 * slots whose hop channel is receivable at the current tuning (in-band, or aliased by +-16 MHz), decodes
 * that channel with a narrow SFD search and checks the decoded nonce against the prediction. */
static uint8_t fhss_seq[240];
static uint32_t fhss_rng;
static uint16_t fhss_rand(void) { fhss_rng = (214013u * fhss_rng + 2531011u) % 2147483648u; return fhss_rng >> 16; }
static void fhss_build(uint32_t seed) {
    fhss_rng = seed;
    for (int i = 0; i < 240; i++) fhss_seq[i] = (i % 80 == 0) ? 40 : (i % 80 == 40) ? 0 : i % 80;
    for (int i = 0; i < 240; i++) {
        if (i % 80 == 0) continue;
        int off = (i / 80) * 80, r = fhss_rand() % 79 + 1;
        uint8_t t = fhss_seq[i]; fhss_seq[i] = fhss_seq[off + r]; fhss_seq[off + r] = t;
    }
}
/* channel -> offset from the tuned centre as seen in the 16 MS/s capture (aliasing folds +-16 MHz) */
static bool fhss_offset(int ch, float *off) {
    float f = 2400.4f + ch - (float)frequency_mhz;
    if (f > 8.0f) f -= 16.0f;
    else if (f < -8.0f) f += 16.0f;
    if (f > 7.45f || f < -7.45f) return false;
    if (2400.4f + ch - (float)frequency_mhz > 24.0f || 2400.4f + ch - (float)frequency_mhz < -24.0f) return false;
    *off = f * 1e6f;
    return true;
}

static bool elrs_fhss_command(const char *line) {
    unsigned count, uid;
    if (strncmp(line, "ELRSF ", 6) || sscanf(line, "ELRSF %u %x", &count, &uid) != 2) return false;
    uint8_t u2 = uid >> 24, u3 = uid >> 16, u4 = uid >> 8, u5 = uid;
    fhss_build(((uint32_t)u2 << 24) | ((uint32_t)u3 << 16) | ((uint32_t)u4 << 8) | (uint8_t)(u5 ^ 4));
    const unsigned crc_hi = ((((unsigned)u4 << 8) | u5) ^ 0x0400u) >> 8 & 0x3F;
    elrs_lora_now_us = elrs_now;
    elrs_lora_cfg_t cfg = {5, 6, 8, false, 0, 0, false};
    const float SPS = 1.625f, P = 2000.0f;
    const int target = (int)(100 * SPS);
    const unsigned NLOCK = 13600;   /* 850 us: SFD at 100 us + 17.25 symbols + margin */
    float offs[16]; int nch = 0;
    for (int i = 0; i < 80 && nch < 16; i++) {
        float d = 2400.4f + i - (float)frequency_mhz;
        if (d > -7.45f && d < 7.45f) offs[nch++] = d * 1e6f;
    }
    /* acquisition state */
    bool phase = false, locked = false;
    int64_t t_ref = 0; int32_t n_ref = 0; int idx_ref = 0;
    static uint8_t cand[240]; int ncand = 0;
    unsigned valid = 0, caps = 0, nonce_err = 0, misses = 0, syncs = 0, acq_pkts = 0;
    int64_t start = esp_timer_get_time(), last_t = 0, lock_t = 0; uint64_t gap_max = 0, gap_sum = 0; unsigned ngap = 0;
    uint64_t w_wait = 0, w_acq = 0, w_dec = 0;
    for (unsigned k = 0; k < count; k++) {
        int32_t n_slot = 0; float off = 0;
        int64_t tw0 = esp_timer_get_time();
        if (phase) {
            int64_t now = esp_timer_get_time();
            int32_t n = n_ref + (int32_t)((now + 400 - t_ref) / (int64_t)P) + 1;
            if (locked) {
                for (int tries = 0; tries < 400; tries++, n++) {
                    int idx = ((idx_ref + (n >> 2) - (n_ref >> 2)) % 240 + 240) % 240;
                    if (fhss_offset(fhss_seq[idx], &off)) break;
                }
            }
            n_slot = n;
            int64_t t_start = t_ref + ((int64_t)(n - n_ref) * (int64_t)P) - (int64_t)(target / SPS);
            elrs_wait_until(t_start);
            cfg.search_lo = target - (int)(40 * SPS);
            cfg.search_hi = target + (int)(40 * SPS);
        }
        unsigned el;
        int64_t t0 = esp_timer_get_time();
        w_wait += t0 - tw0;
        unsigned ncap = locked ? NLOCK : 16380;
        if (!ELRS_ACQ(ncap, &el)) continue;
        pack_iq8(ncap);
        caps++;
        int64_t ta = esp_timer_get_time(); w_acq += ta - t0;
        const int8_t *iq = (const int8_t *)ELRS_SAMPLES;
        elrs_lora_decode_t d[1];
        float obs_off = 0; bool got = false;
        if (locked) {
            int nd = elrs_lora_decode_channel(iq, ncap, off, &cfg, d, 1, NULL);
            got = nd == 1 && d[0].have_payload && d[0].parity_ok == d[0].parity_total && d[0].parity_total > 0;
            obs_off = off;
        } else {
            float pwr[16], noise;
            elrs_lora_band_power(iq, 16380, offs, nch, pwr, &noise);
            for (int c = 0; c < nch && !got; c++) {
                if (pwr[c] < 4 * noise) continue;   /* ~6 dB: the demodulator works to ~0 dB SNR */
                if ((c > 0 && pwr[c - 1] > pwr[c]) || (c + 1 < nch && pwr[c + 1] > pwr[c])) continue;
                int nd = elrs_lora_decode_channel(iq, 16380, offs[c], &cfg, d, 1, NULL);
                got = nd == 1 && d[0].have_payload && d[0].parity_ok == d[0].parity_total && d[0].parity_total > 0;
                obs_off = offs[c];
            }
        }
        w_dec += esp_timer_get_time() - ta;
        if (!got) { if (locked) misses++; if ((k & 15) == 15) vTaskDelay(1); continue; }
        int init = elrs_ota4_solve_init(d[0].payload);
        if (init < 0 || (unsigned)(init >> 8) != crc_hi) { if (locked) misses++; continue; }
        int64_t t_sfd = t0 + (int64_t)(d[0].t_sfd / SPS);
        int type = d[0].payload[0] & 3;
        uint8_t n_dec = (type == 2) ? d[0].payload[2] : (uint8_t)((init & 0xFF) ^ u5);
        if (type == 2) syncs++;
        if (!phase) {                         /* first packet: time and nonce reference */
            phase = true; t_ref = t_sfd; n_ref = n_dec; ncand = 240;
            for (int i = 0; i < 240; i++) cand[i] = 1;
        }
        /* absolute slot number of this packet: nearest to the time estimate, consistent with nonce mod 256 */
        int32_t est = n_ref + elrs_slots(t_sfd - t_ref, (int64_t)P);
        int32_t dlt = (int32_t)((uint8_t)(n_dec - (uint8_t)est));
        if (dlt > 128) dlt -= 256;
        int32_t n_abs = est + dlt;
        if (locked && n_abs != n_slot) { nonce_err++; continue; }
        if (!locked) {
            acq_pkts++;
            if (type == 2) {                  /* SYNC gives the index directly */
                int K = ((d[0].payload[1] - ((n_abs >> 2) - (n_ref >> 2))) % 240 + 240) % 240;
                for (int i = 0; i < 240; i++) cand[i] = (i == K);
            } else {
                for (int K = 0; K < 240; K++) {
                    if (!cand[K]) continue;
                    int idx = ((K + (n_abs >> 2) - (n_ref >> 2)) % 240 + 240) % 240;
                    float po;
                    if (!fhss_offset(fhss_seq[idx], &po) || fabsf(po - obs_off) > 0.6e6f) cand[K] = 0;
                }
            }
            ncand = 0; int K1 = -1;
            for (int i = 0; i < 240; i++) if (cand[i]) { ncand++; K1 = i; }
            if (ncand == 0) { phase = false; continue; }      /* inconsistent: start over */
            if (ncand == 1) {
                locked = true; idx_ref = K1; lock_t = t_sfd;
                ELRS_REPLY("LOCK idx_ref=%d after %u packets t=%lld\n", K1, acq_pkts, (long long)(t_sfd - start));
            }
        }
        /* PLL on the reference time */
        int64_t pred = t_ref + ((int64_t)(n_abs - n_ref) * (int64_t)P);
        t_ref += (t_sfd - pred) / 2;
        if (!locked) continue;
        valid++;
        if (last_t) { uint64_t g = t_sfd - last_t; gap_sum += g; ngap++; if (g > gap_max) gap_max = g; }
        last_t = t_sfd;
        if (valid <= 10 || (valid % 100) == 0) {
            uint16_t ch[4]; elrs_ota4_channels(d[0].payload, ch);
            ELRS_REPLY("PKT n=%ld hop_ch=%u ch10=%u,%u,%u,%u t=%lld\n", (long)n_abs,
                  fhss_seq[((idx_ref + (n_abs >> 2) - (n_ref >> 2)) % 240 + 240) % 240], ch[0], ch[1], ch[2], ch[3],
                  (long long)(t_sfd - start));
        }
        if ((k & 15) == 15) vTaskDelay(1);
    }
    int64_t wall = esp_timer_get_time() - start;
    int64_t lw = lock_t ? esp_timer_get_time() - lock_t : 0;
    ELRS_REPLY("ELRSFDONE caps=%u wall_us=%lld locked_us=%lld valid=%u rate_x100=%u misses=%u nonce_err=%u syncs=%u\n",
          caps, (long long)wall, (long long)lw, valid, (unsigned)(valid * 100000000ull / (lw ? lw : 1)), misses, nonce_err, syncs);
    ELRS_REPLY("ELRSFPROF wait_us=%llu acq_us=%llu decode_us=%llu\n", w_wait, w_acq, w_dec);
    ELRS_REPLY("ELRSFGAPS gap_avg_us=%llu gap_max_us=%llu acq_pkts=%u\n", ngap ? gap_sum / ngap : 0, gap_max, acq_pkts);
    return true;
}

/* ---------------------------------------------------------------------------------------------
 * Dual-core FHSS tracking: "ELRSD <captures> <uid hex>".
 * Core 0 (this task): picks the next receivable slot, captures, packs and copies into a free
 * buffer. Core 1 (worker): decodes, checks nonce, runs acquisition and the timing PLL.
 * ------------------------------------------------------------------------------------------- */
#include "freertos/queue.h"
#include "freertos/semphr.h"
typedef struct { int buf; int late; int early; bool whole, held;      // held: at the place of the lost lock (hold.h)
                 bool slow, pipe; int wide, cand, ch;      // clean_stream.h: two at a time; time window, trial place in the hop list or -1, channel
                 bool search;                               // the packet time is known only roughly: look for the start
                  int64_t t0; int32_t n_slot; float off; unsigned ncap; bool locked; bool ring; int exp_idx;
                 bool split; int ny; int rssi, snr_q4, latency; const int8_t *raw; } elrs_job_t;
/* split jobs: core 0 has already channelised the burst into chbuf[buf] (ny samples); core 1 only searches/demods.
   raw jobs: the worker reads the capture bank directly (core 0 waits for it). */
static void *chbuf[2]; static bool chbuf_heap, dual_buf_heap;   /* split: stage-1 int16 buffers (core 0 -> core 1) */
static void *chwork; static bool chwork_heap;                    /* core 1's channel buffer for stages 2+3 */
#define ELRS_S1_BYTES ((16380u / 4u + 16u) * 4u)
static int elrs_core_id(void) { return (int)xPortGetCoreID(); }
typedef struct {
    portMUX_TYPE mux;
    volatile bool phase, locked, stop;
    volatile int64_t t_ref; volatile int32_t n_ref; volatile int idx_ref;
    uint8_t cand[240];
    uint8_t u5; unsigned crc_hi;
    volatile unsigned valid, misses, nonce_err, acq_pkts, done_jobs;
    volatile int64_t last_t, lock_t, start; volatile uint64_t gap_sum, gap_max; volatile unsigned ngap;
    volatile uint64_t busy_us;
    volatile unsigned dbg_got, dbg_crc, dbg_reset, dbg_cand_min;
    volatile unsigned hist[26];   /* gap histogram, 10 ms bins, last = >=250 ms */
    unsigned base16; uint32_t sync;       // sync: FLRC sync word
    bool r250; unsigned base;     /* 250 Hz mode (SF6, timed decode); CRC init base = OtaCrcInitializer */
    volatile int nonce_stage;     /* 250 Hz acquisition: 0 none, 1 provisional, 2 confirmed */
    volatile unsigned fail_run, tailfix, sfd_hits, res_n; volatile uint64_t res_abs; volatile int64_t res_max;
    volatile uint16_t last_ch[4]; volatile uint8_t last_sw; volatile unsigned retimes;
    bool hop;                      /* follow the hops: fast PLL retune per slot (needs ELRS_TUNE_FAST) */
    bool ring;                     /* whole-packet ring captures when locked (needs ELRS_RING) */
    volatile unsigned ring_caps, ring_fail, par_full, par_bits_ok, par_bits;
} elrs_dual_t;
static elrs_dual_t dual;
static int8_t *dual_buf[2];
// The idle task must run now and then (task watchdog, 5 s). Waiting for the next tick takes up to 1 ms and often costs a packet: once a second is enough.
static int lost_why;          // lost.h
static void idle_turn(int every) { static int64_t last; const int64_t now = esp_timer_get_time(); if (now - last > every) { last = now; vTaskDelay(1); lost_why = 3; } }
static int8_t *dual_hi; static unsigned dual_split = 16380;
static QueueHandle_t dual_jobs, dual_free;
static float dual_offs[16]; static int dual_nch;

#include "rates.h"
#define P ((float)rp->us)
#define R250_AIM_US (rp->aim)   /* capture start after SFD start: 2.25 SFD + 0.5 symbol (78.77 us) */
#define R250_TFIX   (rp->tfix + (j.locked ? (int)(j.early*SPS) : 0))   /* TXEARLY applies to locked captures only */    /* expected first fixed upchirp index at that aim (1.625 MS/s) */
#define R250_WIN_NARROW 24   /* +-15 us first-pass timing window */
#define ELRS_RING_LEAD_US 150 /* ring capture starts this long before the predicted SFD */
#ifndef ELRS_PLAN_MARGIN_US
#define ELRS_PLAN_MARGIN_US 150   /* earliest slot = now + this (retune + wait setup); was 400 */
#endif
#include "combo.h"
#include "clean_whole.h"
#include "clean_blank.h"
#include "clean_stream.h"
#include "slow_reply.h"
// 250 and 500 Hz: a new lock is on trial until packets arrive on three later hops. The SYNC channel is in the hop list three times: without a SYNC
// packet the places are tried one after the other.
static volatile bool probe; static volatile uint8_t probe_id; static int probe_k[3], probe_n, probe_at, probe_hop, probe_tries, probe_hops, watch_n, watch_ok; static unsigned watch_sync;
static int64_t proof_t = -1000000, proof_first = -1000000; static unsigned proof_held;      // last packet that counted, last one that waits for a second
static unsigned places_fixed, pattern_drops; static bool hop_full; static int hop_last, hop_cur, hop_empty, hop_lone;      // packets in this hop, empty hops before it, lone full hops
static unsigned probe_stat[4];       // locks started, passed, next place, given up
#ifdef ELRS_Q16CH_ADDR
#define FINE_MEM ((int16_t *)0x3fcb8c00u)      // 2 KB between the spectra and the chirp table of the replies
#define FINE_COS (FINE_MEM + 768)
#define FINE_SETS 2
#define FINE_FAST
#define FINE_CLEAR_Q 5.f                        // quick look: strongest tone over the average, in power
#include "elrs_fine.h"
// 250 and 500 Hz: the finer decoder comes first once it knows the frequency offset; the older one teaches it and is the second chance.
extern int16_t *dsps_fft_w_table_sc16;
static void fine_mul(const int16_t *q, const int16_t *r, int16_t *b, int n4, int sh) { slow_mul(q, r, b, n4, sh, false); }
static void fine_fft(int16_t *x, int n) { s3_fft2r_sc16_rnd(x, n, dsps_fft_w_table_sc16); }
static const fine_mem_t fine_mem = {FINE_MEM, FINE_MEM + 256, (int32_t *)(void *)(FINE_MEM + 512), (const uint16_t *)(FINE_MEM + 640), fine_fft, fine_mul, NULL};
static fine_track_t fine_track; static int fine_on = 1, fine_sf, fine_bad; static unsigned fine_ok, fine_miss, fine_look[3], fine_listed, fine_moves, fine_noise, fine_rounds; static int fine_us, fine_left, fine_left_min = 1 << 20; static float fine_e[3]; static int64_t fine_full_time; static int fine_list = 1, fine_wide = 3;
static void fine_setup(int sf) {
    if (fine_sf == sf) return;
    const int M = 1 << sf, N = 2 * M; uint16_t *const rv = (uint16_t *)(FINE_MEM + 640);
    for (int k = 0; k < M; k++) { rv[2*k] = (uint16_t)(2 * (slow_rev((uint32_t)k) >> (31 - sf))); rv[2*k+1] = (uint16_t)(2 * (slow_rev((uint32_t)(N - M + k)) >> (31 - sf))); }
    for (int k = 0; k < 64; k++) (FINE_MEM + 512)[k] = (int16_t)k;       // position numbers for fine_scan, then room for 64 powers
    fine_cos_ok = false; fine_sf = sf; fine_track = (fine_track_t){0}; fine_bad = 0;
}
#endif
#include "lost.h"
#include "hold.h"
#include "clean_cmd.h"
static int clean_ny;
// Recorded channel signal (int16 I/Q, 1.625 MS/s) with what the decoder made of it. For local analysis only.
static void clean_send(int ok, const elrs_job_t *j, const elrs_lora_decode_t *d) {
    if (clean_dump<=0 || !j->split) return;
    char h[200];
    const int n=snprintf(h,sizeof h,"TXREC ok=%d slot=%d ch=%d rssi=%d ny=%d expect=%u tsfd=%d kfix=%d nsym=%d score100=%d late=%d lat=%d\n",ok,(int)j->n_slot,
        combo_channel(j->n_slot,dual.n_ref,dual.idx_ref),j->rssi,clean_ny,(unsigned)((dual.base^(unsigned)(j->n_slot&255))&0x3fff),d->t_sfd,d->kfix,d->nsym,(int)(d->score*100),j->late,j->latency);
    burst_serial_send(h,n);
    burst_serial_send(j->whole ? (const void *)WHOLE_Q : (const void *)ELRS_Q16CH_ADDR,clean_ny*4);
    clean_dump--;
}
static flrc_out_t flrc_seen;
static int flrc_text(char *h, int n) {
    const flrc_out_t f = flrc_seen;
    return snprintf(h, n, "TXS flrc clear=%.2f cfo=%.0fkHz cost=%d filter1=%uus filter2=%uus wait=%uus want=%d\n", (double)f.clear, (double)(f.cfo * 1e-3f), f.cost,
                    (unsigned)(stream_cost[0]/240), (unsigned)(stream_cost[1]/240), (unsigned)(stream_cost[2]/240), stream_want);
}
// Locking on without a SYNC packet. Its channel is at 3 places in the hop list: valid packets and last hop per place, tries so far;
// after the lock a trial of 32 slots.
static int lossy16;         // share of lost packets lately, 4096 = all
static int place_hits[3], place_hop[3], place_tries, trial, trial_ok;
static void probe_start(int at, int hop) {
    dual.idx_ref = probe_k[at]; probe_at = at; probe_hop = hop; probe_tries = probe_hops = 0; probe_id++; probe = true; watch_n = watch_ok = 0; hop_cur = hop_empty = hop_lone = 0; hop_full = false;
}
// How much longer the transmitter's slot is than ours (two crystals), as a fraction. Learned at any rate, needed where seconds pass between packets.
static int64_t clock_at; static int32_t clock_n;
static void clock_learn(int64_t t, int32_t n, bool locked) {        // t: measured packet time in slot n
    const int64_t want = (int64_t)(n - clock_n) * rp->us, got = t - clock_at; static int code;
    if (!locked || code != rp->code || n <= clock_n || got > 8000000 || got - want > 2000 || want - got > 2000) { clock_at = t; clock_n = n; code = rp->code; return; }
    if (got < 2000000) return;
    const float d = (float)(got - want) / (float)want;
    if (fabsf(d) < 150e-6f) { if (clock_seen >= 0 && fabsf(d - clock_diff) < 4e-6f) { clock_seen++; clock_diff += (d - clock_diff) / 2; } else { clock_seen = 0; clock_diff = d; } }
    clock_at = t; clock_n = n;
}
static void dual_worker(void *arg) {
    (void)arg;
    elrs_lora_cfg_t cfg = {5, 6, 8, false, 0, 0, false};
    if (dual.r250) { cfg.sf = 6; cfg.cr = 8; }
    const float SPS = 1.625f;
    const int target = (int)(100 * SPS);
    elrs_job_t j;
    for (;;) {
        clean_worker_busy = 0;
        while (xQueuePeek(dual_jobs, &j, portMAX_DELAY) != pdTRUE) {}
        clean_worker_busy = 1;
        if (xQueueReceive(dual_jobs, &j, 0) != pdTRUE) continue;
        if (j.buf < 0) break;
        if (j.slow) {                   // arrives when the recording starts: filter along, then take the times and levels core 0 noted
            const int ny = stream_filter(&stream_c[j.buf]);
            if (elrs_mirror && rp->slow != 2) elrs_mirror16(STREAM_Q, ny);
            if (!ny) { int b = 1; if (!j.pipe) xQueueSend(dual_free, &b, portMAX_DELAY); b = j.buf; xQueueSend(dual_free, &b, portMAX_DELAY); continue; }
            j.ny = ny; j.t0 = stream_c[j.buf].t0; j.rssi = stream_c[j.buf].rssi; j.snr_q4 = stream_c[j.buf].snr_q4; j.late = stream_c[j.buf].late; j.latency = 0;
        }
        int64_t tb = esp_timer_get_time(); const int64_t plain0 = clean_plain_time;
        if (dual.r250) { cfg.sf = rp->sf; cfg.cr = rp->cr; }
        const int8_t *iq = j.raw ? j.raw : dual_buf[j.buf];
        elrs_lora_decode_t d[1];
        bool got = false, sfd_only_hit = false; float obs_off = 0;
        uint16_t expect = (uint16_t)((dual.base ^ (unsigned)(j.n_slot & 0xFF)) & 0x3FFF);
        if (j.slow) {
            const slow_fmt_t fmt = {rp->sf, rp->cr, rp->nb}; slow_out_t o; stream_score = 0;
            memset(d, 0, sizeof d);
            int t_fix = rp->tfix + (int)(j.early * SPS), win = j.locked ? rp->wide : j.wide; bool decode = true, flrc_ok = false; flrc_out_t f;
            if (rp->slow == 2) {
                // Packets leaking in from the next channel are less clear (0.47-0.55) than own ones (0.68). Weak ones are too: allow them a quarter of the time.
                const float own = (tb >> 20 & 3) == 3 ? .5f : .62f;
                t_fix -= j.late * 13 / 8;
                if (j.locked || dual.phase) flrc_ok = flrc_decode(STREAM_Q, j.ny, t_fix - win, t_fix + win, &f);
                else {
                    clean_aq[0]++;
                    if (own > .6f) for (int a = 0; (a = flrc_rise(STREAM_Q, j.ny, a)) >= 0 && !flrc_ok; a += 64) flrc_ok = flrc_decode(STREAM_Q, j.ny, a - 24, a + 96, &f) && f.clear > own && f.cost < 400;
                    else for (int a = 0; a < j.ny - FLRC_SPAN && !flrc_ok; a += 540) flrc_ok = flrc_decode(STREAM_Q, j.ny, a, a + 545, &f) && f.clear > own && f.cost < 1500;       // weak: search everything, slow
                    decode = flrc_ok;                                    // the whole packet is there: its checksum decides
                }
                if (flrc_ok && !j.locked && f.clear < own) flrc_ok = false;
                if (flrc_ok) { flrc_seen = f; d[0].t_sfd = (int)(f.t + .5f); }
            } else if (!j.locked && (!dual.phase || j.search)) {
                float sc; const int t = slow_find(STREAM_Q, j.ny, rp->sf, &sc), N = 2 << rp->sf;
                clean_aq[0]++; decode = false;
                if (t >= 0) {
                    sfd_only_hit = true; d[0].t_sfd = t; stream_score = sc;
                    t_fix = t + 9 * N / 4; win = N / 16; decode = t_fix + win + (slow_fixed(rp->sf) + slow_symbols(&fmt)) * N <= j.ny;      // the whole packet is here already
                }
            }
            if (decode) {
                bool full = false;
                if (rp->slow == 2) { memset(&o, 0, sizeof o); if (flrc_ok) { full = true; memcpy(o.p, f.p, 8); o.t_fix = (int)(f.t + .5f); } }
                else full = slow_decode(STREAM_Q, j.ny, &fmt, t_fix, win, &o);
                clean_aq[2]++;
                d[0].t_sfd = o.t_fix - (rp->slow == 2 ? 0 : (9 * (2 << rp->sf)) / 4); d[0].kfix = o.kfix; d[0].nsym = o.nsym;
                if (full && (j.locked || rp->slow == 2 || (o.score > 1.6f * (.69f * rp->sf + .6f) && slow_own(STREAM_Q, o.t_fix, o.t_fix + 8 * (2 << rp->sf), rp->sf, o.score * 1.25f)))) {
                    clean_aq[3]++; stream_score = o.score;
                    // the checksum's start value: the link's key, with the slot number mixed in except in SYNC packets
                    const unsigned type = o.p[0] & 3, x = rp->nb == 13 ? slow_crc16_init(o.p) ^ dual.base16 : (unsigned)elrs_ota4_solve_init(o.p) ^ dual.base;
                    int nonce = type != 2 && x < 256 ? (int)x : -1;
                    if (bind_run) { if (type == 1 && !x) bind_packet(o.p); nonce = -1; }        // never a lock in bind mode
                    if (j.locked || j.cand >= 0) { if (nonce != (j.n_slot & 255)) nonce = -1; }
                    if (rp->nb == 13) got = stream_full(o.p, dual.base16, dual.base, nonce, d[0].payload), memcpy(full_packet, o.p, 13);
                    else { got = type == 2 ? x == 0 && !bind_run : nonce >= 0; memcpy(d[0].payload, o.p, 8); }
                    if (got && !j.locked && type != 2) {
                        // Before the lock. On the SYNC channel: remember slot number and time. Then the hop list has 3 places with this channel;
                        // the main loop tries the channels that follow each of them, and a valid packet there tells the place.
                        portENTER_CRITICAL(&dual.mux);
                        dual.phase = true; dual.fail_run = 0;
                        if (j.cand >= 0) {              // a strong transmitter leaks into wrong channels now and then: ask for two different hops
                            const int hop = j.n_slot >> rp->hop;
                            if (hop != place_hop[j.cand]) { place_hop[j.cand] = hop; place_hits[j.cand]++; }
                            if (place_hits[j.cand] >= 2) {      // count from this packet on: the first one is up to seconds old, and the clocks differ
                                dual.idx_ref = (80 * j.cand + hop - (dual.n_ref >> rp->hop)) % 240; dual.n_ref = j.n_slot; dual.t_ref = j.t0 + (int64_t)(d[0].t_sfd / SPS); dual.nonce_stage = 2; dual.locked = true; dual.lock_t = j.t0; clean_synclocks++; trial = 32; trial_ok = 0; }
                            else got = false;
                        } else { place_tries = 0; memset(place_hits, 0, sizeof place_hits); place_hop[0] = place_hop[1] = place_hop[2] = -1; dual.t_ref = j.t0 + (int64_t)(d[0].t_sfd / SPS); dual.n_ref = nonce; dual.nonce_stage = 1; got = false; }
                        portEXIT_CRITICAL(&dual.mux); sfd_only_hit = false;
                    } else if (got) sfd_only_hit = false;
                    if (rp->slow == 2 && got && j.locked) slow_learn(&f);
                    d[0].have_payload = got;
                }
            }
            // The first packet may have leaked in from the next channel; then none of the 3 places is right. The right one answers whenever it is tried.
            if (!got && !j.locked && j.cand >= 0 && ++place_tries >= (rp->slow == 2 ? 24 : 12) && (j.n_slot >> rp->hop) - (dual.n_ref >> rp->hop) >= 9) dual.fail_run = 1000;
            if (j.locked && trial) {                    // the first 32 slots after the lock
                trial_ok += got;
                if (!--trial && trial_ok < 8) {      // telemetry 1:2 leaves only 16 slots with a packet
                    portENTER_CRITICAL(&dual.mux);
                    combo.rx = (history_t){0}; dual.phase = dual.locked = false; dual.nonce_stage = 0; dual.fail_run = 0; dual.dbg_reset++;
                    portEXIT_CRITICAL(&dual.mux); got = false;
                }
            }
            obs_off = 0.4e6f;
            clean_time(8, (int)(esp_timer_get_time() - tb));
            if (clean_dump > 0 && (j.locked || j.cand >= 0 || (clean_dump >= 100 && sfd_only_hit))) {       // recordings for local analysis only
                char h[160]; const int n = snprintf(h, sizeof h, "TXREC ok=%d slot=%d ny=%d tfix=%d t=%d kfix=%d score=%.1f sf=%d locked=%d rssi=%d early=%d cand=%d ch=%d\n", (int)got, (int)j.n_slot, j.ny, rp->tfix + (int)(j.early * SPS),
                    d[0].t_sfd + (9 * (2 << rp->sf)) / 4, d[0].kfix, (double)stream_score, rp->sf, (int)j.locked, j.rssi, j.early, j.cand, j.ch);
                burst_serial_send(h, n); burst_serial_send((const void *)STREAM_Q, j.ny * 4); clean_dump--;
            }
        } else if (dual.r250 && j.locked && j.ring) {
            /* whole packet in the window: SFD search near the predicted index, all LI parity must pass */
            cfg.search_lo = j.exp_idx - (int)(40 * SPS); cfg.search_hi = j.exp_idx + (int)(40 * SPS);
            int nd = elrs_lora_decode_channel(iq, j.ncap, j.off, &cfg, d, 1, NULL);
            cfg.search_lo = cfg.search_hi = 0;
            if (nd == 1 && d[0].have_payload && d[0].parity_total > 0) {
                dual.par_bits += d[0].parity_total; dual.par_bits_ok += d[0].parity_ok;
                int ini = elrs_ota4_solve_init(d[0].payload);
                bool crc = ini == (int)expect || ((d[0].payload[0] & 3) == 2 && ini >= 0 && (unsigned)(ini >> 8) == dual.crc_hi);
                got = crc && d[0].parity_ok == d[0].parity_total;
                if (got) dual.par_full++;
            }
            obs_off = j.off;
        } else if (dual.r250) {
            if (j.locked) {
                /* narrow window first (the PLL predicts to ~6 us), full window only if that fails */
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
#ifdef ELRS_Q16CH_ADDR
                /* SIMD fork: int16 channel buffer, int16 SIMD FFT search */
                const int16_t *const qch = j.whole ? (const int16_t *)WHOLE_Q : (const int16_t *)ELRS_Q16CH_ADDR;
                int nyc = j.whole ? whole_finish() : j.split ? elrs_lora_stage23_auto((const int16_t *)chbuf[j.buf], j.ny, (int16_t *)ELRS_Q16CH_ADDR, chwork) : 0;
                if (elrs_mirror && j.split && !j.whole) elrs_mirror16((int16_t *)ELRS_Q16CH_ADDR, nyc);
                if (j.split && !j.whole) { int fb = j.buf; xQueueSend(dual_free, &fb, 0); j.buf = -2; }
                clean_ny = nyc;
                if (j.split) clean_disturb(j.whole ? WHOLE_Q : (int16_t *)ELRS_Q16CH_ADDR, nyc);
                if (j.split && combo.active) { chan_new = false; clean_blank(j.whole ? WHOLE_Q : (int16_t *)ELRS_Q16CH_ADDR, nyc);
                    chip_rssi = j.rssi; if (chan_new) { j.rssi = (int16_t)(chan_db - CHAN_ZERO + 63 - (int)gain_code); j.snr_q4 = (chan_db - CHAN_NOISE) * 4; if (j.snr_q4 > 127) j.snr_q4 = 127; } }
                clean_time(8, (int)(esp_timer_get_time()-tb));
                soft_store = j.whole ? (int32_t *)WHOLE_SPEC : rp->sf == 5 && chwork && lossy16 > 640 ? (int32_t *)chwork : NULL; soft_n = 0;     // 500 Hz: only while packets are being lost, it takes time
                const int tfix = R250_TFIX - (clean_exact ? (int)(j.late*SPS) : 0);
                // the next recording needs this core about then: one that cannot finish is not started
                const int64_t late_by = j.t0 + rp->us + (j.whole ? 1000 : (int)j.ncap / 16);
                bool fine = false, skip_old = false, fine_tried = false, fine_plain = false, fine_look0 = false; fine_out_t fo;
                if (j.split && fine_on && combo.active) {
                    fine_setup(rp->sf);
                    // It always gives some bytes and only the CRC tells. So only while ordinary packets keep arriving: noise must not become control data after a lost link.
                    if (fine_track.n >= 40 && tb - clean_plain_time < 100000) {
                        const int keep = fine_flags; fine_tried = true; float turn0 = 0, time0 = -1e9f;
                        fine_mem_t fm = fine_mem; fm.sp = j.whole ? (int16_t *)WHOLE_SPEC : rp->sf < 7 ? (int16_t *)chwork : NULL;       // the older decoder keeps its spectra there later
                        for (int look = 0; look < 3 && !fine; look++) {          // quick; quick in a wide window (the transmitter is up to 40 us late now and then); everything
                            if (look == 1 && combo.rx.denom && !(j.n_slot & (combo.rx.denom - 1))) break;       // the transmitter listens in this slot
                            const bool lost = look == 1 && tfix < -(2 << rp->sf);          // recorded too late for the reference chirps: predicted time, then later ones
                            if (look == 2) { fine_turn = turn0; fine_time = time0; }       // from the look with the same window
                            fine_flags = look == 2 ? (fine_wide > 2 ? keep | 256 : keep) : keep | (lost ? 160 : 32);
                            const int64_t f0 = esp_timer_get_time(); fine_decode(&fm, qch, nyc, rp->sf, rp->cr, 8, lost ? tfix + (int)lrintf(fine_track.dt) : look == 1 && rp->sf == 5 ? tfix + 30 : tfix, (look == 1 || look >= fine_wide) ? (rp->sf == 5 ? 44 : 72) : R250_WIN_NARROW + 2, fine_track.cfo, &fo);
                            if (!look) { turn0 = fine_turn; time0 = fine_time; }
                            uint8_t first[8]; const bool all = look == 2;
                            if (all && rp->sf < 7) { fine_us = (int)(esp_timer_get_time() - f0); fine_rounds++; }        // the whole full decode
                            if (all) { fine_left = (int)(late_by - esp_timer_get_time()); if (fine_left < fine_left_min) fine_left_min = fine_left; }
                            for (int m = 0; m < (lost ? 16 : look == 2 && fine_list ? 8 : 1) && !fine; m++) {
                                const int shift = m < 13 ? -m : m - 12;
                                if (m && lost) fine_words(&fo, rp->sf, 8, shift);
                                else if (m) { if (m == 1) memcpy(first, fo.p, 8); else memcpy(fo.p, first, 8); uint8_t t[8]; fine_try(&fo, 16, m, t); memcpy(fo.p, t, 8); }
                                const int ini = elrs_ota4_solve_init(fo.p);
                                fine = ini == (int)expect || ((fo.p[0] & 3) == 2 && ini >= 0 && (clean_sync14 ? ini == (int)dual.base : (unsigned)(ini >> 8) == dual.crc_hi));
                                // Fits by chance, but is it a signal at all?
                                if (fine && !(all ? rp->sf > 6 || fine_real(&fm, rp->sf, rp->cr, &fo) : fo.clear > FINE_CLEAR_Q)) { fine = false; fine_noise++; }
                                if (fine) { fine_look[look]++; if (!lost && look < 2) { clean_plain_time = tb; fine_plain = true; }
                                    // a full decode counts as ordinary when it is the second within 100 ms: by chance about one in a million
                                    if (look == 2 && !m) { if (tb - fine_full_time < 100000) clean_plain_time = tb; fine_full_time = tb; } fine_look0 = look == 0; if (look == 2 && m) fine_listed++; if (lost) fo.t -= 2 * shift; else if (!look) fine_track.dt += (fo.t - tfix - fine_track.dt) / 32; }
                            }
                            if (lost) fo.slip = 0;
                        }
                        // The learned offset can be one bin wrong, which moves the time by a chip. Then the symbols have less energy: compare on some clean packets.
                        if (fine_look0 && fine_track.trials < 24) {
                            fine_track.e[1] += fo.energy; fine_flags = keep | 32;
                            for (int s = -1; s <= 1; s += 2) { fine_out_t x; fine_decode(&fine_mem, qch, nyc, rp->sf, rp->cr, 8, tfix, R250_WIN_NARROW + 2, fine_track.cfo + s, &x); fine_track.e[1 + s] += x.energy; }
                            if (++fine_track.trials == 24) {
                                const float *const e = fine_track.e; const int s = e[0] > e[1] && e[0] > e[2] ? -1 : e[2] > e[1] ? 1 : 0;
                                memcpy(fine_e, e, sizeof fine_e); fine_moves += s != 0;
                                if (s) { fine_track.cfo += s; fine_track.trials = 0; fo.slip = 0; } memset(fine_track.e, 0, sizeof fine_track.e);
                            }
                        }
                        fine_flags = keep;
                        if (fine) { fine_ok++; fine_bad = 0; if (fine_plain) { fine_track.cfo -= fo.slip / (fine_track.n < 100 ? 16 : 32); if (fine_track.n < 100) fine_track.n++; } } else { fine_miss++; skip_old = (fine_miss & 7) || esp_timer_get_time() + 1000 > late_by; }          // the old one as well would cost the next packet
                    }
                }
                int nd = fine ? 1 : skip_old ? 0 : j.split ? elrs_lora_decode_timed_q16(qch, nyc, j.off, &cfg, tfix, R250_WIN_NARROW, d)
                                 : elrs_lora_decode_timed(iq, j.ncap, j.off, &cfg, R250_TFIX, R250_WIN_NARROW, d, NULL);
#else
                int nyc = j.split ? elrs_lora_stage23((const int16_t *)chbuf[j.buf], j.ny, chwork) : 0;
                if (j.split) { int fb = j.buf; xQueueSend(dual_free, &fb, 0); j.buf = -2; }   /* stage-1 buffer free early */
                int nd = j.split ? elrs_lora_decode_timed_ch(chwork, nyc, j.off, &cfg, R250_TFIX, R250_WIN_NARROW, d)
                                 : elrs_lora_decode_timed(iq, j.ncap, j.off, &cfg, R250_TFIX, R250_WIN_NARROW, d, NULL);
#endif
#else
                int nd = elrs_lora_decode_timed(iq, j.ncap, j.off, &cfg, R250_TFIX, R250_WIN_NARROW, d, NULL);
#endif
#ifdef ELRS_Q16CH_ADDR
                if (fine) { memset(&d[0], 0, sizeof d[0]); memcpy(d[0].payload, fo.p, 8); d[0].have_payload = got = true; d[0].nsym = fo.nsym; d[0].t_sfd = (int)lrintf(fo.t) - (9 * (2 << rp->sf)) / 4; }
                if (skip_old) memset(&d[0], 0, sizeof d[0]);
                for (int pass = 0; pass < 2 && !fine && !skip_old; pass++) {
#else
                for (int pass = 0; pass < 2; pass++) {
#endif
                    if (nd == 1 && !d[0].have_payload && elrs_ota4_fix_tail(d[0].payload, d[0].miss_bits, expect)) {
                        d[0].have_payload = true; dual.tailfix++;
                    }
                    if (nd == 1 && d[0].have_payload) {
                        int ini = elrs_ota4_solve_init(d[0].payload);
                        /* data packets: full 14-bit check with the predicted nonce; SYNC packets use a seed without it */
                        got = ini == (int)expect || ((d[0].payload[0] & 3) == 2 && ini >= 0 && (j.locked && clean_sync14 ? ini == (int)dual.base : (unsigned)(ini >> 8) == dual.crc_hi));
                        if (!got) { clean_shadow(ini, expect, 0); clean_shadow_sync(d[0].payload[0], ini, dual.crc_hi); }
                    } else got = false;
                    if (got) clean_plain_time = tb;
                    /* only while ordinary packets keep arriving, so noise cannot become control data after a lost link */
                    else if (!pass && nd == 1 && clean_fix && tb - clean_plain_time < 100000) {
                        elrs_lora_decode_t f = d[0];
                        clean_fix_tries++;
                        if (soft_store) {
                            clean_soft_tries++;
                            for (int q = 0; q < 4; q++) elrs_list_ref[q] = dual.last_ch[q];
                            elrs_list_ref_ok = dual.last_t && (int64_t)(esp_timer_get_time() - (int64_t)dual.last_t) < 100000;
                            if (elrs_lora_soft_fix(qch, nyc, &cfg, expect, &f)) { d[0] = f; got = true; clean_softs++; clean_plain_time = tb; }
                            else { clean_shadow(elrs_ota4_solve_init(f.payload), expect, 1); f = d[0]; }
                        }
                        if (!got && !soft_store && elrs_lora_weak_fix(&cfg, expect, &f)) { d[0] = f; got = true; clean_fixed++; }
                    }
                    if (got || pass || (j.whole && tb - clean_plain_time < 20000) || (fine_tried && esp_timer_get_time() + 1700 > late_by)) break;
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
#ifdef ELRS_Q16CH_ADDR
                    nd = j.split ? elrs_lora_decode_timed_q16(qch, nyc, j.off, &cfg, tfix, rp->wide, d)       // SF5: 36, more than half a symbol finds the wrong one
#else
                    nd = j.split ? elrs_lora_decode_timed_ch(chwork, nyc, j.off, &cfg, R250_TFIX, rp->wide, d)
#endif
                                 : elrs_lora_retime(j.off, &cfg, R250_TFIX, rp->wide, d);
#else
                    nd = elrs_lora_retime(j.off, &cfg, R250_TFIX, rp->wide, d);
#endif
                    dual.retimes++;
                }
#ifdef ELRS_Q16CH_ADDR
                if (got && !fine && j.split && fine_on && combo.active && clean_plain_time == tb) {       // learn from clean packets only: in noise the offset can end up a whole bin off
                    if (fine_track.n < 40) {
                        const int keep = fine_flags; fine_flags = 4; fine_decode(&fine_mem, qch, nyc, rp->sf, rp->cr, 8, d[0].t_sfd + (9 * (2 << rp->sf)) / 4, 24, fine_track.cfo, &fo); fine_flags = keep;
                        fine_track.cfo += fo.kappa / (fine_track.n < 16 ? fine_track.n + 1 : 32); fine_track.n++;
                    } else if (fine_tried && ++fine_bad > 8) { fine_track = (fine_track_t){0}; fine_bad = 0; }        // the older one keeps winning: learn again
                }
#endif
                obs_off = j.off;
            } else {
                float pwr[16], noise;
                elrs_lora_band_power(iq, j.ncap, dual_offs, dual_nch, pwr, &noise);
                clean_aq[0]++; if (dual.phase) clean_aq[1]++;
                // Strongest first: a strong packet leaks into other channels, can be decoded there too, and would then give a wrong place in the hop list
                bool peak[16];
                for (int c = 0; c < dual_nch; c++) peak[c] = pwr[c] >= 4 * noise && (c == 0 || pwr[c - 1] <= pwr[c]) && (c + 1 == dual_nch || pwr[c + 1] <= pwr[c]);
                for (int q = 0; q < dual_nch && !got && !sfd_only_hit; q++) {
                    int c = -1; for (int i = 0; i < dual_nch; i++) if (peak[i] && (c < 0 || pwr[i] > pwr[c])) c = i;
                    if (c < 0) break;
                    peak[c] = false;
                    if (dual.phase) {
                        int nd = elrs_lora_decode_timed(iq, j.ncap, dual_offs[c], &cfg, R250_TFIX, rp->wide, d, NULL);
                        got = nd == 1 && d[0].have_payload;
                        clean_aq[2]++; if (nd == 1) clean_aq[3]++; if (got) clean_aq[4]++;
                    } else {
                        cfg.sfd_only = true; cfg.search_lo = cfg.search_hi = 0;
                        int nd = elrs_lora_decode_channel(iq, j.ncap, dual_offs[c], &cfg, d, 1, NULL);
                        cfg.sfd_only = false;
                        sfd_only_hit = nd == 1;
                    }
                    obs_off = dual_offs[c];
                }
            }
        } else if (j.locked) {
            cfg.search_lo = target - (int)(40 * SPS); cfg.search_hi = target + (int)(40 * SPS);
            int nd = elrs_lora_decode_channel(iq, j.ncap, j.off, &cfg, d, 1, NULL);
            got = nd == 1 && d[0].have_payload && d[0].parity_ok == d[0].parity_total && d[0].parity_total > 0;
            obs_off = j.off;
        } else {
            if (dual.phase) { cfg.search_lo = target - (int)(40 * SPS); cfg.search_hi = target + (int)(40 * SPS); }
            else cfg.search_lo = cfg.search_hi = 0;
            float pwr[16], noise;
            elrs_lora_band_power(iq, j.ncap, dual_offs, dual_nch, pwr, &noise);
            for (int c = 0; c < dual_nch && !got; c++) {
                if (pwr[c] < 4 * noise) continue;   /* ~6 dB: the demodulator works to ~0 dB SNR */
                if ((c > 0 && pwr[c - 1] > pwr[c]) || (c + 1 < dual_nch && pwr[c + 1] > pwr[c])) continue;
                int nd = elrs_lora_decode_channel(iq, j.ncap, dual_offs[c], &cfg, d, 1, NULL);
                got = nd == 1 && d[0].have_payload && d[0].parity_ok == d[0].parity_total && d[0].parity_total > 0;
                obs_off = dual_offs[c];
            }
        }
        if (sfd_only_hit) {           /* 250 Hz: timing only, nonce comes from the next timed decode */
            portENTER_CRITICAL(&dual.mux);
            dual.phase = true; dual.t_ref = j.t0 + (int64_t)(d[0].t_sfd / SPS); dual.n_ref = 0;
            dual.nonce_stage = 0; dual.fail_run = 0; dual.sfd_hits++;
            portEXIT_CRITICAL(&dual.mux);
        }
        if (j.locked) clean_time(7, (int)(esp_timer_get_time()-tb));
        if (got) dual.dbg_got++;
        int init = got ? elrs_ota4_solve_init(d[0].payload) : -1;
        if (got && (init < 0 || (unsigned)(init >> 8) != dual.crc_hi)) got = false;
        if (got) dual.dbg_crc++;
        bool good = false;
        if (j.held) {
            if (got && (d[0].payload[0] & 3) == 2 && d[0].payload[2] != (uint8_t)j.n_slot) got = false;
            hold_result(got, j.n_slot, j.t0 + (int64_t)(d[0].t_sfd / SPS));
            if (!dual.locked) clean_plain_time = plain0;            // a single one proves nothing
        } else if (!got) {
            if (j.locked) { dual.misses++; clean_send(0,&j,&d[0]); }
            if (j.locked && !j.slow) {
                const int denom = combo.rx.denom;
                if (j.late > 20) lost.begun++;
                if (denom && !(j.n_slot & (denom - 1))) lost.tlm++;
                else { if (lost_level * 4 < lost_usual) lost.quiet++; else if (j.whole) lost.whole++; else lost.half++;
                    lost_mark(j.n_slot, combo_channel(j.n_slot, dual.n_ref, dual.idx_ref)); }
            }
            if (dual.r250 && !sfd_only_hit && dual.phase) {
                /* lost: re-acquire after a run of failures (unlocked) or 1 s of failures (locked) */
                if (++dual.fail_run > (dual.locked ? 250u : (rp->slow == 1 && !dual.nonce_stage ? 82u << rp->hop : rp->slow ? 13u << rp->hop : (unsigned)clean_acq_fails))) {
                    portENTER_CRITICAL(&dual.mux); hold_keep();
                    combo.rx = (history_t){0}; dual.phase = false; dual.locked = false; dual.nonce_stage = 0; dual.fail_run = 0; dual.dbg_reset++;
                    portEXIT_CRITICAL(&dual.mux);
                }
            }
        } else {
            const unsigned fails = dual.fail_run; dual.fail_run = 0;
            int64_t t_sfd = j.t0 + (int64_t)(d[0].t_sfd / SPS);
            int type = d[0].payload[0] & 3;
            uint8_t n_dec = (type == 2) ? d[0].payload[2] : (uint8_t)((init & 0xFF) ^ dual.u5);
            portENTER_CRITICAL(&dual.mux);
            if (!dual.phase) {
                dual.phase = true; dual.t_ref = t_sfd; dual.n_ref = n_dec;
                for (int i = 0; i < 240; i++) dual.cand[i] = 1;
            }
            int32_t est = dual.n_ref + elrs_slots(t_sfd - dual.t_ref, (int64_t)P);
            int32_t dlt = (int32_t)((uint8_t)(n_dec - (uint8_t)est));
            if (dlt > 128) dlt -= 256;
            bool ok = true;
            if (dual.r250 && dual.nonce_stage < 2) {
                /* the CRC init check is only 6 bits before the nonce is known: confirm the nonce with a
                   second decode whose nonce matches the timing prediction exactly */
                if (clean_synclock && type == 2 && init == (int)dual.base) {   /* full-seed SYNC: nonce and hop index are in it */
                    dual.n_ref = n_dec; dual.t_ref = t_sfd; dual.nonce_stage = 2; clean_synclocks++;
                    for (int i = 0; i < 240; i++) dual.cand[i] = 1;
                } else if (dual.nonce_stage == 1 && dlt == 0) {
                    dual.nonce_stage = 2;
                    for (int i = 0; i < 240; i++) dual.cand[i] = 1;
                } else {
                    dual.n_ref = n_dec; dual.t_ref = t_sfd;
                    dual.nonce_stage = 1; ok = false;
                }
                est = dual.n_ref + elrs_slots(t_sfd - dual.t_ref, (int64_t)P);
                dlt = (int32_t)((uint8_t)(n_dec - (uint8_t)est)); if (dlt > 128) dlt -= 256;
            } else if (dual.r250 && !j.locked && dlt != 0) ok = false;
            int32_t n_abs = est + dlt;
            if (j.locked && n_abs != j.n_slot) { dual.nonce_err++; ok = false; }
            if (ok && !dual.locked) {
                dual.acq_pkts++;
                if (type == 2) {
                    int K = ((d[0].payload[1] - ((n_abs >> rp->hop) - (dual.n_ref >> rp->hop))) % 240 + 240) % 240;
                    for (int i = 0; i < 240; i++) dual.cand[i] = (i == K);
                } else {
                    for (int K = 0; K < 240; K++) {
                        if (!dual.cand[K]) continue;
                        int idx = ((K + (n_abs >> rp->hop) - (dual.n_ref >> rp->hop)) % 240 + 240) % 240;
                        float po;
                        if (!fhss_offset(fhss_seq[idx], &po) || fabsf(po - obs_off) > 0.6e6f) dual.cand[K] = 0;
                    }
                }
                int nc = 0, K1 = -1; const bool fast = combo.active && dual.r250 && !rp->slow;
                for (int i = 0; i < 240; i++) if (dual.cand[i]) { if (nc < 3) probe_k[nc] = i; nc++; K1 = i; }
                if (nc == 0) { dual.phase = false; ok = false; dual.dbg_reset++; }
                else if (fast && nc <= 3) { probe_n = nc; good_run = 0; good_from = n_abs; probe_start(0, n_abs >> rp->hop); dual.locked = true; dual.lock_t = t_sfd; probe_stat[0]++; }
                else if (nc == 1) { dual.locked = true; dual.idx_ref = K1; dual.lock_t = t_sfd; trial = 0; }
            }
            good = ok;
            if (!ok && j.locked) dual.fail_run = fails + 1;          // a valid packet with the wrong slot number is no proof of the lock
            if (ok) {
                if (j.locked && !rp->slow && clock_seen > 0 && n_abs - ref_n > 25) dual.t_ref += hold_drift(n_abs - ref_n);       // after a gap: what the clocks have moved apart
                int64_t pred = dual.t_ref + ((int64_t)(n_abs - dual.n_ref) * (int64_t)P);
                if (j.locked) {
                    int64_t e = t_sfd - pred; if (e < 0) e = -e;
                    if (!j.slow) { const int b = (int)(t_sfd - pred + 20) >> 3; lost.late[b < 0 ? 0 : b > 9 ? 9 : b]++; lost.good++; lost_usual += (lost_level - lost_usual) / 16; }
                    dual.res_abs += (uint64_t)e; dual.res_n++; if (e > dual.res_max) dual.res_max = e;
                }
                // 250 and 500 Hz: a packet can be up to 40 us late, never early. It must not move the prediction for the next ones far.
                int64_t dev = t_sfd - pred;
                if (!rp->slow && j.locked && !probe && t_sfd - dual.last_t < 100000) dev = dev > 6 ? 6 : dev < -6 ? -6 : dev;
                dual.t_ref += dev / 2; ref_n = n_abs;
                if (dual.locked && !j.locked && type == 2 && combo.active) {       // the SYNC packet that gave the lock: it also names the telemetry ratio
                    combo.rx = (history_t){0}; combo_record(d[0].payload,n_abs,t_sfd,d[0].payload[1],j.rssi,j.snr_q4,0,true); }
                // After a silence noise can fit the checksum by chance. So the first packet is only noted; the second within the same time brings the link
                // back. A SYNC packet with our full key, slot number and UID byte is proof by itself.
                const int64_t quiet = 8 * rp->us > 100000 ? 8 * rp->us : 100000;
                const bool sure = type == 2 && init == (int)dual.base && d[0].payload[2] == (uint8_t)n_abs && d[0].payload[5] == (uint8_t)combo.u4;
                const bool proven = !combo.active || !dual.locked || !j.locked || sure || t_sfd - proof_t < quiet || t_sfd - proof_first < quiet;
                if (dual.locked) { if (proven) proof_t = t_sfd; else { proof_first = t_sfd; proof_held++; good = false; dual.fail_run = fails + 1; } }
                if (dual.locked && j.locked && proven) {
                    clock_learn(rp->slow ? t_sfd : dual.t_ref + (int64_t)(n_abs - dual.n_ref) * rp->us, n_abs, true); good_run++;      // 250 and 500 Hz: the smoothed time
                    dual.valid++; if (dual.valid%8==0) clean_send(1,&j,&d[0]);
                    if (type == 2) { clean_sync_ok++; if (init == (int)dual.base) clean_sync_full++; }
                    if (combo.active) {
                        int expected_index = (dual.idx_ref + (n_abs >> rp->hop) - (dual.n_ref >> rp->hop)) % 240;
                        // A SYNC packet with our full key and slot number names the place in the hop list. It overrules ours.
                        if (type == 2 && init == (int)dual.base && d[0].payload[5] == (uint8_t)combo.u4 && d[0].payload[1] < 240 && d[0].payload[1] != expected_index) {
                            dual.idx_ref = ((dual.idx_ref + d[0].payload[1] - expected_index) % 240 + 240) % 240; expected_index = d[0].payload[1];
                            probe = false; probe_id++; watch_n = watch_ok = 0; hop_lone = 0; watch_sync = combo.rx.match_count; places_fixed++;
                        }
                        combo_record(d[0].payload,n_abs,t_sfd,expected_index,
                                     j.rssi,j.snr_q4,j.latency,!d[0].miss_bits);
                    }
                    if ((d[0].payload[0] & 3) == 0) {
                        uint16_t ch[4]; elrs_ota4_channels(d[0].payload, ch);
                        for (int q = 0; q < 4; q++) dual.last_ch[q] = ch[q];
                        dual.last_sw = d[0].payload[6];
                        if (combo.active && combo.rx.matched && model_ok(combo.rx.model) && out_values(d[0].payload, n_abs, combo.rx.hybrid, rp->nb == 13)) ser_packets++;
                    }
                    if (dual.last_t) {
                        uint64_t g = t_sfd - dual.last_t; dual.gap_sum += g; dual.ngap++;
                        if (g > dual.gap_max) dual.gap_max = g;
                        unsigned hb = (unsigned)(g / 10000); dual.hist[hb > 25 ? 25 : hb]++;
                    }
                    dual.last_t = t_sfd;
                }
            }
            portEXIT_CRITICAL(&dual.mux);
            if (combo.active && good && j.locked) ser_packet(j.rssi, j.snr_q4);
        }
        if (j.locked && !j.held) lossy16 += ((good ? 0 : 4096) - lossy16) / 16;
        if (combo.active && j.locked && !j.slow && dual.locked && j.cand == probe_id) {
            bool drop = false; const int hop = j.n_slot >> rp->hop;
            portENTER_CRITICAL(&dual.mux);
            if (probe) {
                if (hop > probe_hop) {
                    probe_tries++; if (good) { probe_hops++; probe_hop = hop; }          // one packet per hop counts
                    if (probe_hops >= 3) { probe = false; probe_stat[1]++; watch_sync = combo.rx.match_count; }
                    else if (probe_tries >= 32 || (probe_tries >= 16 && !probe_hops)) {
                        if (probe_at + 1 < probe_n) { probe_start(probe_at + 1, hop); dual.fail_run = 0; probe_stat[2]++; } else { drop = true; probe_stat[3]++; }
                    }
                }
            } else {                    // a wrong place gives a few packets by chance: hardly any for 2048 slots and no SYNC packet: start again
                watch_ok += good;
                // On a wrong place whole hops arrive now and then, where the channels agree or are neighbours, with nothing around them. Two such lone
                // hops without normal reception between them: start again. A weak signal gives single packets, a fading one several hops in a row.
                if (hop != hop_last) {
                    if (hop_cur) { if (hop_empty < 3) hop_lone = 0; hop_full = hop_cur >= 3 && hop_empty >= 3; hop_empty = 0; }
                    else if (++hop_empty == 3 && hop_full) { hop_full = false; if (++hop_lone >= 2) { drop = true; pattern_drops++; } }
                    hop_last = hop; hop_cur = 0;
                }
                hop_cur += good;
                if (++watch_n >= 2048) { drop |= watch_ok < 300 && combo.rx.match_count == watch_sync; watch_n = watch_ok = 0; watch_sync = combo.rx.match_count; }
            }
            if (drop) { combo.rx = (history_t){0}; dual.phase = dual.locked = false; dual.nonce_stage = 0; dual.fail_run = 0; dual.dbg_reset++; probe = false; }
            portEXIT_CRITICAL(&dual.mux);
        }
        dual.busy_us += esp_timer_get_time() - tb;
#if CONFIG_FREERTOS_NUMBER_OF_CORES < 2
        if ((dual.done_jobs & 7) == 7) vTaskDelay(1);   /* let IDLE feed the task watchdog */
#endif
        dual.done_jobs++;
        if (j.whole || (j.slow && !j.pipe)) { int b = 1; xQueueSend(dual_free, &b, portMAX_DELAY); }
        if (j.buf >= 0) { int b = j.buf; xQueueSend(dual_free, &b, portMAX_DELAY); }
    }
    vTaskDelete(NULL);
}

/* autorun: standalone receiver started at boot. Stops when a byte arrives on the UART (bench tools take
   over); if no lock within 60 s of start it restarts into Wi-Fi setup, like an ELRS receiver. */
#include "driver/uart.h"
#ifndef ELRS_SERIAL_PENDING   /* default: UART0 driver (classic ESP32) */
static inline bool elrs_uart_pending(void) { size_t n = 0; uart_get_buffered_data_len(UART_NUM_0, &n); return n > 0; }
#define ELRS_SERIAL_PENDING() elrs_uart_pending()
#endif
#define ELRS_AUTO_SETUP_US 60000000LL
static void elrs_dual_run(unsigned count, unsigned uid, unsigned rate, bool autorun);
static bool elrs_req_hop, elrs_req_ring;
/* Packet-rate cap (0 = as fast as possible): the receiver skips slots to stay at or below it, leaving CPU on both
   cores for other work (e.g. a vehicle control loop). Stored in NVS ("elrs"/"cap"); serial: ELRSCAP <pps> / ELRSCAP? */
static unsigned elrs_cap_pps;
static void elrs_cap_load(void) {
    nvs_handle_t h; uint16_t v = 0;
    if (nvs_open("elrs", NVS_READONLY, &h) == ESP_OK) { nvs_get_u16(h, "cap", &v); nvs_close(h); }
    elrs_cap_pps = v;
}
static bool elrs_cap_command(const char *line) {
    unsigned v;
    if (!strcmp(line, "ELRSCAP?")) { elrs_cap_load(); ELRS_REPLY("ELRSCAP %u\n", elrs_cap_pps); return true; }
    if (sscanf(line, "ELRSCAP %u", &v) == 1 && v <= 250) {
        nvs_handle_t h;
        if (nvs_open("elrs", NVS_READWRITE, &h) == ESP_OK) { nvs_set_u16(h, "cap", (uint16_t)v); nvs_commit(h); nvs_close(h); }
        elrs_cap_pps = v; ELRS_REPLY("OK cap=%u pps (0 = unlimited)\n", v); return true;
    }
    return false;
}
#ifdef ELRS_TUNE_FAST
static unsigned elrs_tuned_mhz;
#endif
static bool elrs_dual_command(const char *line) {
    unsigned count, uid, rate = 500; char us[16], mode[8] = "";
    if (elrs_cap_command(line)) return true;
    if (strncmp(line, "ELRSD ", 6) || sscanf(line, "ELRSD %u %15s %u %7s", &count, us, &rate, mode) < 2) return false;
    elrs_req_hop = !strcmp(mode, "hop") || !strcmp(mode, "ring");
    elrs_req_ring = !strcmp(mode, "ring");
    if (!strcmp(us, "nvs")) {
        uint8_t u[6];
        if (!elrs_uid_load(u)) { ELRS_REPLY("ERR no binding stored (BIND <phrase> or Wi-Fi SETUP)\n"); return true; }
        uid = ((unsigned)u[2] << 24) | ((unsigned)u[3] << 16) | ((unsigned)u[4] << 8) | u[5];
    } else if (sscanf(us, "%x", &uid) != 1) return false;
    elrs_dual_run(count, uid, rate, false);
    return true;
}
static void elrs_dual_run(unsigned count, unsigned uid, unsigned rate, bool autorun) {
    uint8_t u2 = uid >> 24, u3 = uid >> 16, u4 = uid >> 8, u5 = uid;
    fhss_build(((uint32_t)u2 << 24) | ((uint32_t)u3 << 16) | ((uint32_t)u4 << 8) | (uint8_t)(u5 ^ 4));
    memset((void *)&dual, 0, sizeof dual);
    portMUX_INITIALIZE(&dual.mux);
    elrs_mirror = !bind_run && !(u5 & 1); if (combo.active) prep_chirps();
    dual.u5 = u5; dual.crc_hi = ((((unsigned)u4 << 8) | u5) ^ 0x0400u) >> 8 & 0x3F;
    dual.base = ((((unsigned)u4 << 8) | u5) ^ 0x0400u) & 0x3FFF;
    dual.base16 = (((unsigned)u4 << 8) | u5) ^ 0x0400u;
    dual.sync = (uint32_t)uid ^ 4u; flrc_init(dual.sync);
    dual.r250 = rate == 250;
#ifdef ELRS_TUNE_FAST
    dual.hop = elrs_req_hop && dual.r250; elrs_tuned_mhz = frequency_mhz;
#ifdef ELRS_RING
    dual.ring = elrs_req_ring && dual.hop;
#else
    if (elrs_req_ring) ELRS_REPLY("NOTE ring mode needs the PSRAM ring build; running burst\n");
#endif
#else
    if (elrs_req_hop) ELRS_REPLY("NOTE hop mode needs ELRS_TUNE_FAST on this target; running fixed\n");
#endif
    elrs_req_hop = false; elrs_req_ring = false;
    dual_nch = 0;
    for (int i = 0; i < 80 && dual_nch < 16; i++) {
        float d = 2400.4f + i - (float)frequency_mhz;
        if (d > -7.45f && d < 7.45f) dual_offs[dual_nch++] = d * 1e6f;
    }
    elrs_lora_now_us = elrs_now;
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
    const bool split_mode = dual.r250 && !dual.ring;
    elrs_lora_core_id = elrs_core_id;
#else
    const bool split_mode = false;
#endif
    if (split_mode) {
        /* two channelised buffers instead of raw copies: core 0 filters, core 1 searches */
#ifdef ELRS_CHBUFS_ADDR
        /* stage-1 buffers in one SRAM block, core 1's channel buffer in another */
        chbuf[0] = (void *)ELRS_CHBUFS_ADDR; chbuf[1] = (void *)(ELRS_CHBUFS_ADDR + 0x5000u); chbuf_heap = false;
        chwork = (void *)ELRS_CHBUF2_ADDR; chwork_heap = false;
#else
#ifdef ELRS_PSRAM_BUFS
        const uint32_t caps_ch = MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT;
#else
        const uint32_t caps_ch = MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL;
#endif
        if (dual_buf_heap) { heap_caps_free(dual_buf[0]); if (dual_hi) heap_caps_free(dual_hi); dual_buf[0] = dual_hi = NULL; dual_buf_heap = false; }
        chbuf[0] = heap_caps_malloc(ELRS_S1_BYTES, caps_ch);
        chbuf[1] = heap_caps_malloc(ELRS_S1_BYTES, caps_ch);
        chwork = heap_caps_malloc(elrs_lora_ch_bytes(), caps_ch);
        chbuf_heap = chwork_heap = true;
        if (!chbuf[0] || !chbuf[1] || !chwork) {
            if (chwork) heap_caps_free(chwork);
            chwork = NULL; chwork_heap = false;
            ELRS_REPLY("ERR nomem chbuf free=%u\n", (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT));
            if (chbuf[0]) heap_caps_free(chbuf[0]);
            if (chbuf[1]) heap_caps_free(chbuf[1]);
            chbuf[0] = chbuf[1] = NULL; chbuf_heap = false;
            return;
        }
#endif
    }
#ifdef ELRS_PSRAM_BUFS
    if (!split_mode && !dual_buf[0]) {
        dual_buf[0] = heap_caps_malloc(2 * ELRS_JOB_SAMPLES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        dual_buf[1] = heap_caps_malloc(2 * ELRS_JOB_SAMPLES, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT);
        dual_split = ELRS_JOB_SAMPLES;
    }
#endif
#ifdef ELRS_WORKBUF
    if (!split_mode && !dual_buf[0]) { dual_buf[0] = (int8_t *)ELRS_WORKBUF; dual_split = 16380; }   /* platform SRAM bank */
#ifdef ELRS_WORKBUF2
    dual_buf[1] = (int8_t *)ELRS_WORKBUF2;   /* second buffer: capture the next slot while the last one decodes */
#endif
#endif
    if (!split_mode && !dual_buf[0]) {
        dual_buf_heap = true;
        /* one heap buffer for the worker; the reserved capture bank is the other half of the pipeline */
        /* largest block may be < 32760 bytes: second piece holds the tail, the decoder reads across */
        unsigned big = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL) & ~3u;
        unsigned lo = big >= 2 * 16380 ? 2 * 16380 : big;
        dual_buf[0] = heap_caps_malloc(lo, MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL);
        dual_split = lo / 2;
        if (dual_buf[0] && dual_split < 16380) {
            dual_hi = heap_caps_malloc(2 * (16380 - dual_split), MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL);
            if (!dual_hi) { heap_caps_free(dual_buf[0]); dual_buf[0] = NULL; }
        }
        if (!dual_buf[0]) {
            ELRS_REPLY("ERR nomem largest=%u free=%u\n", (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT | MALLOC_CAP_INTERNAL),
                  (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT));
            return;
        }
    }
    if (!dual_jobs) { dual_jobs = xQueueCreate(2, sizeof(elrs_job_t)); dual_free = xQueueCreate(2, sizeof(int)); }
    const int nbuf = split_mode ? 2 : (dual_buf[1] && dual_split >= 16380) ? 2 : 1;
#if CONFIG_FREERTOS_NUMBER_OF_CORES < 2
    ELRS_REPLY("NOTE single-core FreeRTOS build: worker runs on core 0\n");
#endif
    elrs_lora_set_split(!split_mode && dual_split < 16380 ? dual_hi : NULL, (int)dual_split);
    ELRS_REPLY("NOTE pipeline=%s buffers=%d\n", split_mode ? "split(core0 DDC, core1 search)" : "raw", split_mode ? 2 : 0);
    xQueueReset(dual_jobs); xQueueReset(dual_free);
    for (int b0 = 0; b0 < nbuf; b0++) xQueueSend(dual_free, &b0, 0);
    ELRS_REPLY("NOTE buffers=%d\n", nbuf);
    TaskHandle_t worker;
#ifdef ELRS_STAGE1_SIMD
    fast_init();
    if (split_mode && chbuf[0] && chwork && elrs_vec_s23_permille < 0) elrs_vec_stage23_check((int16_t *)chbuf[0], (int16_t *)ELRS_Q16CH_ADDR, chwork);
#endif
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
    xTaskCreatePinnedToCore(dual_worker, "elrs_dec", 6144, NULL, 5, &worker, 1);
#else
    /* single core: the capture loop must not be preempted while it waits for a slot, so it runs above
       the decoder; the decoder runs whenever the capture loop blocks on the buffer queue */
    UBaseType_t main_prio = uxTaskPriorityGet(NULL);
    vTaskPrioritySet(NULL, 4);
    xTaskCreatePinnedToCore(dual_worker, "elrs_dec", 6144, NULL, 3, &worker, 0);
#endif
    const float SPS = 1.625f;
    const int target = (int)(100 * SPS);
    int64_t rate_t = esp_timer_get_time(); bool after_reply = false, claimed = false;
#define NLOCK ((unsigned)rp->ncap)
    dual.start = esp_timer_get_time();
    nap_rate = rp->us < 4000;
    uint64_t w_wait = 0, w_acq = 0; unsigned caps = 0;
    int32_t last_slot = -1000000;
    int64_t next_status = dual.start + 1000000; unsigned last_valid = 0;
    elrs_cap_load();
    const int64_t cap_us = elrs_cap_pps ? (int64_t)(1000000u / elrs_cap_pps) - (int64_t)(P / 2) : 0;   /* half-slot tolerance */
    int64_t last_cap_t = 0;
    if (elrs_cap_pps) ELRS_REPLY("NOTE rate cap %u pps\n", elrs_cap_pps);
    for (unsigned k = 0; k < count; k++) {
        int b = 0;
        int64_t tw0 = esp_timer_get_time(); bool before_reply = false, held = false, half = false;
        if (claimed) { claimed = false; hold.busy = false; }        // that recording did not happen
        if (combo.active && ELRS_SERIAL_PENDING()) { lost_why = LOST_SERIAL; clean_poll(); }
        if (bind_run) bind_poll();
        if (combo.active && (tw0 >= combo.deadline || clean_quit)) break;
        if (combo.active) {
            const int64_t visits = 4LL * (80 << rp->hop) * rp->us, rate_dwell = visits > 5000000 ? visits : 5000000;      // the SYNC channel comes at least four times
            static unsigned seen;               // packets decoded while searching: this is the right rate, stay
            if ((dual.locked && !probe) || dual.acq_pkts != seen) {
                rate_t = tw0; seen = dual.acq_pkts;
                if (dual.locked && combo.rx.match_count && rp != rate_last) rate_store();
            }
            int jump = 0;                       // announced by the transmitter, and the old rate has gone quiet
            if (!rate_force && rate_next && (!dual.locked || dual.fail_run >= 12)) {
                for (unsigned i = 0; i < sizeof elrs_rates / sizeof *elrs_rates; i++) if (elrs_rates[i].code == rate_next) jump = rate_next;
                rate_next = 0;
            }
            if (jump || (rate_force ? rp->code != rate_force || rate_again : !dual.locked && tw0 - rate_t > rate_dwell)) {      // nothing found: next rate
                int tk[2]; for (int q = 0; q < nbuf; q++) xQueueReceive(dual_free, &tk[q], portMAX_DELAY);
                while (clean_worker_busy || uxQueueMessagesWaiting(dual_jobs)) vTaskDelay(1);        // the last packet of the old rate may still be in the decoder
                rate_again = false; probe = false; fine_sf = 0; hold.on = false;
                // Searching: after every other rate the last good one again, because the transmitter is most likely still there.
                static const elrs_rate_t *scan;
                if (!jump && !rate_force && rate_last && rp != rate_last) { scan = rp; rp = rate_last; }
                else { if (!jump && !rate_force && scan) rp = scan;
                    do rp = rp == elrs_rates + sizeof elrs_rates / sizeof *elrs_rates - 1 ? elrs_rates : rp + 1; while ((jump && rp->code != jump) || (rate_force && rp->code != rate_force));
                    if (!jump && !rate_force && rp == rate_last) rp = rp == elrs_rates + sizeof elrs_rates / sizeof *elrs_rates - 1 ? elrs_rates : rp + 1; }
                portENTER_CRITICAL(&dual.mux);
                combo.rx = (history_t){0}; dual.phase = dual.locked = false; dual.nonce_stage = 0; dual.fail_run = 0;
                combo.inhibited = false;        // the last SYNC of the old rate already names the new one, and blocks replies
                portEXIT_CRITICAL(&dual.mux);
                combo.data_wait = false; combo.data_state = 0; combo.data_cooldown = 0; combo.last_ack_time = 0; combo.started = tw0;
                if (rp->slow) { slow_sf = 0; if (rp->slow == 2) flrc_init(dual.sync); } else prep_chirps();      // they share memory
                for (int q = 0; q < nbuf; q++) xQueueSend(dual_free, &tk[q], 0);
                last_slot = -1000000; clean_last_whole = 0; rate_t = tw0; nap_rate = rp->us < 4000;
            }
        }
        if (autorun) {
            if (ELRS_SERIAL_PENDING()) { ELRS_REPLY("AUTO stopped: serial input\n"); break; }
            if (!dual.lock_t && tw0 - dual.start > ELRS_AUTO_SETUP_US) {
                ELRS_REPLY("AUTO no link for 60 s: restarting into Wi-Fi setup\n");
                elrs_set_setup_flag(1); vTaskDelay(20); esp_restart();
            }
            if (tw0 >= next_status) {
                next_status += 1000000;
                ELRS_REPLY("$ELRS %s pps=%u ch=%u,%u,%u,%u sw=%02x\n", dual.locked ? "LOCK" : "SEARCH", dual.valid - last_valid,
                      dual.last_ch[0], dual.last_ch[1], dual.last_ch[2], dual.last_ch[3], dual.last_sw);
                last_valid = dual.valid;
            }
        }
        elrs_job_t j = {.ncap = dual.r250 ? 16380 : 13600};
#ifdef ELRS_RING
        if (dual.ring && dual.locked) {
            /* the ring capture writes straight into the job buffer: take a free one first, then plan the slot */
            xQueueReceive(dual_free, &b, portMAX_DELAY);
            portENTER_CRITICAL(&dual.mux);
            bool lk = dual.locked; int64_t tr = dual.t_ref; int32_t nr = dual.n_ref; int ir = dual.idx_ref;
            portEXIT_CRITICAL(&dual.mux);
            if (lk) {
                int64_t now = esp_timer_get_time();
                int32_t n = nr + (int32_t)((now + 600 - tr) / (int64_t)P) + 1;
                if (n <= last_slot && last_slot - n < 8) n = last_slot + 1;
                int idx = ((ir + (n >> rp->hop) - (nr >> rp->hop)) % 240 + 240) % 240;
                unsigned tune = 2398u + fhss_seq[idx];
                ELRS_TUNE_FAST(tune); elrs_tuned_mhz = tune;
                int64_t t_pred = tr + ((int64_t)(n - nr) * (int64_t)P);          /* predicted SFD start */
                int64_t t_go = t_pred - ELRS_RING_LEAD_US;
                if (t_go - esp_timer_get_time() > 50000) { xQueueSend(dual_free, &b, 0); vTaskDelay(1); continue; }
                elrs_wait_until(t_go);
                w_wait += esp_timer_get_time() - tw0;
                int64_t tc = esp_timer_get_time(), ts; unsigned nn;
                bool ok = elrs_ring_capture(dual_buf[b], ELRS_JOB_SAMPLES, &nn, &ts);
                w_acq += esp_timer_get_time() - tc;
                if (!ok) { dual.ring_fail++; xQueueSend(dual_free, &b, 0); continue; }
                dual.ring_caps++; caps++; last_slot = n;
                j.buf = b; j.t0 = ts; j.n_slot = n; j.off = 2.4e6f; j.ncap = nn; j.locked = true; j.ring = true;
                j.exp_idx = (int)((t_pred - ts) * SPS);
                xQueueSend(dual_jobs, &j, portMAX_DELAY);
                if ((k & 31) == 31) vTaskDelay(1);
                continue;
            }
            xQueueSend(dual_free, &b, 0);   /* lost lock meanwhile: fall back to the burst path */
        }
#endif
        portENTER_CRITICAL(&dual.mux);
        bool phase = dual.phase, locked = dual.locked; const uint8_t pid = probe_id;
        int64_t t_ref = dual.t_ref; int32_t n_ref = dual.n_ref; int idx_ref = dual.idx_ref; const int32_t seen_n = ref_n;
        portEXIT_CRITICAL(&dual.mux);
        if (combo.active && !rp->slow && split_mode) {
            int shift;
            if (locked) { const int32_t gap = n_ref + (int32_t)((tw0 - t_ref) / rp->us) - seen_n; if (gap > 25 && clock_seen > 0) t_ref += hold_drift(gap); }
            else if (hold_turn(tw0, &shift) == 0) {
                held = claimed = hold.busy = phase = locked = true; n_ref = hold.n_ref; idx_ref = hold.idx;
                t_ref = hold.t_ref + hold_drift((int32_t)((tw0 - hold.t_last) / rp->us)) + shift;
            }
        }
        if (combo.active && locked && !held && combo_slot(t_ref, n_ref, idx_ref)) { elrs_tuned_mhz = 0; lost_why = LOST_REPLY; continue; }
        if (rp->slow) {
            // Slow and full-resolution LoRa rates and FLRC: whole packets. Without a lock: stay on the SYNC channel until a valid packet gives
            // the slot number, then try the three possible places in the hop list.
            int64_t now = esp_timer_get_time(), t_start = now; clean_t_plan = now; int32_t n = 0; int ch = 40;
            const int N = 2 << rp->sf; int want = rp->slow == 2 ? rp->us * 13 / 8 + 650 : rp->sf < 7 ? 5200 : rp->sf == 7 ? 9472 : 14000; j.early = 0; j.cand = -1;
            const bool two = rp->pipe;           // too fast for one after the other: record the next one while core 1 decodes
            int tk[2], held = two && locked ? 1 : nbuf; for (int q = 0; q < held; q++) xQueueReceive(dual_free, &tk[q], portMAX_DELAY);
            portENTER_CRITICAL(&dual.mux);
            phase = dual.phase; locked = dual.locked; const int stage = dual.nonce_stage; t_ref = dual.t_ref; n_ref = dual.n_ref; idx_ref = dual.idx_ref;
            portEXIT_CRITICAL(&dual.mux);
            if (held == 1 && !locked) xQueueReceive(dual_free, &tk[held++], portMAX_DELAY);             // the lock was lost meanwhile
            now = esp_timer_get_time(); bool go = true;
            if (phase) {
                j.early = !locked ? 60 : rp->sf == 7 ? -177 : 0;       // SF7 while locked: only the second sync chirp, or the time per packet is too short
                j.wide = (int)(60 * SPS);       // the last packet is less than 0.3 s ago
                // Only the packet time is known. At 50 Hz with telemetry the SYNC channel carries one packet per visit (every 3.2 s), so nothing follows on
                // this hop. Keep recording on the packets' grid for one round of hops, early and long enough for the whole packet at any crystal error.
                j.search = rp->slow == 1 && !locked && !stage; if (j.search) { j.early = 900; j.wide = (int)(900 * SPS); }
                const int64_t first = t_ref + (int64_t)rp->aim - j.early;                                  // recording start for slot n_ref
                n = n_ref + (int32_t)((now + (locked ? (rp->slow == 2 ? 70 : 110) : 200) - first) / rp->us) + 1;
                if (n <= last_slot && last_slot - n < 8) n = last_slot + 1;
                if (locked) ch = combo_channel(n, n_ref, idx_ref);
                else if (stage == 1) {                      // slot number known: after this hop, try the three possible places in turn
                    const int hops = (n >> rp->hop) - (n_ref >> rp->hop);
                    if (hops > 0) {
                        static unsigned turn; j.cand = ++turn % 3;                                         // every other time the one that has answered already
                        if (turn & 1) for (int q = 0; q < 3; q++) if (place_hits[q]) j.cand = q;
                        ch = fhss_seq[(80 * j.cand + hops) % 240]; }
                }
                t_start = first + (int64_t)(n - n_ref) * rp->us + (locked ? 0 : (int64_t)((float)(n - n_ref) * rp->us * clock_diff));     // once locked, t_ref follows the drift
                if (rp->slow == 2) want = rp->tfix + (int)(j.early * SPS) + (locked ? rp->wide : j.wide) + FLRC_SPAN + 8;
                else want = rp->tfix + (int)(j.early * SPS) + (locked ? rp->wide : j.wide) + (slow_fixed(rp->sf) + slow_symbols(&(slow_fmt_t){rp->sf, rp->cr, rp->nb})) * N + 4;
                go = t_start - now < 50000;                                                                // otherwise stale: plan again
            }
            const unsigned tune_mhz = 2396u + ch;
            if (go && (tune_mhz != elrs_tuned_mhz || !rx_ready)) { s3_quick_tune(tune_mhz, 400); elrs_tuned_mhz = tune_mhz; }
            clean_t_tune = esp_timer_get_time();
            if (go && phase && clean_t_tune > t_start - (int)clean_lat + 30) { clean_skipped++; last_slot = n; go = false; }
            if (!go) { for (int q = 0; q < held; q++) xQueueSend(dual_free, &tk[q], 0); if ((k & 7) == 7) vTaskDelay(1); continue; }
            j.slow = true; j.pipe = held == 1; j.buf = j.pipe ? tk[0] : 0; j.n_slot = n; j.locked = locked; if (phase) last_slot = n;
            j.ch = ch; stream_start(want, j.buf, j.pipe ? rp->slow : 0); stream_ctx_t *const c = &stream_c[j.buf];
            xQueueSend(dual_jobs, &j, portMAX_DELAY);
            if (phase) elrs_wait_until(t_start - (int)clean_lat);
            const int64_t t0 = esp_timer_get_time(); const bool good = stream_capture();
            const int lat = (int)(combo_adc_time - t0); if (good && lat < 400) clean_lat += (lat - clean_lat) / 16;
            c->late = phase ? (int)(combo_adc_time - t_start) : 0; c->t0 = combo_adc_time; c->rssi = rssi_now(); c->snr_q4 = c->rssi * 4 - noise_floor();
            __asm__ volatile("memw" ::: "memory"); c->end = good ? 1 : -1;
            caps++;
            idle_turn(1000000);
            continue;
        }
        if (phase) {
            int64_t now = esp_timer_get_time();
            clean_t_plan = now;
            int32_t n = n_ref + (int32_t)((now + ELRS_PLAN_MARGIN_US - t_ref) / (int64_t)P) + 1;
            /* the worker may rebase n_ref (re-acquisition): only keep slots monotonic within a few slots */
            int32_t *const prev = held ? &hold_slot : &last_slot;
            if (n <= *prev && *prev - n < 8) n = *prev + 1;
            // The transmitter listens in this slot: nothing to record, time for the idle task. Not at ratios below 1:8: there a ratio that has changed would cost too much.
            const int ratio = held ? hold.rx.denom : combo.active && locked && !probe ? combo.rx.denom : 0;
            if (ratio >= (held ? 2 : 8) && !(n & (ratio - 1))) { n++; if (!held) idle_turn(400000); }
            float off = 0; const unsigned tuned_fully = s3_full;
            if (!locked || held || !combo.active) lost_on = false;
            else {
                if (lost_on && n - lost_last < 100) for (int32_t s = lost_last + 1; s < n; s++) {
                    const int denom = combo.rx.denom;
                    if (denom && !(s & (denom - 1))) lost.gap_tlm++; else { lost.gap[lost_why]++; lost_mark(s, combo_channel(s, n_ref, idx_ref)); } }
                lost_on = true; lost_last = n - 1; lost_why = LOST_OTHER;
            }
            if (locked && dual.hop) {
#ifdef ELRS_TUNE_FAST
                /* every slot: LO 2.4 MHz below the channel, so DC and LO leakage stay out of it */
                int idx = ((idx_ref + (n >> rp->hop) - (n_ref >> rp->hop)) % 240 + 240) % 240;
                unsigned tune = 2398u + fhss_seq[idx];
                /* retuning takes 0.7 ms on average, up to 2.7: only when the channel changes (every 4th slot) */
                clean_fs4_now = clean_fs4;
                if (clean_fs4_now) tune -= 2;
                if (tune != elrs_tuned_mhz || !rx_ready || !clean_tune_once) { if (clean_fs4_now) s3_quick_tune(tune, 400); else set_rf_freq_offset(0, tune, s3_fofs); elrs_tuned_mhz = tune; }
                clean_t_tune = esp_timer_get_time();
                off = 2.4e6f;
#endif
                j.ncap = NLOCK;
            } else if (locked) {
                for (int tries = 0; tries < 400; tries++, n++) {
                    int idx = ((idx_ref + (n >> rp->hop) - (n_ref >> rp->hop)) % 240 + 240) % 240;
                    if (fhss_offset(fhss_seq[idx], &off)) break;
                }
                j.ncap = NLOCK;
            }
#ifdef ELRS_TUNE_FAST
            if (!locked && elrs_tuned_mhz != frequency_mhz) { ELRS_TUNE_FAST(frequency_mhz); elrs_tuned_mhz = frequency_mhz; }
#endif
            if (locked && cap_us) {   /* rate cap: next capture no earlier than cap_us after the last one */
                while (t_ref + ((int64_t)(n - n_ref) * (int64_t)P) < last_cap_t + cap_us) n++;
#ifdef ELRS_TUNE_FAST
                if (dual.hop) {
                    int idx = ((idx_ref + (n >> rp->hop) - (n_ref >> rp->hop)) % 240 + 240) % 240;
                    unsigned tune = 2398u + fhss_seq[idx]; ELRS_TUNE_FAST(tune); elrs_tuned_mhz = tune;
                }
#endif
            }
            j.n_slot = n; j.off = off; j.locked = locked; j.held = held; j.cand = held ? -1 : pid; *prev = n;
            // the packet before a reply: record only its first half (all 64 data bits), then reply, then filter it
            before_reply = combo.active && locked && !held && split_mode && dual.hop && clean_fs4_now && tune.on && reply_late && tx_quick && !tune.dual &&
                           rp->code == 27 && combo.rx.denom && !((n + 1) & (combo.rx.denom - 1));
            half = rp->code == 27 && combo.active && locked && !held && half_enough(dual.misses, (uint32_t)(esp_timer_get_time() / 1000));
            j.early = !locked ? 0 : before_reply || after_reply || half ? half_early : clean_early;     // half recordings: the last data symbol must fit
            after_reply = before_reply;
            int64_t t_start = t_ref + ((int64_t)(n - n_ref) * (int64_t)P) +
                              (dual.r250 ? (int64_t)R250_AIM_US - j.early : -(int64_t)(target / SPS));
            if (locked) last_cap_t = t_ref + ((int64_t)(n - n_ref) * (int64_t)P);
            if (t_start - esp_timer_get_time() > 50000) { vTaskDelay(1); continue; }   /* stale timing: re-plan */
            {
                const int64_t e = esp_timer_get_time();
                clean_time(0, (int)(clean_t_tune-clean_t_plan)); clean_time(1, (int)(e-clean_t_plan)); clean_time(2, (int)(clean_t_plan-tw0));
                if (locked && clean_skip && e > t_start-(int)clean_lat+30) { clean_skipped++; lost_why = s3_full != tuned_fully ? LOST_TUNE : LOST_LATE; continue; }   /* too late: take the next slot */
            }
#ifdef ELRS_STAGE1_SIMD
            if (rx_resting) { elrs_wait_until(t_start-(int)clean_lat-rx_rest_lead); rx_wake(); }
#endif
            elrs_wait_until(t_start-(clean_exact ? (int)clean_lat : 0));
            clean_time(3, (int)(esp_timer_get_time()-(t_start-(int)clean_lat)));
            clean_aim = t_start;
        }
        else clean_aim = 0;
#ifdef ELRS_TUNE_FAST
        if (!phase && elrs_tuned_mhz != frequency_mhz) { ELRS_TUNE_FAST(frequency_mhz); elrs_tuned_mhz = frequency_mhz; }
#endif
        unsigned el;
        int64_t t0 = esp_timer_get_time();
        w_wait += t0 - tw0;
        j.whole = false;
        if (half) half_n++;
        if (clean_whole && !half && !before_reply && rp->code == 27 && combo.active && locked && split_mode && clean_fs4_now && dual.hop && elrs_vec_s1_diff >= 0 &&
            (held || clean_last_whole || (!clean_worker_busy && !uxQueueMessagesWaiting(dual_jobs)))) {
            if (!clean_capture_whole()) { lost_why = LOST_WHOLE; continue; }
            j.whole = true;
        } else {
#ifdef ELRS_STAGE1_SIMD
            acquire_nap = locked && !before_reply;       // a reply must follow at once
#endif
            const bool taken = ELRS_ACQ(j.ncap, &el);
#ifdef ELRS_STAGE1_SIMD
            acquire_nap = false;
#endif
            if (!taken) continue;
        }
        if (j.locked) lost_last = j.n_slot;
        if (combo.active) {
            j.latency = combo_adc_time - t0;
            if (j.latency < 400) clean_lat += (j.latency-clean_lat)/16;
            j.late = clean_aim ? (int)(combo_adc_time-clean_aim)-(clean_exact ? 0 : 178) : 0;
            if (clean_exact) { t0 = combo_adc_time; j.latency = 0; }
            j.rssi = (j.whole && clean_rssi_mid) ? clean_mid_rssi : rssi_now();
            j.snr_q4 = j.rssi * 4 - noise_floor();
#ifdef ELRS_STAGE1_SIMD
            if (locked && !before_reply) rx_rest();         // until the next recording
#endif
        }
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
        if (split_mode) {
            if (j.whole) {          /* filtered already; the worker returns both buffer tokens */
                j.buf = 0; j.split = true; j.t0 = t0; caps++;
                clean_time(5, (int)(esp_timer_get_time()-combo_adc_time));
                clean_last_whole = 1; claimed = false;
                xQueueSend(dual_jobs, &j, portMAX_DELAY);
                idle_turn(1000000);
                continue;
            }
            clean_last_whole = 0;
            if (j.locked) {
                if (before_reply) {        // playback overwrites the start of the recording: keep a copy
                    memcpy(late_keep, (const void *)ELRS_SAMPLES, LATE_KEEP*4);
                    reply_now = true; const bool sent = combo_slot(t_ref, n_ref, idx_ref); reply_now = false;
                    memcpy((void *)ELRS_SAMPLES, late_keep, LATE_KEEP*4);
                    if (sent) elrs_tuned_mhz = 0;          // without a reply the radio is still tuned: a needless retune would make the next recording late
                }
                int64_t w0 = esp_timer_get_time();
                xQueueReceive(dual_free, &b, portMAX_DELAY);
                clean_time(4, (int)(esp_timer_get_time()-w0));
                j.buf = b; j.split = true; j.t0 = t0;
                /* stage 1 straight from the raw dump words (no pack pass); core 1 finishes the filter */
#ifdef ELRS_STAGE1_SIMD
                const int64_t s0 = esp_timer_get_time();
                if (clean_fs4_now && dual.hop) j.ny = elrs_lora_stage1_auto((const uint32_t *)ELRS_SAMPLES, (int)j.ncap, (int16_t *)chbuf[b]);
                else j.ny = elrs_lora_stage1_words_simd((const uint32_t *)ELRS_SAMPLES, (int)j.ncap, j.off, false, (int16_t *)chbuf[b]);
#else
                j.ny = elrs_lora_stage1_words((const uint32_t *)ELRS_SAMPLES, (int)j.ncap, j.off, false, (int16_t *)chbuf[b]);
#endif
                w_acq += esp_timer_get_time() - t0;
                clean_time(6, (int)(esp_timer_get_time()-s0));
                clean_time(5, (int)(esp_timer_get_time()-combo_adc_time));
                caps++; claimed = false;
                xQueueSend(dual_jobs, &j, portMAX_DELAY);
            } else {
                /* acquisition: the worker reads the capture bank; wait until it is idle and done */
                pack_iq8(j.ncap);
                int tk[2];
                for (int q = 0; q < nbuf; q++) xQueueReceive(dual_free, &tk[q], portMAX_DELAY);
                j.buf = tk[0]; j.raw = (const int8_t *)ELRS_SAMPLES; j.t0 = t0;
                w_acq += esp_timer_get_time() - t0;
                caps++;
                xQueueSend(dual_jobs, &j, portMAX_DELAY);
                xQueueReceive(dual_free, &tk[0], portMAX_DELAY);
                for (int q = 0; q < nbuf; q++) xQueueSend(dual_free, &tk[q], 0);
            }
            idle_turn(1000000);
            continue;
        }
#endif
        pack_iq8(j.ncap);
        xQueueReceive(dual_free, &b, portMAX_DELAY);   /* worker finished with the heap buffer */
        j.buf = b;
        if (j.ncap <= dual_split) memcpy(dual_buf[b], (const void *)ELRS_SAMPLES, 2 * j.ncap);
        else {
            memcpy(dual_buf[b], (const void *)ELRS_SAMPLES, 2 * dual_split);
            memcpy(dual_hi, (const int8_t *)ELRS_SAMPLES + 2 * dual_split, 2 * (j.ncap - dual_split));
        }
        j.t0 = t0;
        w_acq += esp_timer_get_time() - t0;
        caps++;
        xQueueSend(dual_jobs, &j, portMAX_DELAY);
        if ((k & 31) == 31) vTaskDelay(1);
    }
    /* drain */
    for (int q = 0; q < nbuf; q++) { int b; xQueueReceive(dual_free, &b, portMAX_DELAY); }
    elrs_job_t stop = {.buf = -1};
    xQueueSend(dual_jobs, &stop, portMAX_DELAY);
    vTaskDelay(10);
    elrs_lora_set_split(NULL, 0);   /* other commands decode the capture bank directly */
    if (chbuf_heap) { heap_caps_free(chbuf[0]); heap_caps_free(chbuf[1]); chbuf[0] = chbuf[1] = NULL; chbuf_heap = false; }
    if (chwork_heap) { heap_caps_free(chwork); chwork = NULL; chwork_heap = false; }
#ifdef ELRS_TUNE_FAST
    if (elrs_tuned_mhz != frequency_mhz) { ELRS_TUNE_FAST(frequency_mhz); elrs_tuned_mhz = frequency_mhz; }
#endif
#if CONFIG_FREERTOS_NUMBER_OF_CORES < 2
    vTaskPrioritySet(NULL, main_prio);
#endif
    int64_t now = esp_timer_get_time();
    int64_t lw = dual.lock_t ? now - dual.lock_t : 0;
    ELRS_REPLY("ELRSDDONE caps=%u wall_us=%lld locked_us=%lld valid=%u rate_x100=%u misses=%u nonce_err=%u acq_pkts=%u\n",
          caps, (long long)(now - dual.start), (long long)lw, dual.valid,
          (unsigned)(dual.valid * 100000000ull / (lw ? lw : 1)), dual.misses, dual.nonce_err, dual.acq_pkts);
    ELRS_REPLY("ELRSDDBG got=%u crc=%u resets=%u rate=%u hop=%d sfd_hits=%u tailfix=%u retimes=%u timing_res_avg_us=%llu timing_res_max_us=%lld\n",
          dual.dbg_got, dual.dbg_crc, dual.dbg_reset, dual.r250 ? 250 : 500, (int)dual.hop, dual.sfd_hits, dual.tailfix, dual.retimes,
          dual.res_n ? dual.res_abs / dual.res_n : 0, (long long)dual.res_max);
    {
        char hb[200]; int o = 0;
        for (int i = 0; i < 26; i++) o += snprintf(hb + o, sizeof hb - o, "%u%s", dual.hist[i], i < 25 ? "," : "");
        ELRS_REPLY("ELRSDHIST10MS %s\n", hb);
    if (dual.ring) ELRS_REPLY("ELRSDRING ring_caps=%u ring_fail=%u full_parity_pkts=%u parity_bits_ok=%u/%u\n",
                              dual.ring_caps, dual.ring_fail, dual.par_full, dual.par_bits_ok, dual.par_bits);
    }
    ELRS_REPLY("ELRSDPROF core0_wait_us=%llu core0_capture_us=%llu core1_busy_us=%llu gap_avg_us=%llu gap_max_us=%llu free_heap=%u\n",
          w_wait, w_acq, dual.busy_us, dual.ngap ? dual.gap_sum / dual.ngap : 0, dual.gap_max,
          (unsigned)heap_caps_get_free_size(MALLOC_CAP_8BIT));
}

#include "command.h"
#undef P
