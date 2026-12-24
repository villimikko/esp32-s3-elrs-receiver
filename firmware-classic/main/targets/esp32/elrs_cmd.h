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
/* Wait for a capture time: sleep through the scheduler for the bulk (CPU free for other tasks), spin only the
   last ~1.5 ms for timing precision. */
static int64_t slept_at;        // when core 0 last gave the idle task time
static void elrs_wait_until(int64_t t) {
    const int64_t tick_us = 1000000 / configTICK_RATE_HZ;
    int64_t left = t - esp_timer_get_time();
    if (left > 1500 + tick_us) { vTaskDelay((TickType_t)((left - 1500) / tick_us)); slept_at = esp_timer_get_time(); }
    while (esp_timer_get_time() < t) {}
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
/* Exact packet times: 32-bit float microseconds lost 64 us after 9 min and failed near 36 min. */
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

/* Phase-locked mode: "ELRSL <captures> [period_us] [crc_hi]".
 * After a valid packet, captures are started on the packet grid so the SFD lands ~150 us into the
 * burst, and the SFD search is limited to +-60 us around that point. crc_hi (6 bits, the ELRS CRC
 * initializer high bits of the link) makes acceptance strict; 255 = parity only. */
static bool elrs_locked_command(const char *line) {
    unsigned count, period = 2000, crc_hi = 255;
    if (strncmp(line, "ELRSL ", 6) || sscanf(line, "ELRSL %u %u %u", &count, &period, &crc_hi) < 1) return false;
    elrs_lora_now_us = elrs_now;
    elrs_lora_cfg_t cfg = {5, 6, 8, false, 0, 0, false};
    float offs[16], chans[16];
    int nch = 0;
    for (int i = 0; i < 80 && nch < 16; i++) {
        float c = 2400.4f + i, d = c - (float)frequency_mhz;
        if (d > -7.45f && d < 7.45f) { chans[nch] = c; offs[nch++] = d * 1e6f; }
    }
    const float SPS = 1.625f;              /* channel ELRS_SAMPLES per microsecond */
    const int target = (int)(150 * SPS);   /* desired SFD position in the burst */
    bool locked = false;
    int64_t phase_ref = 0;                 /* absolute time (us) of a reference SFD (+const delay) */
    int64_t lead = 0;                      /* learned: capture start -> sample 0 offset correction */
    unsigned valid = 0, locked_caps = 0, locked_hits = 0, attempts = 0, dupes = 0;
    int64_t start = esp_timer_get_time(), last_valid_t = 0;
    uint64_t gap_max = 0, gaps_sum = 0; unsigned ngaps = 0;
    uint8_t lastpl[8] = {0};
    for (unsigned k = 0; k < count; k++) {
        if (locked) {
            /* next slot whose SFD is at least 200 us in the future */
            int64_t now = esp_timer_get_time();
            int64_t want = phase_ref - lead - target / SPS;     /* capture start for slot 0 */
            int64_t slots = (now + 200 - want + period - 1) / period;
            int64_t t_start = want + slots * period;
            elrs_wait_until(t_start);
            cfg.search_lo = target - (int)(60 * SPS);
            cfg.search_hi = target + (int)(60 * SPS);
        } else {
            cfg.search_lo = cfg.search_hi = 0;
        }
        unsigned el;
        int64_t t0 = esp_timer_get_time();
        if (!ELRS_ACQ(16380, &el)) continue;
        pack_iq8(16380);
        if (locked) locked_caps++;
        float pwr[16], noise;
        const int8_t *iq = (const int8_t *)ELRS_SAMPLES;
        elrs_lora_band_power(iq, 16380, offs, nch, pwr, &noise);
        bool hit = false;
        for (int c = 0; c < nch && !hit; c++) {
            if (pwr[c] < 4 * noise) continue;   /* ~6 dB: the demodulator works to ~0 dB SNR */
            if ((c > 0 && pwr[c - 1] > pwr[c]) || (c + 1 < nch && pwr[c + 1] > pwr[c])) continue;
            attempts++;
            elrs_lora_decode_t d[1];
            int nd = elrs_lora_decode_channel(iq, 16380, offs[c], &cfg, d, 1, NULL);
            if (nd < 1 || !d[0].have_payload || d[0].parity_ok != d[0].parity_total || d[0].parity_total < 1) continue;
            int init = elrs_ota4_solve_init(d[0].payload);
            if (crc_hi != 255 && (init < 0 || (unsigned)(init >> 8) != crc_hi)) continue;
            if (!memcmp(lastpl, d[0].payload, 8)) { dupes++; continue; }
            memcpy(lastpl, d[0].payload, 8);
            hit = true; valid++;
            int64_t t_sfd = t0 + (int64_t)(d[0].t_sfd / SPS);
            if (!locked) { phase_ref = t_sfd; lead = 0; locked = true; }
            else {
                locked_hits++;
                /* phase error modulo period, folded to +-period/2, then a gentle correction */
                int64_t err = (t_sfd - phase_ref) % period;
                if (err > (int64_t)period / 2) err -= period;
                if (err < -(int64_t)period / 2) err += period;
                phase_ref += err / 2;
            }
            if (last_valid_t) {
                uint64_t g = t_sfd - last_valid_t; gaps_sum += g; ngaps++;
                if (g > gap_max) gap_max = g;
            }
            last_valid_t = t_sfd;
            uint16_t ch[4];
            elrs_ota4_channels(d[0].payload, ch);
            ELRS_REPLY("PKT %u %.1f %02x%02x%02x%02x%02x%02x%02x%02x init=%04x ch=%u,%u,%u,%u t=%lld sfd=%d L=%d\n",
                  k, chans[c], d[0].payload[0], d[0].payload[1], d[0].payload[2], d[0].payload[3], d[0].payload[4],
                  d[0].payload[5], d[0].payload[6], d[0].payload[7], init, ch[0], ch[1], ch[2], ch[3],
                  (long long)(t_sfd - start), d[0].t_sfd, locked ? 1 : 0);
        }
        if ((k & 15) == 15) vTaskDelay(1);
    }
    int64_t wall = esp_timer_get_time() - start;
    ELRS_REPLY("ELRSLDONE caps=%u wall_us=%lld valid=%u rate_x100=%u locked_caps=%u locked_hits=%u attempts=%u dupes=%u gap_avg_us=%llu gap_max_us=%llu\n",
          count, (long long)wall, valid, (unsigned)(valid * 100000000ull / (wall ? wall : 1)), locked_caps, locked_hits,
          attempts, dupes, ngaps ? gaps_sum / ngaps : 0, gap_max);
    return true;
}

/* "ELRSBENCH": time building blocks on the current capture buffer. */
static bool elrs_bench_command(const char *line) {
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
    elrs_mirror = !(u5 & 1);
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
typedef struct { int buf; int64_t t0; int32_t n_slot; float off; unsigned ncap; bool locked; bool ring; int exp_idx;
                 bool split; int ny, ny2; float gap; int rssi, snr_q4, latency; const int8_t *raw;
                 bool held, hidden; int late; } elrs_job_t;      // held: at the place of the lost lock (hold.h); hidden: test noise (lost.h); late: us after the planned start
/* split jobs: core 0 has already channelised the burst into chbuf[buf] (ny samples); core 1 only searches/demods.
   raw jobs: the worker reads the capture bank directly (core 0 waits for it). */
static void *chbuf[2]; static bool chbuf_heap, dual_buf_heap;   /* split: stage-1 int16 buffers (core 0 -> core 1) */
static void *chwork; static bool chwork_heap;                    /* core 1's channel buffer for stages 2+3 */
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
static int8_t *dual_hi; static unsigned dual_split = 16380;
static QueueHandle_t dual_jobs, dual_free;
static float dual_offs[16]; static int dual_nch;

#include "rates.h"
#define P ((float)rp->us)
#define R250_AIM_US (rp->aim)   /* capture start after SFD start: 2.25 SFD + 0.5 symbol (78.77 us) */
#define R250_TFIX   (rp->tfix)    /* expected first fixed upchirp index at that aim (1.625 MS/s) */
#define R250_WIN_NARROW (rp->narrow)   /* +-15 us first-pass timing window */
#define ELRS_RING_LEAD_US 150 /* ring capture starts this long before the predicted SFD */
#ifndef ELRS_PLAN_MARGIN_US
#define ELRS_PLAN_MARGIN_US 150   /* earliest slot = now + this (retune + wait setup); was 400 */
#endif
#ifndef ELRS_SERIAL_PENDING
#include "driver/uart.h"
static inline bool elrs_uart_pending(void) { size_t n = 0; uart_get_buffered_data_len(UART_NUM_0, &n); return n > 0; }
#define ELRS_SERIAL_PENDING() elrs_uart_pending()
#endif
static int tuned_ch = -1, tuned_shift;      // the channel the receiver is on, -1: not known
static volatile int retune_ch = -1;         // 500 Hz: core 1 retunes to this channel while core 0 filters the last packet before a hop
static uint64_t prof[5]; static unsigned profn[2];
#include "fir_ddc.h"
#include "combo.h"
#include "hold.h"
#include "lost.h"
#include "elrs_weak.h"
#include "weak_test.h"
#include "two_parts.h"
static unsigned prof_max; static bool tune_auto = true, was_two;
#include "serial_port.h"
#include "link_cmd.h"
static void dual_worker(void *arg) {
    (void)arg;
    elrs_lora_cfg_t cfg = {5, 6, 8, false, 0, 0, false};
    if (dual.r250) { cfg.sf = 6; cfg.cr = 8; }
    const float SPS = 1.625f;
    const int target = (int)(100 * SPS);
    elrs_job_t j;
    for (;;) {
        if (xQueueReceive(dual_jobs, &j, portMAX_DELAY) != pdTRUE) continue;
        if (j.buf == -2) { const int c = retune_ch, f = tune_shift; ELRS_TUNE_CH(c); tuned_ch = c; tuned_shift = f; retune_ch = -1; continue; }
        if (j.buf < 0) break;
        int64_t tb = esp_timer_get_time();
        if (dual.r250) { cfg.sf = rp->sf; cfg.cr = rp->cr; }
        const int8_t *iq = j.raw ? j.raw : dual_buf[j.buf];
        elrs_lora_decode_t d[1];
        bool got = false, sfd_only_hit = false; float obs_off = 0;
        // The transmitter listens in this slot. What fits there is noise by chance, or the telemetry ratio has changed.
        const unsigned denom = combo.rx.denom; const bool tlm = j.locked && !j.held && denom && !(j.n_slot & (denom - 1));
        uint16_t expect = (uint16_t)((dual.base ^ (unsigned)(j.n_slot & 0xFF)) & 0x3FFF);
        if (dual.r250 && j.locked && j.ring) {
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
            if (j.split) { const int64_t t0 = esp_timer_get_time(); weak_disturb(chbuf[j.buf], j.ny + j.ny2); tb += esp_timer_get_time() - t0; }
            if (j.locked && j.split && combo.active && !(weak_on & 4)) {
                profn[1]++;
                const weak_rec_t rec = {chbuf[j.buf], j.ny, j.ny2, j.gap}; const bool empty = combo.rx.denom && !(j.n_slot & (combo.rx.denom - 1));      // the transmitter listens in this slot
                // Repairs only while the link is proven (hold.h). One packet that fits by chance after a loss must not start them: noise can be repaired into anything.
                const bool repair = !empty && !j.held && tb - proof_t < 100000;
                got = weak_decode(&rec, &cfg, R250_TFIX, R250_WIN_NARROW, rp->wide, expect, (uint16_t)dual.base, tb, repair ? j.t0 + 7 * rp->us / 4 : 0, d) != 0;
                if (weak_plain == tb && !two_lost && tune_auto) {
                    const int off = weak_retune(), to = tune_shift + off; if (off && abs(to) <= 250) { tune_shift = to; weak_reset(); weak_track.wait = 3; }      // three recordings may still have the old tuning
                }
                if (!empty && !j.held) two_lost = two_lost << 1 | !got;
                obs_off = j.off;
            } else if (j.locked) {
                /* narrow window first (the PLL predicts to ~6 us), full window only if that fails */
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
                const int nyc = j.ny; if (j.split) profn[1]++;
                int nd = j.split ? elrs_lora_decode_timed_ch(chbuf[j.buf], nyc, j.off, &cfg, R250_TFIX, R250_WIN_NARROW, d)
                                 : elrs_lora_decode_timed(iq, j.ncap, j.off, &cfg, R250_TFIX, R250_WIN_NARROW, d, NULL);
#else
                int nd = elrs_lora_decode_timed(iq, j.ncap, j.off, &cfg, R250_TFIX, R250_WIN_NARROW, d, NULL);
#endif
                for (int pass = 0; pass < 2; pass++) {
                    if (nd == 1 && !d[0].have_payload && elrs_ota4_fix_tail(d[0].payload, d[0].miss_bits, expect)) {
                        d[0].have_payload = true; dual.tailfix++;
                    }
                    if (nd == 1 && d[0].have_payload) {
                        int ini = elrs_ota4_solve_init(d[0].payload);
                        /* data packets: full 14-bit check with the predicted nonce; SYNC packets use a seed without it */
                        got = (d[0].payload[0] & 3) == 2 ? ini == (int)dual.base && d[0].payload[2] == (uint8_t)j.n_slot : ini == (int)expect;
                    } else got = false;
                    if (got || pass) break;
                    if (tb - proof_t < 100000 && uxQueueMessagesWaiting(dual_jobs)) break;      // no time for the second look: the next packet would be lost
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
                    // While packets keep arriving they can only be late, not early (see below)
                    const bool fresh = tb - proof_t < 100000;
                    nd = j.split ? elrs_lora_decode_again_ch(chbuf[j.buf], nyc, j.off, &cfg, R250_TFIX + (fresh ? (rp->wide - rp->narrow) / 2 : 0), fresh ? (rp->wide + rp->narrow) / 2 : rp->wide, d)
                                 : elrs_lora_retime(j.off, &cfg, R250_TFIX, rp->wide, d);
#else
                    nd = elrs_lora_retime(j.off, &cfg, R250_TFIX, rp->wide, d);
#endif
                    dual.retimes++;
                }
                if (got) { if (tb - proof_t < 8 * rp->us) ctx.plain = tb; }
                /* only while ordinary packets keep arriving, so noise cannot become control data after a lost link */
                else if (ctx.fix && dual.nonce_stage == 2 && nd == 1 && !tlm && tb - ctx.plain < 8 * rp->us) {
                    elrs_lora_decode_t w = d[0]; ctx.fix_tries++;
                    if (elrs_lora_weak_fix(&cfg, expect, &w)) { d[0] = w; got = true; ctx.fixed++; }
                }
                obs_off = j.off;
            } else {
                float pwr[16], noise;
                elrs_lora_band_power(iq, j.ncap, dual_offs, dual_nch, pwr, &noise);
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
        if (got) dual.dbg_got++;
        int init = got ? elrs_ota4_solve_init(d[0].payload) : -1;
        if (got && (init < 0 || (unsigned)(init >> 8) != dual.crc_hi)) got = false;
        if (got) dual.dbg_crc++;
        if (j.hidden && j.locked) { hide.slots++; if (got) { if (j.held) hide.held++; else hide.fit++; } }
        if (j.held) hold_result(got, j.n_slot, j.t0 + (int64_t)(d[0].t_sfd / SPS));
        else if (got && tlm) {          // never control data; two within 100 ms: the ratio is not what we think, wait for the next SYNC packet
            static int64_t before; if (tb - before < 100000) { portENTER_CRITICAL(&dual.mux); combo.rx.denom = 0; portEXIT_CRITICAL(&dual.mux); } before = tb;
        } else if (!got) {
            if (j.locked) { dual.misses++; if (tlm) lost.tlm++; else lost.nothing++; if (j.late > 20) lost.begun++; }
            if (dual.r250 && !sfd_only_hit && dual.phase) {
                /* lost: search again after a run of failures. With the slot number known the timing holds for a second or more, which brings the next hop we can see */
                if (!(j.hidden && hide.how == 2) && ++dual.fail_run > (dual.locked ? (good_run ? 250u : 80u) : dual.nonce_stage == 2 ? 250u : 12u)) {
                    portENTER_CRITICAL(&dual.mux); hold_keep(); if (dual.locked && lock_logs) lock_log[(lock_logs - 1) % 8].run = good_run;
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
            bool ok = true, counts = false;          // counts: an accepted packet of a proven link, also for the outputs
            if (dual.r250 && dual.nonce_stage < 2) {
                /* the CRC init check is only 6 bits before the nonce is known: confirm the nonce with a
                   second decode whose nonce matches the timing prediction exactly */
                if (type == 2 && init == (int)dual.base && d[0].payload[5] == (uint8_t)combo.u4) {   /* SYNC with our full key: slot number and hop place are in it */
                    dual.n_ref = n_dec; dual.t_ref = t_sfd; dual.nonce_stage = 2;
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
                    int K = ((d[0].payload[1] - ((n_abs >> 2) - (dual.n_ref >> 2))) % 240 + 240) % 240;
                    for (int i = 0; i < 240; i++) dual.cand[i] = (i == K);
                } else {
                    for (int K = 0; K < 240; K++) {
                        if (!dual.cand[K]) continue;
                        int idx = ((K + (n_abs >> 2) - (dual.n_ref >> 2)) % 240 + 240) % 240;
                        float po;
                        if (!fhss_offset(fhss_seq[idx], &po) || fabsf(po - obs_off) > 0.6e6f) dual.cand[K] = 0;
                    }
                }
                int nc = 0, K1 = -1;
                for (int i = 0; i < 240; i++) if (dual.cand[i]) { nc++; K1 = i; }
                if (nc == 0) { dual.phase = false; ok = false; dual.dbg_reset++; }
                else if (nc == 1) { dual.locked = true; dual.idx_ref = K1; dual.lock_t = t_sfd; lock_note(type); }
            }
            if (!ok && j.locked) dual.fail_run = fails + 1;          // a valid packet with the wrong slot number is no proof of the lock
            if (ok) {
                if (j.locked && clock_seen > 0 && n_abs - ref_n > 25) dual.t_ref += hold_drift(n_abs - ref_n);       // after a gap: what the clocks have moved apart
                int64_t pred = dual.t_ref + ((int64_t)(n_abs - dual.n_ref) * (int64_t)P);
                if (j.locked) {
                    int64_t e = t_sfd - pred; if (e < 0) e = -e;
                    dual.res_abs += (uint64_t)e; dual.res_n++; if (e > dual.res_max) dual.res_max = e;
                    const int b = (int)(t_sfd - pred + 20) >> 3; lost.late[b < 0 ? 0 : b > 9 ? 9 : b]++; lost.good++;
                }
                // Some transmitters send single packets up to 40 us late, never early. They must not move the prediction for the next ones far.
                int64_t dev = t_sfd - pred;
                if (j.locked && t_sfd - dual.last_t < 100000) dev = dev > 6 ? 6 : dev < -6 ? -6 : dev;
                dual.t_ref += dev / 2; ref_n = n_abs;
                // After a silence of 8 slots noise can fit the checksum by chance. So the first packet is only noted; a second one within 100 ms brings the
                // link back. A SYNC packet with our full key, slot number and UID byte is proof by itself.
                const bool sure = type == 2 && init == (int)dual.base && d[0].payload[2] == (uint8_t)n_abs && d[0].payload[5] == (uint8_t)combo.u4;
                const bool proven = !combo.active || sure || t_sfd - proof_t < 8 * rp->us || t_sfd - proof_first < 100000;
                if (dual.locked && j.locked) { if (proven) proof_t = t_sfd; else { proof_first = t_sfd; proof_held++; dual.fail_run = fails + 1; } }
                counts = dual.locked && j.locked && proven;
                if (counts) {
                    good_run++; clock_learn(dual.t_ref + (int64_t)(n_abs - dual.n_ref) * rp->us, n_abs);
                    dual.valid++; if (j.hidden) hide.wrong++;
                    if (combo.active) combo_record(d[0].payload, n_abs, t_sfd, (dual.idx_ref + (n_abs >> 2) - (dual.n_ref >> 2)) % 240,
                                                   j.rssi, j.snr_q4, j.latency, true);
                    if ((d[0].payload[0] & 3) == 0) {
                        uint16_t ch[4]; elrs_ota4_channels(d[0].payload, ch);
                        for (int q = 0; q < 4; q++) dual.last_ch[q] = ch[q];
                        dual.last_sw = d[0].payload[6];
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
            if (counts && combo.active) ser_packet(d[0].payload, n_abs, t_sfd, j.rssi, j.snr_q4);
        }
        if (j.locked) { const unsigned b = (unsigned)(esp_timer_get_time() - tb) / 500u; lost.busy[b > 7 ? 7 : b]++; }
        dual.busy_us += esp_timer_get_time() - tb; if (j.split) { const unsigned us = (unsigned)(esp_timer_get_time() - tb); prof[4] += us; if (us > prof_max) prof_max = us; }
#if CONFIG_FREERTOS_NUMBER_OF_CORES < 2
        if ((dual.done_jobs & 7) == 7) vTaskDelay(1);   /* let IDLE feed the task watchdog */
#endif
        dual.done_jobs++;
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
    elrs_mirror = !(u5 & 1);
    memset((void *)&dual, 0, sizeof dual);
    portMUX_INITIALIZE(&dual.mux);
    dual.u5 = u5; dual.crc_hi = ((((unsigned)u4 << 8) | u5) ^ 0x0400u) >> 8 & 0x3F;
    dual.base = ((((unsigned)u4 << 8) | u5) ^ 0x0400u) & 0x3FFF;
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
        chbuf[0] = heap_caps_malloc(8 * TWO_MAX, caps_ch);
        chbuf[1] = heap_caps_malloc(8 * TWO_MAX, caps_ch);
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
    int64_t rate_t = esp_timer_get_time();
#define NLOCK ((unsigned)rp->ncap)
    dual.start = esp_timer_get_time();
    uint64_t w_wait = 0, w_acq = 0; unsigned caps = 0;
    int32_t last_slot = -1000000;
    int64_t next_status = dual.start + 1000000; unsigned last_valid = 0;
    elrs_cap_load();
    const int64_t cap_us = elrs_cap_pps ? (int64_t)(1000000u / elrs_cap_pps) - (int64_t)(P / 2) : 0;   /* half-slot tolerance */
    int64_t last_cap_t = 0; bool claimed = false; lost_clear();
    if (elrs_cap_pps) ELRS_REPLY("NOTE rate cap %u pps\n", elrs_cap_pps);
    for (unsigned k = 0; k < count; k++) {
        int b = 0;
        while (retune_ch >= 0) {}
        int64_t tw0 = esp_timer_get_time(); bool held = false;
        if (claimed) { claimed = false; hold.busy = false; }        // that recording did not happen
        if (combo.active) {
            static unsigned seen;               // packets decoded while searching: this is the right rate, stay
            if (dual.locked || dual.acq_pkts != seen) {
                rate_t = tw0; seen = dual.acq_pkts;
                if (dual.locked && combo.rx.match_count && rp != rate_last) rate_store();
            }
            bool jump = false;                  // announced by the transmitter, and the old rate has gone quiet
            if (rate_next && (!dual.locked || dual.fail_run >= 12)) { jump = rate_next != rp->code; rate_next = 0; }
            // Nothing found: try the next rate, but not while the place of the lost link is still known. The last good rate comes first and after every other
            // one (there are two). The time is for four visits of the SYNC channel.
            if (jump || (!dual.locked && !hold.on && tw0 - rate_t > 4LL * 320 * rp->us)) {
                int tk[2]; for (int q = 0; q < nbuf; q++) xQueueReceive(dual_free, &tk[q], portMAX_DELAY);
                rp = rp == elrs_rates + sizeof elrs_rates / sizeof *elrs_rates - 1 ? elrs_rates : rp + 1;
                portENTER_CRITICAL(&dual.mux);
                combo.rx = (history_t){0}; dual.phase = dual.locked = false; dual.nonce_stage = 0; dual.fail_run = 0;
                portEXIT_CRITICAL(&dual.mux);
                for (int q = 0; q < nbuf; q++) xQueueSend(dual_free, &tk[q], 0);
                last_slot = -1000000; rate_t = tw0;
            }
        }
        if (autorun) {
            if (combo.active) { if (ELRS_SERIAL_PENDING()) { link_poll(); lost_why = LOST_SERIAL; } }
            else if (ELRS_SERIAL_PENDING()) { ELRS_REPLY("AUTO stopped: serial input\n"); break; }
            if (!combo.active && !dual.lock_t && tw0 - dual.start > ELRS_AUTO_SETUP_US) {
                ELRS_REPLY("AUTO no link for 60 s: restarting into Wi-Fi setup\n");
                elrs_set_setup_flag(1); vTaskDelay(20); esp_restart();
            }
            if (!combo.active && tw0 >= next_status) {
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
                int idx = ((ir + (n >> 2) - (nr >> 2)) % 240 + 240) % 240;
                unsigned tune = fhss_seq[idx];
                ELRS_TUNE_CH(tune); elrs_tuned_mhz = 1; tuned_ch = -1;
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
        bool phase = dual.phase, locked = dual.locked;
        int64_t t_ref = dual.t_ref; int32_t n_ref = dual.n_ref; int idx_ref = dual.idx_ref; const int32_t seen_n = ref_n;
        portEXIT_CRITICAL(&dual.mux);
        if (combo.active && split_mode) {
            int shift;
            if (locked) { const int32_t gap = n_ref + (int32_t)((tw0 - t_ref) / rp->us) - seen_n; if (gap > 25 && clock_seen > 0) t_ref += hold_drift(gap); }
            else if (hold_turn(tw0, &shift)) {
                held = claimed = hold.busy = phase = locked = true; n_ref = hold.n_ref; idx_ref = hold.idx;
                t_ref = hold.t_ref + hold_drift((int32_t)((tw0 - hold.t_last) / rp->us)) + shift;
            }
        }
        if (combo.active && locked && !held && combo_slot(t_ref, n_ref, idx_ref)) { lost_why = LOST_REPLY; tuned_ch = -1; continue; }
        int64_t t_plan = 0;
        if (phase) {
            int64_t now = esp_timer_get_time();
            // The recording starts 217 us (at 500 Hz 108 us) after the slot's SFD. Retuning takes about 0.3 ms, more than 500 Hz has to spare for every packet, and the
            // channel changes only with every fourth: with the same channel again the next slot can still be reached much later.
            int32_t n = n_ref + (int32_t)((now + ELRS_PLAN_MARGIN_US - (locked && was_two ? 150 : 0) - t_ref) / (int64_t)P) + 1;
            if (locked && dual.hop && rp->hz == 500) {
                const int32_t m = n_ref + (int32_t)((now + ELRS_PLAN_MARGIN_US - 190 - t_ref) / (int64_t)P) + 1;
                if (m < n && fhss_seq[((idx_ref + (m >> 2) - (n_ref >> 2)) % 240 + 240) % 240] == tuned_ch) n = m;
            }
            /* the worker may rebase n_ref (re-acquisition): only keep slots monotonic within a few slots */
            int32_t *const prev = held ? &hold_slot : &last_slot;
            if (n <= *prev && *prev - n < 8) n = *prev + 1;
            // The transmitter listens in this slot: nothing to record. Not at ratios below 1:8: there a ratio that has changed would cost too much.
            const int ratio = held ? hold.rx.denom : combo.active && locked ? combo.rx.denom : 0;
            if (ratio >= (held ? 2 : 8) && !(n & (ratio - 1))) n++;
            lost_slot(n, locked && !held);
            float off = 0;
            if (locked && dual.hop) {
#ifdef ELRS_TUNE_FAST
                /* every slot: LO 2.4 MHz below the channel, so DC and LO leakage stay out of it */
                int idx = ((idx_ref + (n >> 2) - (n_ref >> 2)) % 240 + 240) % 240;
                const unsigned tune = fhss_seq[idx];
                if ((int)tune != tuned_ch || rp->hz != 500 || tuned_shift != tune_shift) { ELRS_TUNE_CH(tune); tuned_ch = (int)tune; tuned_shift = tune_shift; }
                elrs_tuned_mhz = 1;
                off = 4.0e6f;
#endif
                j.ncap = NLOCK;
            } else if (locked) {
                for (int tries = 0; tries < 400; tries++, n++) {
                    int idx = ((idx_ref + (n >> 2) - (n_ref >> 2)) % 240 + 240) % 240;
                    if (fhss_offset(fhss_seq[idx], &off)) break;
                }
                j.ncap = NLOCK;
            }
#ifdef ELRS_TUNE_FAST
            if (!locked && elrs_tuned_mhz != frequency_mhz) { ELRS_TUNE_FAST(frequency_mhz); tuned_ch = -1; elrs_tuned_mhz = frequency_mhz; }
#endif
            if (locked && cap_us) {   /* rate cap: next capture no earlier than cap_us after the last one */
                while (t_ref + ((int64_t)(n - n_ref) * (int64_t)P) < last_cap_t + cap_us) n++;
#ifdef ELRS_TUNE_FAST
                if (dual.hop) {
                    int idx = ((idx_ref + (n >> 2) - (n_ref >> 2)) % 240 + 240) % 240;
                    unsigned tune = fhss_seq[idx]; ELRS_TUNE_CH(tune); tuned_ch = -1; elrs_tuned_mhz = 1;
                }
#endif
            }
            j.n_slot = n; j.off = off; j.locked = locked; j.held = held; *prev = n;
            int64_t t_start = t_ref + ((int64_t)(n - n_ref) * (int64_t)P) +
                              (dual.r250 ? (int64_t)R250_AIM_US : -(int64_t)(target / SPS));
            if (locked) last_cap_t = t_ref + ((int64_t)(n - n_ref) * (int64_t)P);
            if (t_start - esp_timer_get_time() > 50000) { vTaskDelay(1); continue; }   /* stale timing: re-plan */
            const int slack = (int)(t_start - esp_timer_get_time()); if (locked && slack < lost.slack) lost.slack = slack;
            if (locked) rest_until(t_start);
            t_plan = t_start;
            elrs_wait_until(t_start); j.late = (int)(esp_timer_get_time() - t_start); if (locked && j.late > lost.begin) lost.begin = j.late;
        }
#ifdef ELRS_TUNE_FAST
        if (!phase && elrs_tuned_mhz != frequency_mhz) { ELRS_TUNE_FAST(frequency_mhz); tuned_ch = -1; elrs_tuned_mhz = frequency_mhz; }
#endif
        unsigned el;
        int64_t t0 = esp_timer_get_time();
        w_wait += t0 - tw0;
        const bool two = split_mode && j.locked && combo.active && !j.held && !hide.left && !hide.on && t0 - proof_t < 100000 && two_wanted(j.n_slot, t0); was_two = two; if (two) j.ncap = TWO_FIRST;
        if (!ELRS_ACQ(j.ncap, &el)) continue;
        prof[0] += esp_timer_get_time() - t0;
        j.hidden = hide_over((uint32_t *)ELRS_SAMPLES, j.ncap, t0);
        if (combo.active && !two) j.latency = combo_adc_time - t0;
        if (combo.active && !(split_mode && j.locked)) { j.rssi = (int16_t)phy_get_rssi(); j.snr_q4 = j.rssi * 4 - (int16_t)phy_get_noise_floor(); if (j.snr_q4 > 127) j.snr_q4 = 127; }   // the report has 8 bits. Slow, and at 500 Hz there is no time to spare: with a link both come from the recording (rest_measure)
#if CONFIG_FREERTOS_NUMBER_OF_CORES > 1
        if (split_mode) {
            if (j.locked) {
                if (combo.active && !held && reply_late && rp->hz == 250) { reply_now = true; combo_slot(t_ref, n_ref, idx_ref); reply_now = false; tuned_ch = -1; }
                const bool rest = rp->hz == 250 && (!ctx.on || reply_late);           // until the next recording. Not at 500 Hz: too little time, and a reply may come first
                if (rest && !two) rx_rest();
                const int64_t pa = esp_timer_get_time(); xQueueReceive(dual_free, &b, portMAX_DELAY);
                const int64_t pb = esp_timer_get_time(); prof[1] += pb - pa; profn[0]++;
                if (pb - pa > 300) lost_why = LOST_WAIT;
                j.buf = b; j.split = true; j.t0 = t0; claimed = false;
                if (rp->hz == 500 && dual.hop && !j.held && (j.n_slot & 3) == 3 && retune_ch < 0 && !(ctx.on && combo.rx.denom && !((j.n_slot + 1) & (combo.rx.denom - 1)))) {
                    elrs_job_t r = {.buf = -2}; retune_ch = fhss_seq[((idx_ref + ((j.n_slot + 1) >> 2) - (n_ref >> 2)) % 240 + 240) % 240]; xQueueSend(dual_jobs, &r, portMAX_DELAY);
                }
                /* stage 1 straight from the raw dump words (no pack pass); core 1 finishes the filter */
                fir_prepare((uint32_t *)ELRS_SAMPLES, j.ncap);
                j.ny = fir_run((const uint32_t *)ELRS_SAMPLES, j.ncap, chbuf[b], 1700);
                if (two) {
                    const uint32_t began = acq_cycle; const int64_t adc = combo_adc_time; int n = (int)(TWO_US - (esp_timer_get_time() - t0)) * 16; if (n > 16380) n = 16380;
                    if (n > 4000 && ELRS_ACQ((unsigned)n, &el)) {
                        j.gap = (float)(acq_cycle - began) * (13.f / 128 / 15);      // 240 MHz -> 16 MS/s -> 1.625 MS/s
                        fir_prepare((uint32_t *)ELRS_SAMPLES, n); j.ny2 = fir_run((const uint32_t *)ELRS_SAMPLES, n, (float *)chbuf[b] + 2 * j.ny, TWO_MAX - j.ny); two_count++;
                    }
                    j.latency = adc - t0; if (rest) rx_rest();
                }
                const int db = rest_measure(chbuf[b], j.ny, combo.rx.denom && !(j.n_slot & (combo.rx.denom - 1)), (int)(t0 - t_plan));
                j.rssi = level_rssi(db); j.snr_q4 = level_snr_q4(db);
                w_acq += esp_timer_get_time() - t0; prof[2] += esp_timer_get_time() - pb;
                caps++;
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
            /* idle task: watchdog. Waiting takes up to 1 ms and can cost a packet; mostly elrs_wait_until has slept lately */
            if (j.locked ? esp_timer_get_time() - slept_at > 1000000 : (k & 31) == 31) { vTaskDelay(1); slept_at = esp_timer_get_time(); lost_why = LOST_IDLE; }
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
    if (elrs_tuned_mhz != frequency_mhz) { ELRS_TUNE_FAST(frequency_mhz); tuned_ch = -1; elrs_tuned_mhz = frequency_mhz; }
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

#undef P
