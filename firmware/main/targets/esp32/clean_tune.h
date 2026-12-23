// SPDX-License-Identifier: GPL-3.0-or-later
// Live-tunable transmit settings for signal-quality A/B tests. Boot values: soft edges and mirror correction.
#pragma once
#include <math.h>
#include <stdint.h>
#include "esp_heap_caps.h"
typedef struct {
    int dual;              // 1: alternate SRAM banks 1 and 2, whole chirps. 0: one bank, gated chirps
    int ns;                // samples per chirp at 40 MS/s (3151 = whole symbol)
    int amp;               // peak sample value, 10-bit DAC words
    int backoff;           // phy_txtone_start argument, quarter dB, larger = quieter
    int taper;             // raised-cosine edge samples
    int mi, mq, di, dq;    // mirror (1e-4) and carrier (1e-2 LSB) pre-correction
    int on;
    int gsel, gval;        // analog gain trial: 1 loopback gain word, 2 its third argument, 3 TX power-up argument
} clean_tune_t;
static clean_tune_t tune = {0, 1632, 32, 80, 64, -84, -180, 0, 0, 0, 0, 0};   // on=0: no transmit until TXON   // measured best on the bench
// Longer chirps at 250 and 500 Hz: 2600 and 1200 samples instead of 1632 and 816, at 25/32 of the amplitude. The mean power stays just below
// the short ones' (25*25*2600 < 32*32*1632), the peak is lower, and the receiver gets more of each symbol. Off until TXLONG 1.
static int clean_long;
enum { LONG_NS6=2600, LONG_NS5=1200 };
static volatile int clean_worker_busy;
static unsigned clean_fallback, clean_dual_used;
static int clean_last_status, clean_min_slack = 1 << 30;
static bool clean_dual_ok;
// The boot calibration picks the analog TX DC trim (PHY bus blocks 2 and 3, register 1); it differs per boot.
static int clean_trim_own[2], clean_trim_set[2], clean_trim_now[2];   // chip's choice, pinned value (0 = own), in effect
extern uint32_t (**g_phyFuns)(unsigned, unsigned, unsigned);
static inline int clean_trim_read(int k) { return g_phyFuns[0x1ac/4](2+k,1,0)&0xffff; }
static void clean_trim_apply(void) {
    for (int k=0; k<2; k++) {
        clean_trim_own[k]=clean_trim_read(k);
        const int v=clean_trim_set[k], far=v-clean_trim_own[k];
        if (v && far>=-24 && far<=24) g_phyFuns[0x1a8/4](2+k,1,v);
        clean_trim_now[k]=clean_trim_read(k);
    }
}
// Dynamic power: only lowers the amplitude from tune.amp, never raises it above.
static const uint8_t clean_steps[]={32,24,16,12,8,6,4};
static int clean_dyn, clean_step, clean_want, clean_win_n, clean_win_ok, clean_miss_run, clean_amp=32;
static int64_t clean_hold;
static unsigned clean_changes;
static int clean_shift, clean_log, clean_prev=-1;   // launch shift in us; one TXR line per reply; previous data reply confirmed?
static uint8_t clean_bad[5];   // last rejected sync packet, bytes 1-4, and whether its UID bytes matched
static int clean_bad_idx;
// Per-channel share of confirmed data replies (0-255, smoothed), so data can avoid crowded channels.
static RTC_DATA_ATTR uint8_t clean_score[80], clean_seen[80], clean_skips[80];
static int clean_data_ch=-1, clean_avoid=0;   // no measured gain, off
static unsigned clean_resets, clean_moved, clean_restarts;   // 15 s resets, starts moved, messages started over
static int clean_misses;
static void clean_learn(bool acked) {      // once per data reply
    if (clean_data_ch<0) return;
    uint8_t *s=&clean_score[clean_data_ch];
    if (!clean_seen[clean_data_ch]) { clean_seen[clean_data_ch]=1; *s=191; }
    *s+=((acked ? 255 : 0)-*s)/8;
    clean_data_ch=-1;
}
static bool clean_crowded(int ch) {        // clearly worse than the average channel; every 4th visit still tries data
    int sum=0, n=0;
    if (!clean_avoid || ch<0 || ch>=80 || !clean_seen[ch]) return false;
    for (int i=0; i<80; i++) if (clean_seen[i]) { sum+=clean_score[i]; n++; }
    if (clean_score[ch]+38>=sum/n || ++clean_skips[ch]%4==0) return false;
    clean_moved++;
    return true;
}
static uint32_t clean_sh_n[2], clean_sh_hit[2], clean_sync_n, clean_sync_hit, clean_sync_ok, clean_sync_full;   // false-accept shadow: hard / soft, SYNC
static inline void clean_shadow(int ini, int expect, int soft) {
    if (ini < 0) return;
    clean_sh_n[soft]++;
    int x = (ini ^ expect) & 0x3fff;
    if (x > 0 && x < 1024) clean_sh_hit[soft]++;          // would pass with one of 1023 other seeds
}
static inline void clean_shadow_sync(unsigned b0, int ini, unsigned crc_hi) {
    if (ini < 0 || (b0 & 3) != 2) return;
    clean_sync_n++;
    unsigned x = ((unsigned)ini >> 8) ^ crc_hi;
    if (x > 0 && x < 64) clean_sync_hit++;                 // would pass the SYNC check with one of 63 other values
}
static int clean_acq_fails = 8, clean_synclock = 1; static unsigned clean_synclocks, clean_aq[5];
static int clean_sync14 = 1;   // locked: SYNC must carry the full 14-bit base seed (was 6 bits = 1/64 false accept)
static int clean_rssi_mid = 1; static int16_t clean_mid_rssi;
static int half_early=0;                   // the same for the half recording before a reply
static int clean_early=45;                 // capture starts this much earlier, us (TXEARLY)
static int clean_plan=7500; static int clean_plan_dual=11500;               // a reply is planned (and listening stops) when its SFD is this close, us
static int clean_lead=2200;                // radio setup starts this many us before launch
static int clean_fix=1; static int64_t clean_plain_time;     // weak-signal repair, last packet decoded without it
static unsigned clean_fix_tries, clean_fixed;
static volatile int clean_dump;      // send this many more recorded packets (failed ones, and every 8th good one)
static int clean_exact=1;              // 1: true capture start as time zero
static float clean_lat=178; static int64_t clean_aim;
static int clean_tune_once=1, clean_skip=1; static unsigned clean_skipped; static int64_t clean_t_plan, clean_t_tune;
// core 0 steps, us: 0 retune, 1 plan to wait, 2 loop start to plan, 3 wait overshoot, 4 wait for a free buffer, 5 capture to queued,
// 6 first filter stage; core 1: 7 whole decode, 8 of which second filter stage
static uint32_t clean_sum[9], clean_cnt[9]; static int clean_top[9];
static int clean_fs4=1, clean_fs4_now;     // tune 4 MHz below the channel: no multiplications in the first stage
static inline void clean_time(int k, int us) { clean_sum[k]+=us>0 ? us : 0; clean_cnt[k]++; if (us>clean_top[k]) clean_top[k]=us; }
static int clean_whole=1; static volatile int clean_last_whole;    // record whole packets; was the last queued job a whole one?
static unsigned clean_soft_tries, clean_softs;                     // packets rescued by the error correction
// Test only: add noise (rms per I and Q, in channel samples) and/or a burst of clean_burst_us at a random place, before decoding.
static int clean_noise, clean_burst_us, clean_down, clean_low = 1 << 20;      // down: make the samples weaker first, in bits; low: quietest recording (a slot without a packet)
static uint32_t clean_sig;      // clean_sig: mean |I|+|Q| before the noise
#include "esp_attr.h"
#define CLEAN_NT 1024
static int16_t *clean_nmem, *clean_ntab;       // a buffer of the slow rates: noise is for 250 and 500 Hz only. In slow memory it took up to 1.3 ms a packet
static uint32_t clean_rnd=0x12345678u;
static inline uint32_t clean_rand(void) { uint32_t r=clean_rnd; r^=r<<13; r^=r>>17; r^=r<<5; return clean_rnd=r; }
// The noise goes in after the channel filter, so it must look filtered too: white noise there would also have a part outside the channel, which
// the decoder folds in, and made every decoder look about 2 dB worse than it is. Same density inside the channel as white noise of `rms`.
static inline int clean_white(uint32_t k) {     // the k-th value, rms 147.8 (sum of four bytes)
    k=(k^clean_rnd)*0x9e3779b1u; k^=k>>15; k*=0x85ebca77u; k^=k>>13; k*=0xc2b2ae3du; k^=k>>16; return (int)((k&255)+(k>>8&255)+(k>>16&255)+(k>>24))-510;
}
static void clean_noise_table(int rms) {
    enum { H=15 }; float h[2*H+1], sum=0;       // low-pass at a quarter of 1.625 MS/s, Hann window
    for (int k=-H; k<=H; k++) { const float a=k ? sinf(1.5707963f*k)/(3.1415927f*k) : .5f; h[k+H]=a*(.5f+.5f*cosf(3.1415927f*k/(H+1))); sum+=h[k+H]; }
    clean_rand(); clean_ntab=clean_nmem;
    for (int i=0; i<CLEAN_NT; i++) {
        float v=0; for (int k=-H; k<=H; k++) if (k==0 || k&1) v+=h[k+H]*clean_white((uint32_t)(i+2*k)&(CLEAN_NT-1));
        v*=rms/(147.8f*sum); clean_ntab[i]=v>32767 ? 32767 : v<-32768 ? -32768 : (int16_t)lrintf(v);
    }
}
int dsps_add_s16_aes3(const int16_t *,const int16_t *,int16_t *,int,int,int,int,int);
static void clean_disturb(int16_t *x, int n) {
    static uint8_t turn;
    if (!(++turn&3)) {                                         // only for the answer to TXNOISE: every fourth recording is enough
        uint32_t s=0; for (int i=0; i<2*n; i+=32) s+=abs(x[i]);
        if ((int)(s*16/n) < clean_low) clean_low=(int)(s*16/n);
        clean_sig+=((int)(s*16/n)-(int)clean_sig)/16;          // mean |I|, (2n/32 values) * 16 / n
    }
    if (clean_down) for (int i=0; i<2*n; i++) x[i]=(int16_t)(x[i]>>clean_down);
    if (!clean_ntab || (!clean_noise && !clean_burst_us)) return;
    if (rp->slow) return;
    int b0=0, b1=n;
    if (clean_burst_us) { const int len=clean_burst_us*13/8; b0=(int)(clean_rand()%(3008+len))-len; b1=b0+len; if (b0<0) b0=0; if (b1>n) b1=n; }   // same odds for both methods
    unsigned from=0;
    for (int i=b0&~7, k=0; i<b1; i+=64, k++) {                 // half the table in one piece, then a new random place
        if (!(k&3)) from=clean_rand()%(CLEAN_NT/2/8)*8;
        const int m=n-i<64 ? n-i : 64;
        dsps_add_s16_aes3(x+2*i,clean_ntab+from+128*(k&3),x+2*i,2*m,1,1,1,0);
    }
}
static int64_t clean_launch;   // esp_timer time of the last reply
static int clean_fill_max, clean_dac_over, clean_fail_at=-1, clean_switch;   // cycles, cycles beyond 6 per sample, item
