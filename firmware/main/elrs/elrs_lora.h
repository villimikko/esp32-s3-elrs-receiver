// SPDX-License-Identifier: GPL-3.0-or-later
// ELRS 2.4 GHz LoRa (SX128x, SF5/SF6, Long-Interleaving 4/6 or 4/8, implicit header)
// receiver for one 16 MS/s int8 IQ burst (ESP-SDR CAP16 layout: I, -Q).
// Portable C99, fixed buffers, no malloc: runs on a PC and on the ESP32.
#ifndef ELRS_LORA_H
#define ELRS_LORA_H
#include <stdint.h>
#include <stdbool.h>
void elrs_lora_fft_init(void);          // S3 only: the table of the int16 FFT, 256 bytes; once at start

#define ELRS_FS_IN        16000000.0f
#define ELRS_BW           812500.0f
#define ELRS_MAX_IN       16384
#ifndef ELRS_MAX_CH_SAMP
#define ELRS_MAX_CH_SAMP  1700           // 16384 * 13 / 128 + margin (ring builds raise it)
#endif
#define ELRS_MAX_DECODES  4

typedef struct {
    uint8_t  sf;          // 5 or 6
    uint8_t  cr;          // 6 (LI 4/6) or 8 (LI 4/8)
    uint8_t  nbytes;      // 8 for OTA4
    bool     inverted_iq;
    int      search_lo, search_hi;   // SFD search window in 1.625 MS/s samples; hi <= 0 = whole burst
    bool     sfd_only;    // accept SFDs whose payload does not fit in the burst (timing only)
} elrs_lora_cfg_t;

typedef struct {
    float    chan_offset_hz;
    int      t_sfd;              // sample index (1.625 MS/s) of SFD start
    float    score;
    uint8_t  payload[16];
    bool     have_payload;       // all systematic planes captured
    int      parity_ok, parity_total;
    int      nsym;               // data symbols demodulated
    int      miss_bits;          // systematic bits not captured (payload has them as 0 before whitening)
    int      kfix;               // combined CFO/timing bin offset from the fixed upchirps
} elrs_lora_decode_t;

typedef struct {
    uint32_t us_ddc, us_search, us_demod, us_total;   // filled by the caller's timer hook
} elrs_lora_timing_t;

// Optional timer hook (microseconds), set by platform code. NULL = no timing.
extern uint32_t (*elrs_lora_now_us)(void);

// Decode one channel of one burst. iq points at n interleaved int8 pairs (I, -Q).
// Returns number of decodes written (0..ELRS_MAX_DECODES).
int elrs_lora_decode_channel(const int8_t *iq, int n, float chan_offset_hz,
                             const elrs_lora_cfg_t *cfg, elrs_lora_decode_t *out, int max_out,
                             elrs_lora_timing_t *timing);

// Decode with known timing: t_fix is the expected start (1.625 MS/s samples, may be negative)
// of the first fixed upchirp after the SFD; the symbol timing is searched in t_fix +- win.
// Needs only the fixed upchirps and data symbols in the burst (no preamble or SFD), so an SF6
// packet fits in one 1.024 ms burst. Returns 1 if a decode was written.
int elrs_lora_decode_timed(const int8_t *iq, int n, float chan_offset_hz, const elrs_lora_cfg_t *cfg,
                           int t_fix, int win, elrs_lora_decode_t *out, elrs_lora_timing_t *timing);

// Re-run the timing search of the last elrs_lora_decode_timed() burst with another window (no new DDC).
int elrs_lora_retime(float chan_offset_hz, const elrs_lora_cfg_t *cfg, int t_fix, int win, elrs_lora_decode_t *out);

// Split pipeline (float build only): channelise into dst (elrs_lora_ch_bytes() bytes) on one core, then
// run the timed search/demod on that buffer on another core. elrs_lora_core_id: optional hook returning the
// current core (0/1) so each core uses its own FFT scratch.
int elrs_lora_ch_bytes(void);
// ELRS mirrors its LoRa signal (inverted I/Q) for about half of all binding phrases: those with an odd last UID byte. This decoder was made for
// that kind. For the others set elrs_mirror: every filtered channel is then mirrored before decoding. FLRC is never mirrored.
extern bool elrs_mirror;
void elrs_mirror16(int16_t *iq, int n);      // Q -> -Q
int elrs_lora_channelise(const int8_t *iq, int n, float chan_offset_hz, bool inverted_iq, void *dst);
// Two-part filter for balancing cores: stage 1 (mix, /4) to int16 I/Q pairs (n/4 + 1 pairs max), then stages 2+3
// into a channel buffer. stage1 + stage23 matches elrs_lora_channelise() up to int16 rounding.
int elrs_lora_stage1_words(const uint32_t *words, int n, float chan_offset_hz, bool inverted_iq, int16_t *dst);
int elrs_lora_stage23(const int16_t *s1, int m, void *dst);
// S3 SIMD fork: int16 channel buffer + int16 SIMD timed search
int elrs_lora_stage1_words_simd(const uint32_t *words, int n, float chan_offset_hz, bool inverted_iq, int16_t *dst);
int elrs_lora_stage23_q16(const int16_t *s1, int m, int16_t *dst, void *fscratch);
int elrs_lora_decode_timed_q16(const int16_t *ch, int ny, float chan_offset_hz, const elrs_lora_cfg_t *cfg, int t_fix, int win, elrs_lora_decode_t *out);
// Same from raw ESP-SDR dump words (skips pack_iq8): I = bits 2..9, -Q = bits 12..19.
int elrs_lora_channelise_words(const uint32_t *words, int n, float chan_offset_hz, bool inverted_iq, void *dst);
int elrs_lora_decode_timed_ch(const void *ch, int ny, float chan_offset_hz, const elrs_lora_cfg_t *cfg,
                              int t_fix, int win, elrs_lora_decode_t *out);
extern int (*elrs_lora_core_id)(void);

// Input in two pieces (heap fragmentation): samples [split, n) come from hi. NULL = one buffer.
void elrs_lora_set_split(const int8_t *hi, int split);

// Quick per-channel energy screen: fills power[] for nch channels at offsets[] (Hz).
void elrs_lora_band_power(const int8_t *iq, int n, const float *offsets, int nch, float *power, float *noise);

// ELRS OTA4 helpers
int      elrs_lora_weak_fix(const elrs_lora_cfg_t *cfg, uint16_t expect, elrs_lora_decode_t *out);
int elrs_lora_stage1_words_fs4(const uint32_t *words, int n, int16_t *dst);
extern int elrs_simd_dechirp, elrs_simd_dechirp_ok;
int elrs_lora_stage1_auto(const uint32_t *words, int n, int16_t *dst);
int elrs_lora_stage23_auto(const int16_t *s1, int m, int16_t *dst, void *fscratch);
extern int elrs_vec_ddc, elrs_vec_s1_diff, elrs_vec_s23_permille;
// The lighter filters: 16 -> 2 -> 1.625 MS/s (fast_ddc.h). elrs_fast: 1 use them at 250 and 500 Hz.
typedef struct { int at, ph, out, max; } elrs_fast_t;
extern int elrs_fast;
void fast_init(void); void fast_start(elrs_fast_t *f); int fast_need(const elrs_fast_t *f);
bool fast_part(elrs_fast_t *f, const int16_t *s1, int first, int end, int16_t *dst, int max);
void s3_fast_s1(const uint32_t *w, int16_t *out, int n, int16_t *state, const int16_t *tab);
void fast_first(const uint32_t *w, int16_t *out, int n, int16_t *state);      // n outputs from 8 samples each; state: 16 values, zero at the start
void elrs_vec_stage23_check(int16_t *s1, int16_t *dst, void *fscratch);
extern int elrs_bench[6];
typedef struct { int n0, p, out, max; } elrs_vec23_t;
void elrs_vec23_start(elrs_vec23_t *f);
int elrs_vec23_need(const elrs_vec23_t *f);
bool elrs_vec_stage23_part(elrs_vec23_t *f, const int16_t *s1, int first, int end, int16_t *dst, int max);
void elrs_vec_stage1_part(const uint32_t *w, int16_t *out, int n, int16_t *state);
extern int32_t *soft_store; extern int soft_n;
extern int elrs_list, elrs_list_ref_ok, elrs_list_dmax; extern uint16_t elrs_list_ref[4];
extern unsigned elrs_list_tries, elrs_list_ok, elrs_list_implaus, elrs_list_shadow_n, elrs_list_shadow_hit;
void elrs_ota4_channels(const uint8_t pkt[8], uint16_t ch10[4]);
int elrs_lora_soft_fix(const int16_t *ch, int ny, const elrs_lora_cfg_t *cfg, uint16_t expect, elrs_lora_decode_t *out);
void elrs_dsp_bench(const uint32_t *words, int n, int16_t *d1);
uint16_t elrs_crc14(const uint8_t *data, int len, uint16_t init);
int      elrs_ota4_solve_init(const uint8_t pkt[8]);          // 14-bit effective CRC init, -1 if none
// Tail repair for bursts that end before the last systematic bits (SF6 at 250 Hz): try the
// 2^miss_bits values (miss_bits <= 4) against the expected 14-bit CRC init. Returns 1 if fixed.
int      elrs_ota4_fix_tail(uint8_t pkt[8], int miss_bits, uint16_t expect_init);
void     elrs_ota4_channels(const uint8_t pkt[8], uint16_t ch10[4]);

// Static working memory in bytes (for the report)
int elrs_lora_static_bytes(void);

#endif
