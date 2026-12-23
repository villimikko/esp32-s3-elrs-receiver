// SPDX-License-Identifier: GPL-3.0-or-later
// ELRS 2.4 GHz LoRa (SX128x, SF5/SF6, Long-Interleaving 4/6 or 4/8, implicit header)
// receiver for one 16 MS/s int8 IQ burst (ESP-SDR CAP16 layout: I, -Q).
// Portable C99, fixed buffers, no malloc: runs on a PC and on the ESP32.
#ifndef ELRS_LORA_H
#define ELRS_LORA_H
#include <stdint.h>
#include <stdbool.h>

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

// ELRS mirrors its LoRa signal (inverted I/Q) for the binding phrases whose last UID byte is odd. This decoder was made for that kind;
// elrs_mirror turns the filtered signal of the other kind around.
extern bool elrs_mirror;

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
int elrs_lora_channelise(const int8_t *iq, int n, float chan_offset_hz, bool inverted_iq, void *dst);
// Two-part filter for balancing cores: stage 1 (mix, /4) to int16 I/Q pairs (n/4 + 1 pairs max), then stages 2+3
// into a channel buffer. stage1 + stage23 matches elrs_lora_channelise() up to int16 rounding.
int elrs_lora_stage1_words(const uint32_t *words, int n, float chan_offset_hz, bool inverted_iq, int16_t *dst);
int elrs_lora_stage23(const int16_t *s1, int m, void *dst);
// Same from raw ESP-SDR dump words (skips pack_iq8): I = bits 2..9, -Q = bits 12..19.
int elrs_lora_channelise_words(const uint32_t *words, int n, float chan_offset_hz, bool inverted_iq, void *dst);
int elrs_lora_decode_timed_ch(const void *ch, int ny, float chan_offset_hz, const elrs_lora_cfg_t *cfg,
                              int t_fix, int win, elrs_lora_decode_t *out);
int elrs_lora_decode_again_ch(const void *ch, int ny, float chan_offset_hz, const elrs_lora_cfg_t *cfg,
                              int t_fix, int win, elrs_lora_decode_t *out);      // directly after elrs_lora_decode_timed_ch on the same buffer
extern int (*elrs_lora_core_id)(void);

// Input in two pieces (heap fragmentation): samples [split, n) come from hi. NULL = one buffer.
void elrs_lora_set_split(const int8_t *hi, int split);

// Quick per-channel energy screen: fills power[] for nch channels at offsets[] (Hz).
void elrs_lora_band_power(const int8_t *iq, int n, const float *offsets, int nch, float *power, float *noise);

// ELRS OTA4 helpers
int      elrs_lora_weak_fix(const elrs_lora_cfg_t *cfg, uint16_t expect, elrs_lora_decode_t *out);
uint16_t elrs_crc14(const uint8_t *data, int len, uint16_t init);
int      elrs_ota4_solve_init(const uint8_t pkt[8]);          // 14-bit effective CRC init, -1 if none
// Tail repair for bursts that end before the last systematic bits (SF6 at 250 Hz): try the
// 2^miss_bits values (miss_bits <= 4) against the expected 14-bit CRC init. Returns 1 if fixed.
int      elrs_ota4_fix_tail(uint8_t pkt[8], int miss_bits, uint16_t expect_init);
void     elrs_ota4_channels(const uint8_t pkt[8], uint16_t ch10[4]);

// Static working memory in bytes (for the report)
int elrs_lora_static_bytes(void);

#endif
