// SPDX-License-Identifier: GPL-3.0-or-later
// Record a whole packet (about 1.93 ms at 16 MS/s) without a gap: the radio writes SRAM bank 2, then bank 1, while core 0 already
// filters the first half. Work memory is in bank 0. Switching scheme after ESP-SDR's ring_capture.c / h0m3us3r's eSpDR.
#pragma once
#define WHOLE_B1 ((uint32_t *)0x3fcc0000u)
#define WHOLE_S1 ((int16_t *)0x3fcb0000u)          // one half at 4 MS/s plus filter history, 16.8 KB
#define WHOLE_Q  ((int16_t *)0x3fcb4200u)          // whole packet at 1.625 MS/s, 13.2 KB, ends below WAVES
#define WHOLE_SPEC 0x3fcb7600u                      // symbol spectra for the error correction, 22 x 64 words, 5.6 KB
enum { WHOLE_SWITCH=15700, WHOLE_GUARD=600, WHOLE_STOP=30800, WHOLE_LIMIT=32000, WHOLE_MAXQ=3300 };
#define WHOLE_MARK 0xa5a0055au
static struct { unsigned ok, fail[8]; int w0, end, stop, us_a, us_wait, us_all; } whole_st;
static inline int IRAM_ATTR whole_total(void) { const int i=REG_READ(0x60033d60u)&0x3fff; return i<WHOLE_SWITCH ? i+16384 : i; }   // after the switch
static int IRAM_ATTR whole_find(const uint32_t *p, bool marked_first) {       // boundary between marker words and data
    int lo=0, hi=WHOLE_GUARD-1;
    if ((p[WHOLE_SWITCH]==WHOLE_MARK)!=marked_first || (p[WHOLE_SWITCH+hi]==WHOLE_MARK)==marked_first) return -1;
    while (lo<hi) { const int mid=(lo+hi)/2; if ((p[WHOLE_SWITCH+mid]==WHOLE_MARK)==marked_first) lo=mid+1; else hi=mid; }
    return WHOLE_SWITCH+lo;
}
static bool whole_fast; static elrs_fast_t whole_g; static elrs_vec23_t whole_f; static int whole_first, whole_end;      // second half, still to be filtered by core 1
static int whole_finish(void) {                                     // core 1
    int out;
    if (whole_fast) { fast_part(&whole_g,WHOLE_S1,whole_first,whole_end,WHOLE_Q,WHOLE_MAXQ); out=whole_g.out; }
    else { while (elrs_vec_stage23_part(&whole_f,WHOLE_S1,whole_first,whole_end,WHOLE_Q,WHOLE_MAXQ)) {} out=whole_f.out; }
    if (elrs_mirror) elrs_mirror16(WHOLE_Q,out);
    return out;
}
// Always inlined into the main loop, in flash: tested that way, and IRAM has no room for it.
static inline __attribute__((always_inline)) bool clean_capture_whole(void) {
    prepare_rx();
    if (!gain_applied) { whole_st.fail[0]++; return false; }
    uint32_t *const a=IQ_BUFFER, *const b=WHOLE_B1;
    for (int k=0; k<WHOLE_GUARD; k++) a[WHOLE_SWITCH+k]=b[WHOLE_SWITCH+k]=WHOLE_MARK;
    rx_filter_apply();
    const uint32_t owner=REG_READ(SRAM_OWNER_REG), ctrl=0x24000u|(1u<<16);
    REG_WRITE(COMBO_ADC_REG,0);
    REG_WRITE(0x60033d90,0x000c2040u);
    REG_WRITE(SRAM_OWNER_REG,(owner&~15u)|4u);
    REG_WRITE(COMBO_ADC_REG,ctrl);
    const int64_t t0=combo_adc_time=esp_timer_get_time();
    REG_WRITE(COMBO_ADC_REG,ctrl|0x80000000u);
    whole_st.w0=REG_READ(0x60033d60u)&0x3fff;
    int why=1, total=0; bool running=true;
#define WHOLE_CHECK() do { if (running && (total=whole_total())>=WHOLE_STOP) { REG_WRITE(COMBO_ADC_REG,0); REG_WRITE(SRAM_OWNER_REG,owner); \
        whole_st.stop=total; running=false; } } while (0)
    core_nap(t0+(WHOLE_SWITCH-400)/16);                             // nothing to do until the memory switch
    while ((int)(REG_READ(0x60033d60u)&0x3fff)<WHOLE_SWITCH-400) if (esp_timer_get_time()-t0>1100) goto fail;
    portDISABLE_INTERRUPTS();
    while ((int)(REG_READ(0x60033d60u)&0x3fff)<WHOLE_SWITCH+24) {}
    REG_WRITE(SRAM_OWNER_REG,(owner&~15u)|2u);
    esp_rom_delay_us(1);
    portENABLE_INTERRUPTS();
    if (clean_rssi_mid) clean_mid_rssi = (int16_t)phy_get_rssi();   // during the packet
    const int end=whole_st.end=whole_find(a,false); why=2;
    if (end<0) goto fail;
    static int16_t state[16] __attribute__((aligned(16)));
    memset(state,0,sizeof state); const bool fast=whole_fast=elrs_fast!=0;
    const int a4=end&~3, a8=end&~7; elrs_vec23_t f; elrs_fast_t g;
    const int64_t w=esp_timer_get_time();
    while (uxQueueMessagesWaiting(dual_free)<2) { WHOLE_CHECK(); if (esp_timer_get_time()-t0>3500) { why=3; goto fail; } }
    { int x; xQueueReceive(dual_free,&x,0); xQueueReceive(dual_free,&x,0); }
    whole_st.us_wait=(int)(esp_timer_get_time()-w);
    if (fast) {
        for (int k=0; k<a8/8; k+=256) { fast_first(a+8*k,WHOLE_S1+2*k,a8/8-k<256 ? a8/8-k : 256,state); WHOLE_CHECK(); }
        fast_start(&g); g.max=WHOLE_MAXQ;
        while (g.at+8<=a8/8 && fast_part(&g,WHOLE_S1,0,a8/8,WHOLE_Q,200)) WHOLE_CHECK();
    } else {
        for (int k=0; k<a4/4; k+=512) {                                // the first output has no history: sample 0 is at index 1
            elrs_vec_stage1_part(a+4*k,WHOLE_S1+2*k,a4/4-k<512 ? a4/4-k : 512,state);
            WHOLE_CHECK();
        }
        elrs_vec23_start(&f);
        while (elrs_vec_stage23_part(&f,WHOLE_S1+2,0,a4/4-1,WHOLE_Q,100)) WHOLE_CHECK();
    }
    whole_st.us_a=(int)(esp_timer_get_time()-t0);
    if (running) core_nap(t0+WHOLE_STOP/16);                        // awake again 25 us before; the recording may go on for 75 us after
    while (running) { WHOLE_CHECK(); if (esp_timer_get_time()-t0>2500) { why=4; goto tokens; } }
    if (total>WHOLE_LIMIT) { why=5; goto tokens; }
    if (whole_find(b,true)!=end) { why=6; goto tokens; }
    // second half: keep the samples the filter still needs, then the block split between the banks, then bank 1 in two pieces
    if (fast) {
        const int keep=fast_need(&g), have=a8/8-keep;
        memmove(WHOLE_S1,WHOLE_S1+2*keep,(size_t)have*4);
        int16_t *o=WHOLE_S1+2*have;
        uint32_t mid[8] __attribute__((aligned(16)));
        for (int k=0; k<8; k++) mid[k]=a8+k<end ? a[a8+k] : b[a8+k];
        fast_first(mid,o,1,state); o+=2;
        const int n1=(16384-a8-8)/8, n2=(total-16384-32)/8;
        fast_first(b+a8+8,o,n1,state); o+=2*n1;
        fast_first(b,o,n2,state); o+=2*n2;
        whole_first=keep; whole_end=keep+(int)(o-WHOLE_S1)/2; whole_g=g;
    } else
    {
        const int keep=elrs_vec23_need(&f), have=a4/4-1-keep;
        memmove(WHOLE_S1,WHOLE_S1+2+2*keep,(size_t)have*4);
        int16_t *o=WHOLE_S1+2*have;
        uint32_t mid[4] __attribute__((aligned(16)));
        for (int k=0; k<4; k++) mid[k]=a4+k<end ? a[a4+k] : b[a4+k];
        elrs_vec_stage1_part(mid,o,1,state); o+=2;
        const int n1=(16384-a4-4)/4, n2=(total-16384-32)/4;
        elrs_vec_stage1_part(b+a4+4,o,n1,state); o+=2*n1;
        elrs_vec_stage1_part(b,o,n2,state); o+=2*n2;
        whole_first=keep; whole_end=keep+(int)(o-WHOLE_S1)/2; whole_f=f;
    }
    rx_filter_restore();
    whole_st.ok++; whole_st.us_all=(int)(esp_timer_get_time()-t0);
    return true;
tokens:
    { int x=0; xQueueSend(dual_free,&x,0); x=1; xQueueSend(dual_free,&x,0); }
fail:
    REG_WRITE(COMBO_ADC_REG,0); REG_WRITE(SRAM_OWNER_REG,owner); rx_filter_restore();
    whole_st.fail[why]++;
    return false;
}
