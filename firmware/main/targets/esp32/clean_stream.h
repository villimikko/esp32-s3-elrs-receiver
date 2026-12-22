// SPDX-License-Identifier: GPL-3.0-or-later
// Record packets of any length for the slow and full-resolution LoRa rates and FLRC. The radio fills SRAM banks 2 and 1 in turn; core 0 filters each
// bank to 1.625 MS/s as soon as the radio has moved on. Every bank change comes 1000 samples earlier than the one before, so the
// radio never overwrites samples that are not filtered yet. Bank 0 holds the result. After clean_whole.h.
#pragma once
#define SLOW_MEM 0x3fcbe400u                            // end of bank 0; at these rates the chirp table (WAVES) is not in memory
#include "elrs_slow.h"
#define FLRC_WORK ((flrc_work_t *)0x3fcb7000u)          // FLRC recordings are short, so the second half of bank 0 is free
#define FLRC_ATTR IRAM_ATTR
#include "elrs_flrc.h"
#define STREAM_Q  ((int16_t *)0x3fcb0000u)              // result, up to SLOW_MEM
enum { STREAM_MAXQ=0xe400/4, STREAM_STEP=1000, STREAM_RING=512, STREAM_KEEP=64 };
static struct { unsigned ok, fail[8]; int us_all, late_min, turns; } stream_st;
static float stream_score;
// Core 0 runs the first filter (16 -> 4 MS/s) into a small ring, core 1 the second (-> 1.625 MS/s) while the recording goes on, then it decodes.
// The ring's first KEEP pairs are repeated behind its end, so the second filter always reads one piece.
// Two recordings can be in the works: with the large ring core 0 records the next packet while core 1 is still busy with the last one.
typedef struct { volatile unsigned in, out; volatile int end; volatile bool fin; unsigned start; int want, late; int64_t t0; int16_t rssi, snr_q4; } stream_ctx_t;
// in: pairs written, out: oldest still needed, start: ring position of pair 0; end: 0 running, 1 complete, -1 failed; fin: core 1 needs nothing more
static stream_ctx_t stream_c[2]={{.fin=true},{.fin=true}}; static int stream_cur, stream_want;
enum { STREAM_BIG=8192, STREAM_PIPE=STREAM_MAXQ-STREAM_BIG-STREAM_KEEP };      // large ring at the end of the memory; what is left for the result is enough for 333 and 150 Hz
#define STREAM_BIG_RING (STREAM_Q+2*STREAM_PIPE)
static int16_t stream_small[2*(STREAM_RING+STREAM_KEEP)] __attribute__((aligned(16)));
static int16_t *stream_ring=stream_small; static unsigned stream_size=STREAM_RING;
static int16_t stream_state[8] __attribute__((aligned(16))); static bool stream_begun; static uint32_t stream_cyc[3], stream_cost[3];      // time in filter 1, filter 2, waiting for room
static void IRAM_ATTR stream_feed(const uint32_t *w, int blocks) {       // core 0; blocks of 4 samples, 16-byte aligned
    stream_ctx_t *const c=&stream_c[stream_cur], *const o=&stream_c[!stream_cur];
    if (!stream_begun && blocks>0) { int16_t skip[2]; elrs_vec_stage1_part(w,skip,1,stream_state); w+=4; blocks--; stream_begun=true; }      // no history yet
    while (blocks>0) {
        const unsigned pos=c->start+c->in, at=pos&(stream_size-1); int n=stream_size-at, room; uint32_t waited=0;
        while ((room=(int)(stream_size-(pos-(o->fin ? c->start+c->out : o->start+o->out))))<32) { if (!waited) waited=esp_cpu_get_cycle_count()|1; }
        if (waited) stream_cyc[2]+=esp_cpu_get_cycle_count()-waited;
        if (n>blocks) n=blocks;
        if (n>room) n=room;
        if (n>128) n=128;
        const uint32_t c0=esp_cpu_get_cycle_count(); elrs_vec_stage1_part(w,stream_ring+2*at,n,stream_state); stream_cyc[0]+=esp_cpu_get_cycle_count()-c0;
        if (at<STREAM_KEEP) memcpy(stream_ring+2*(stream_size+at),stream_ring+2*at,(size_t)(at+n>STREAM_KEEP ? STREAM_KEEP-at : n)*4);
        __asm__ volatile("memw" ::: "memory");
        c->in+=n; w+=4*n; blocks-=n;
    }
}
static int IRAM_ATTR stream_filter(stream_ctx_t *c) {                    // core 1; returns the number of samples, 0 if the recording failed
    elrs_vec23_t f; elrs_vec23_start(&f); f.max=c->want; bool ok=true; stream_cyc[1]=0;
    while (f.out<f.max) {
        const int in=c->in, need=elrs_vec23_need(&f); __asm__ volatile("memw" ::: "memory");
        c->out=need;
        if (in-need<44) { if (c->end<0) { ok=false; break; } if (c->end>0 && (int)c->in==in) break; continue; }
        const int base=(int)(((c->start+need)&~(stream_size-1))-c->start), top=base+(int)stream_size+STREAM_KEEP;       // pair number at the ring's first place, end of the repeat
        const uint32_t c0=esp_cpu_get_cycle_count(); elrs_vec_stage23_part(&f,stream_ring,base,in<top ? in : top,STREAM_Q,8); stream_cyc[1]+=esp_cpu_get_cycle_count()-c0;
    }
    while (!c->end) {}                                                   // time and level are written by then
    __asm__ volatile("memw" ::: "memory"); c->fin=true; stream_cost[1]=stream_cyc[1];
    return ok && c->end>0 ? f.out : 0;
}
static inline int IRAM_ATTR stream_at(void) { return REG_READ(0x60033d60u)&0x3fff; }
static int IRAM_ATTR stream_edge(const uint32_t *p, int at) {            // samples, then marker words: where do the marker words start?
    int lo=0, hi=WHOLE_GUARD-1;
    if (p[at]==WHOLE_MARK || p[at+hi]!=WHOLE_MARK) return -1;
    while (lo<hi) { const int mid=(lo+hi)/2; if (p[at+mid]!=WHOLE_MARK) lo=mid+1; else hi=mid; }
    return at+lo;
}
static void stream_mark(uint32_t *p, int at) { for (int k=0; k<WHOLE_GUARD; k++) p[at+k]=WHOLE_MARK; }
// Records for `want` samples of STREAM_Q; core 1 must be in stream_filter(). Returns false on failure.
enum { STREAM_MID=2048, STREAM_MIDQ=1024 };                 // the ring for FLRC, right after its short result; FLRC_WORK is behind it
static void stream_start(int want, int ctx, int big) {      // big: 0 small ring, 1 large, 2 FLRC. The size changes only while core 1 is idle
    const int most=big==2 ? STREAM_MIDQ : big ? STREAM_PIPE : STREAM_MAXQ; stream_ctx_t *const c=&stream_c[ctx], *const o=&stream_c[!ctx]; const unsigned next=(o->start+o->in+15)&~15u;
    stream_want=want>most ? most : want; stream_cur=ctx; stream_begun=false; memset(stream_state,0,16); stream_cost[0]=stream_cyc[0]; stream_cyc[0]=0;
    stream_ring=big==2 ? STREAM_Q+2*STREAM_MIDQ : big ? STREAM_BIG_RING : stream_small; stream_size=big==2 ? STREAM_MID : big ? STREAM_BIG : STREAM_RING; stream_cost[2]=stream_cyc[2]; stream_cyc[2]=0;
    c->want=stream_want; c->in=c->out=0; c->end=0; c->start=next; __asm__ volatile("memw" ::: "memory"); c->fin=false;
}
// Always inlined into the main loop, in flash: tested that way, and IRAM has no room for it.
static inline __attribute__((always_inline)) bool stream_capture(void) {
    prepare_rx();
    if (!gain_applied) { stream_st.fail[0]++; return false; }
    const int total=stream_want*128/13+200;                                     // samples at 16 MS/s, with the filter's tail
    uint32_t *const bank[2]={IQ_BUFFER,WHOLE_B1}; static const uint32_t own[2]={4u,2u};
    // First bank change: placed so that the last one comes about 10000 samples before the end. Then core 0 has caught up when the recording stops.
    int at=WHOLE_SWITCH;
    if (total>WHOLE_SWITCH+10000) { const int step=16384-STREAM_STEP, a=(total-10000)%step; if (a-(total-10000)/step*STREAM_STEP>2000) at=a; }
    stream_mark(bank[0],at); stream_mark(bank[1],at-STREAM_STEP);
    rx_filter_apply();
    const uint32_t owner=REG_READ(SRAM_OWNER_REG), ctrl=0x24000u|(1u<<16);
    REG_WRITE(COMBO_ADC_REG,0);
    REG_WRITE(0x60033d90,0x000c2040u);
    REG_WRITE(SRAM_OWNER_REG,(owner&~15u)|own[0]);
    REG_WRITE(COMBO_ADC_REG,ctrl);
    const int64_t t0=combo_adc_time=esp_timer_get_time();
    REG_WRITE(COMBO_ADC_REG,ctrl|0x80000000u);
    int why=1, from=0, done=0, late=1<<20; uint32_t part[4] __attribute__((aligned(16))); int held=0;       // held: 0-3 samples of a split block
    for (int turn=0;;turn++, at-=STREAM_STEP) {
        uint32_t *const p=bank[turn&1];
        const int left=total-done, turn_len=16384-from+at;               // first turn: from 0, no wrap
        const bool last=turn ? left<=turn_len-400 : left<=at-400;
        int end;
        if (last) {                                                      // stop inside this turn
            const int64_t stop=t0+(total+48)/16+3;
            if ((int)(esp_timer_get_time()-t0)*16>(turn ? done+16000 : 16000)) { why=2; goto fail; }     // the radio comes round again
            while (esp_timer_get_time()<stop) {}
            REG_WRITE(COMBO_ADC_REG,0); REG_WRITE(SRAM_OWNER_REG,owner);
            end=from+left; if (turn && end>=16384) end-=16384;
        } else {
            if (turn) { while (stream_at()>=from-64) if (esp_timer_get_time()-t0>12000) goto fail; }        // wait for the wrap
            else { while (esp_timer_get_time()-t0<40 || stream_at()>at-400) if (esp_timer_get_time()-t0>200) goto fail; }    // the counter still shows the last recording's end
            const int here=stream_at(); if (at-here<late) late=at-here;
            if (here>at-60 || (int)(esp_timer_get_time()-t0)*16>done+(turn ? turn_len : at)) { why=3; goto fail; }      // a whole lap late looks like on time
            while (stream_at()<at-300) if (esp_timer_get_time()-t0>12000) goto fail;
            if (clean_rssi_mid && turn==1) clean_mid_rssi=(int16_t)phy_get_rssi();
            portDISABLE_INTERRUPTS();
            while (stream_at()<at+24) {}
            REG_WRITE(SRAM_OWNER_REG,(owner&~15u)|own[~turn&1]);
            esp_rom_delay_us(1);
            portENABLE_INTERRUPTS();
            end=stream_edge(p,at);
            if (end<0) { why=4; goto fail; }
        }
        // the samples of this turn: [from,16384) and [0,end), or [from,end)
        int a=from;
        if (held) { while (a&3) part[held++]=p[a++]; stream_feed(part,1); held=0; }
        const bool wrapped=turn && end<=from;
        if (wrapped) { stream_feed(p+a,(16384-a)/4); a=0; }
        stream_feed(p+a,(end-a)/4); a+=(end-a)&~3;
        if (last) break;
        while (a<end) part[held++]=p[a++];
        done+=wrapped ? 16384-from+end : end-from;
        stream_mark(p,at-2*STREAM_STEP);        // for its next use; everything here is filtered
        from=end; stream_st.turns=turn+1;
    }
    rx_filter_restore();
    stream_st.ok++; stream_st.late_min=late; stream_st.us_all=(int)(esp_timer_get_time()-t0);
    return true;
fail:
    REG_WRITE(COMBO_ADC_REG,0); REG_WRITE(SRAM_OWNER_REG,owner); rx_filter_restore();
    stream_st.fail[why]++;
    return false;
}

// 13-byte packets ("Full" rates): check the 16-bit CRC, then rewrite as the 8-byte packet that carries the same meaning, so the rest of the
// receiver needs only one format. Channels 5-12 and the transmit power are left out. nonce: expected slot number, -1 = accept SYNC only.
static bool stream_full(const uint8_t *p, unsigned base16, unsigned base14, int nonce, uint8_t q[8]) {
    const unsigned type=p[0]&3, init=slow_crc16_init(p);
    if (!(type==2 && init==base16) && !(nonce>=0 && type!=2 && init==(base16^(unsigned)nonce))) return false;
    memset(q,0,8);
    if (type==2) memcpy(q+1,p+1,6);
    else if (type==1) q[1]=(uint8_t)(p[0]>>3 | (p[0]>>2&1)<<7);
    else { memcpy(q+1,p+1,5); q[6]=(uint8_t)((p[0]&128) | (p[0]>>2&1)<<6); }
    q[0]=(uint8_t)type;
    const unsigned c=elrs_crc14(q,7,(uint16_t)(type==2 ? base14 : base14^(unsigned)nonce));
    q[0]|=(uint8_t)((c>>8)<<2); q[7]=(uint8_t)c;
    return true;
}
