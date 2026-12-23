// SPDX-License-Identifier: GPL-3.0-or-later
// Replies at the slow and full-resolution LoRa rates and in FLRC. The samples are made in SRAM bank 1 just before the reply; the packet before it is not received for that.
// LoRa: one full chirp in the table, played one symbol at a time with a short gap for the copy. FLRC: the whole packet in one go.
#pragma once
#define ELRS_FLRC_WAVE
#include "elrs_wave.h"
enum { SLOW_NS5=800, SLOW_NS7=4400, SLOW_NS8=9600, SLOW_TAPER=64, WAVE_BANK=16384 };       // samples per symbol, of 1575, 6302 and 12603
#define WAVE_TAB (rp->slow==2 ? (uint32_t *)SLOW_MEM : CLEAN_BANK1+WAVE_BANK-WAVE_TURN)       // an FLRC packet fills the whole bank
static int16_t slow_codes[WAVE_CODES]; static int slow_len; static int slow_prep_us, slow_copy_max;
static volatile uint32_t flrc_key; static volatile bool flrc_key_ok; static volatile float flrc_shift;    // CRC-24 of zeros and the sender's carrier offset, from received packets
static int slow_lead(void) { return rp->slow==2 ? flrc_lead : rp->sf==8 ? 3500 : rp->sf==5 ? 2200 : 3000; }     // us before the reply: samples and radio setup
static void slow_learn(const flrc_out_t *f) {                            // core 1, after a valid packet
    flrc_key=flrc_crc24(f->p,8,0)^((uint32_t)f->p[8]<<16|f->p[9]<<8|f->p[10]); flrc_key_ok=true;
    const float c=f->cfo>0 ? f->cfo-325000 : f->cfo;                     // the measurement repeats every 325 kHz; transmitters are around -150
    flrc_shift=flrc_shift==0 ? c : flrc_shift+(c-flrc_shift)*.05f;
}
static void slow_window(uint32_t *d, int len) {
    for (int k=0; k<SLOW_TAPER; k++) { d[k]=clean_scale(d[k],clean_win[k]); d[len-1-k]=clean_scale(d[len-1-k],clean_win[k]); }
}
// Full resolution: 13 bytes, 10 of them data. Made from the 8-byte packet that telemetry.h prepared.
static void slow_full(const uint8_t q[8], int32_t slot, uint8_t p[13]) {
    const unsigned type=q[0]&3, part=q[1]&31; memset(p,0,13);
    p[0]=(uint8_t)(type | (q[1]>>7)<<2 | part<<3);
    if (type==1) data_part(part,10,p+1);
    else memcpy(p+1,q+2,4);                                               // link statistics
    const uint16_t c=slow_crc16(p,11,(uint16_t)(dual.base16^(unsigned)(slot&255))); p[11]=(uint8_t)c; p[12]=(uint8_t)(c>>8);
}
static unsigned turn_made;
static uint32_t turn_check(const uint32_t *t) { uint32_t s=1; for (int k=0; k<WAVE_TURN; k++) s=(s<<5|s>>27)^t[k]; return s ? s : 1; }
static bool slow_prepare(const uint8_t pkt[8], int32_t slot) {
    const int64_t t=esp_timer_get_time();
    clean_amp=tune.amp;
    const int taper=rp->sf==5 ? 40 : SLOW_TAPER;
    for (int k=0; k<taper; k++) clean_win[k]=lrintf(256*(.5f-.5f*cosf((float)M_PI*(k+.5f)/taper)));
    // The circle table takes 0.6 ms and is the same every time: make it again only if its settings or its contents have changed.
    static uint32_t turn_sum; static int turn_of[7]; const int of[7]={clean_amp,tune.mi,tune.mq,tune.di,tune.dq,rp->slow,elrs_mirror}; uint32_t *const tab=WAVE_TAB;
    if (!turn_sum || memcmp(of,turn_of,sizeof of) || turn_check(tab)!=turn_sum) {
        wave_turn(tab,clean_amp,tune.mi*1e-4f,tune.mq*1e-4f,tune.di*.01f,tune.dq*.01f,elrs_mirror && rp->slow!=2); turn_sum=turn_check(tab); memcpy(turn_of,of,sizeof of); turn_made++;
    }
    if (rp->slow==2) {
        if (!flrc_key_ok) return false;
        uint8_t p[11], r[FLRC_AIR_BITS]; memcpy(p,pkt,8); const uint32_t c=flrc_crc24(p,8,0)^flrc_key; p[8]=c>>16; p[9]=c>>8; p[10]=c;
        wave_flrc_bits(p,dual.sync,r); int n=wave_flrc(CLEAN_BANK1,r,flrc_shift,WAVE_TAB);
        while (n&7) CLEAN_BANK1[n++]=0;
        slow_len=n; slow_window(CLEAN_BANK1,n);
    } else {
        uint8_t p[13]; if (rp->nb==13) slow_full(pkt,slot,p); else memcpy(p,pkt,8);
        slow_len=wave_codes(p,rp->nb,rp->sf,rp->cr,rp->preamble,slow_codes);
        wave_chirp(CLEAN_BANK1,wave_period(rp->sf)+4,rp->sf,WAVE_TAB);
    }
    __asm__ volatile("memw" ::: "memory"); slow_prep_us=(int)(esp_timer_get_time()-t); return true;
}
static void IRAM_ATTR slow_fill(int code, int ns) {
    const uint32_t c0=esp_cpu_get_cycle_count(); const int per=wave_period(rp->sf), o=wave_offset(code); int a=(per+4-o)&~7; if (a>ns) a=ns;
    clean_copy(IQ_BUFFER,CLEAN_BANK1+o,a,code==WAVE_DOWN);
    if (a<ns) { int s=(o+a-per+2)&~3; if (s<0) s=0; clean_copy(IQ_BUFFER+a,CLEAN_BANK1+s,ns-a,code==WAVE_DOWN); }
    slow_window(IQ_BUFFER,ns); __asm__ volatile("memw" ::: "memory");
    const int us=(int)(esp_cpu_get_cycle_count()-c0)/240; if (us>slow_copy_max) slow_copy_max=us;
}
// SF5 has only 39 us per symbol: work out the soft edges of the next symbol while this one plays, then only copy.
enum { SLOW_EDGE=40 };
static void IRAM_ATTR slow_edges(int code, uint32_t *e) {
    const uint32_t *const t=CLEAN_BANK1; const int per=wave_period(5), o=wave_offset(code); int a=(per+4-o)&~7, s=0; if (a>SLOW_NS5) a=SLOW_NS5; else { s=(o+a-per+2)&~3; if (s<0) s=0; }
    const uint32_t x=code==WAVE_DOWN ? clean_conj : 0;
    for (int k=0; k<SLOW_EDGE; k++) {
        const int j=SLOW_NS5-1-k; e[k]=clean_scale(t[k<a ? o+k : s+k-a]^x,clean_win[k]); e[SLOW_EDGE+k]=clean_scale(t[j<a ? o+j : s+j-a]^x,clean_win[k]);
    }
}
static int IRAM_ATTR slow_next(int k) { while (k<slow_len && slow_codes[k]==WAVE_QUARTER) k++; return k; }
static int IRAM_ATTR slow_play5(uint32_t first) {
    uint32_t *const e=CLEAN_BANK1+2048; const int per=wave_period(5); uint32_t quarters=0; slow_edges(slow_codes[0],e);
    for (int k=0; k<slow_len; k++) {
        if (slow_codes[k]==WAVE_QUARTER) { quarters++; continue; }
        const int code=slow_codes[k], o=wave_offset(code); int a=(per+4-o)&~7; if (a>SLOW_NS5) a=SLOW_NS5;
        const uint32_t target=first+(quarters*20480u*6u+26)/52; quarters+=4;
        clean_copy(IQ_BUFFER,CLEAN_BANK1+o,a,code==WAVE_DOWN);
        if (a<SLOW_NS5) { int s=(o+a-per+2)&~3; if (s<0) s=0; clean_copy(IQ_BUFFER+a,CLEAN_BANK1+s,SLOW_NS5-a,code==WAVE_DOWN); }
        for (int n=0; n<SLOW_EDGE; n++) { IQ_BUFFER[n]=e[n]; IQ_BUFFER[SLOW_NS5-1-n]=e[SLOW_EDGE+n]; }
        __asm__ volatile("memw" ::: "memory");
        const int slack=(int32_t)(target-esp_cpu_get_cycle_count()); if (slack<clean_min_slack) clean_min_slack=slack;
        while ((int32_t)(esp_cpu_get_cycle_count()-target)<0) {}
        if ((int32_t)(esp_cpu_get_cycle_count()-target)>240) { clean_fail_at=k; return -1; }
        if (ELRS_SERIAL_PENDING()) return -7;
        const uint32_t start=esp_cpu_get_cycle_count(); clean_dac_start(SLOW_NS5);
        const int z=slow_next(k+1); if (z<slow_len) slow_edges(slow_codes[z],e);
        const int r=clean_dac_wait(start,SLOW_NS5); if (r) { clean_fail_at=k; return r; }
    }
    return 0;
}
static __attribute__((noinline)) int IRAM_ATTR slow_play(uint32_t first) {
    if (rp->sf==5) return slow_play5(first);
    if (rp->slow==2) {
        clean_copy(IQ_BUFFER,CLEAN_BANK1,slow_len,false);
        const int slack=(int32_t)(first-esp_cpu_get_cycle_count()); if (slack<clean_min_slack) clean_min_slack=slack;
        while ((int32_t)(esp_cpu_get_cycle_count()-first)<0) {}
        if ((int32_t)(esp_cpu_get_cycle_count()-first)>240) { clean_fail_at=0; return -1; }
        const uint32_t start=esp_cpu_get_cycle_count(); clean_dac_start(slow_len); return clean_dac_wait(start,slow_len);
    }
    const int ns=rp->sf==8 ? SLOW_NS8 : SLOW_NS7; const uint32_t period=640u<<rp->sf; uint32_t quarters=0;
    for (int k=0; k<slow_len; k++) {
        if (slow_codes[k]==WAVE_QUARTER) { quarters++; continue; }
        const uint32_t target=first+(uint32_t)(((uint64_t)quarters*period*6u+26)/52); quarters+=4;
        slow_fill(slow_codes[k],ns);
        const int slack=(int32_t)(target-esp_cpu_get_cycle_count()); if (slack<clean_min_slack) clean_min_slack=slack;
        while ((int32_t)(esp_cpu_get_cycle_count()-target)<0) {}
        if ((int32_t)(esp_cpu_get_cycle_count()-target)>240) { clean_fail_at=k; return -1; }
        if (ELRS_SERIAL_PENDING()) return -7;
        const uint32_t start=esp_cpu_get_cycle_count(); clean_dac_start(ns);
        const int r=clean_dac_wait(start,ns); if (r) { clean_fail_at=k; return r; }
    }
    return 0;
}
static int slow_text(char *h, int n) {
    const int r=snprintf(h,n,"TXS slow tables=%u prep=%dus copy=%dus slack=%dus setup=%d/%dus shift=%.0fkHz key=%d attempts=%u planned=%u err=%u last=%d acks=%u unlocked=%u\n",
        turn_made,slow_prep_us,slow_copy_max,clean_min_slack/240,tx_setup,tx_setup_max,
        (double)(flrc_shift*1e-3f),(int)flrc_key_ok,combo.attempts,combo.planned,combo.errors,clean_last_status,combo.data_acks,tx_unlocked);
    clean_min_slack=1<<30; return r;
}
