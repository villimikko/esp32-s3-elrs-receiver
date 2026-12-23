// SPDX-License-Identifier: GPL-3.0-or-later
// Chirp generation and playback for the signal-quality tests.
#pragma once
enum { CLEAN_RING = 3151 + 3120, CLEAN_TMAX = 160 };
_Static_assert(0x9400 + CLEAN_RING*4 <= 0x10000, "chirp table exceeds bank 0");
#define CLEAN_BANK1 ((uint32_t *)0x3fcc0000u)   // acquisition buffer, unused while locked
enum { SF5_TAPER = 40 };          // soft edge in samples at 500 Hz (tune.taper is for 250 Hz)
static uint16_t clean_win[CLEAN_TMAX];
static DRAM_ATTR const uint32_t clean_conj __attribute__((aligned(16))) = 0x3ffu << 10;

static void prep_chirps(void) {
    clean_amp=clean_dyn && clean_steps[clean_step]<tune.amp ? clean_steps[clean_step] : tune.amp;
    const int period=640<<rp->sf;             // samples per symbol * 13
    const float a=clean_long && !rp->slow ? clean_amp*(25.f/32) : clean_amp, mi=tune.mi*1e-4f, mq=tune.mq*1e-4f, di=tune.di*.01f, dq=tune.dq*.01f;
    for (unsigned n=0; n<CLEAN_RING; ++n) {
        float t=(n*13u%period)/(float)period;
        float ph=2*(float)M_PI*(1<<(rp->sf-1))*(t*t-t), c=a*cosf(ph), s=(elrs_mirror ? -a : a)*sinf(ph);
        // x = s + m*conj(s) + d
        int i=lrintf(c+mi*c+mq*s+di), q=lrintf(s+mq*c-mi*s+dq);
        if (i>511) i=511;
        if (i<-511) i=-511;
        if (q>511) q=511;
        if (q<-511) q=-511;
        WAVES[n]=(i&1023u)|((q&1023u)<<10);
    }
    const int taper=rp->sf==5 ? SF5_TAPER : tune.taper;
    for (int k=0; k<taper; k++)
        clean_win[k]=lrintf(256*(.5f-.5f*cosf((float)M_PI*(k+.5f)/taper)));
}

// One call per data reply: was it confirmed? About 60 percent are, even at full level.
static void clean_power(bool acked) {
    if (!clean_dyn) return;
    const int64_t now=esp_timer_get_time();
    clean_miss_run=acked ? 0 : clean_miss_run+1;
    clean_win_n++; clean_win_ok+=acked;
    if (clean_miss_run>=5) clean_want=0;                                  // link in trouble: full level at once
    else if (clean_win_n<8) return;
    else if (clean_win_ok<=2) clean_want=clean_step>1 ? clean_step-2 : 0;
    else if (clean_win_ok>=4 && now>clean_hold && clean_step+1<(int)sizeof clean_steps) clean_want=clean_step+1;
    if (clean_want<clean_step) clean_hold=now+20000000;                   // wait before trying lower again
    clean_win_n=clean_win_ok=clean_miss_run=0;
}
// Rebuilding the table takes milliseconds, so it runs right after a reply, never before one.
static void clean_power_apply(void) {
    if (rp->slow || !clean_dyn || clean_want==clean_step) return;
    clean_step=clean_want; clean_changes++;
    prep_chirps();
}
// 128-bit copy, 32 bytes per round. The down-chirp version flips the Q field (q -> -q-1).
static __attribute__((noinline)) void IRAM_ATTR clean_copy(uint32_t *d, const uint32_t *s, unsigned words, bool down) {
    unsigned n=words/8;
    if (down)
        __asm__ volatile("ee.vldbc.32 q2, %3\n loopnez %2, 1f\n ee.vld.128.ip q0, %1, 16\n ee.vld.128.ip q1, %1, 16\n"
                         " ee.xorq q0, q0, q2\n ee.xorq q1, q1, q2\n ee.vst.128.ip q0, %0, 16\n ee.vst.128.ip q1, %0, 16\n1:\n memw\n"
                         : "+r"(d), "+r"(s), "+r"(n) : "r"(&clean_conj) : "memory");
    else
        __asm__ volatile("loopnez %2, 1f\n ee.vld.128.ip q0, %1, 16\n ee.vld.128.ip q1, %1, 16\n"
                         " ee.vst.128.ip q0, %0, 16\n ee.vst.128.ip q1, %0, 16\n1:\n memw\n"
                         : "+r"(d), "+r"(s), "+r"(n) : : "memory");
}
static inline uint32_t IRAM_ATTR clean_scale(uint32_t w, int g) {
    int i=((int32_t)(w<<22)>>22)*g>>8, q=((int32_t)(w<<12)>>22)*g>>8;
    return (i&1023u)|((q&1023u)<<10);
}
static void IRAM_ATTR clean_fill(uint32_t *d, unsigned code, unsigned len, bool head, bool tail) {
    const bool down=code>=64;
    const uint32_t *s=WAVES+(down ? 0 : (((code*640+6)/13+2)&~3u));
    clean_copy(d,s,len,down);
    for (int k=0; k<tune.taper; k++) {
        if (head) d[k]=clean_scale(d[k],clean_win[k]);
        if (tail) d[len-1-k]=clean_scale(d[len-1-k],clean_win[k]);
    }
    __asm__ volatile("memw" ::: "memory");
}
// 500 Hz leaves too little time between symbols: work out the soft edges of the next one while this one plays, then only copy.
// SF5 uses only the first 2800 words of the chirp table and long SF6 chirps 5710, so its end is free for them.
_Static_assert(((63*640+6)/13+2)+LONG_NS6 <= CLEAN_RING-2*CLEAN_TMAX, "soft edges overlap the chirp table");
#define clean_edge ((uint32_t (*)[CLEAN_TMAX])(WAVES+CLEAN_RING-2*CLEAN_TMAX))
static void IRAM_ATTR clean_edges(unsigned code, unsigned len, int taper) {
    const uint32_t *s=WAVES+(code>=64 ? 0 : (((code*640+6)/13+2)&~3u)), x=code>=64 ? clean_conj : 0;
    for (int k=0; k<taper; k++) { clean_edge[0][k]=clean_scale(s[k]^x,clean_win[k]); clean_edge[1][k]=clean_scale(s[len-1-k]^x,clean_win[k]); }
}
static void IRAM_ATTR clean_fill_fast(uint32_t *d, unsigned code, unsigned len, int taper) {
    clean_copy(d,WAVES+(code>=64 ? 0 : (((code*640+6)/13+2)&~3u)),len,code>=64);
    for (int k=0; k<taper; k++) { d[k]=clean_edge[0][k]; d[len-1-k]=clean_edge[1][k]; }
    __asm__ volatile("memw" ::: "memory");
}
static inline void IRAM_ATTR clean_dac_start(unsigned len) {
    REG_WRITE(COMBO_DAC_REG,len-1);
    REG_WRITE(COMBO_DAC_REG,BIT(31)|(len-1));
    __asm__ volatile("memw" ::: "memory");
}
static int IRAM_ATTR clean_dac_wait(uint32_t start, unsigned len) {
    while (!(REG_READ(COMBO_DAC_REG)&BIT(18)))
        if (esp_cpu_get_cycle_count()-start > len*6+2400) { REG_WRITE(COMBO_DAC_REG,0); return -2; }
    REG_WRITE(COMBO_DAC_REG,0);
    return esp_cpu_get_cycle_count()-start < len*5 ? -3 : 0;
}

static __attribute__((noinline)) int IRAM_ATTR combo_play(uint32_t first, bool rf) {     // noinline: inlined, it would run from flash
    if (!rf) return -8;
    const bool dual=tune.dual && clean_dual_ok && rp->sf==6;
    const unsigned period=640u<<rp->sf, ns=rp->sf==5 ? (clean_long ? LONG_NS5 : 816) : clean_long && !dual ? LONG_NS6 : tune.dual && !dual && tune.ns>1728 ? 1728 : tune.ns;     // SF5: same share of the symbol
    if (dual) clean_dual_used++;
    uint32_t *const buf[2]={IQ_BUFFER, dual ? CLEAN_BANK1 : IQ_BUFFER};
    static const uint32_t own[2]={4u,2u};
    const uint32_t base=REG_READ(SRAM_OWNER_REG)&~15u;
    // Items: code, length, start in quarter symbols. Whole-chirp mode joins the 2.25-symbol SFD's last quarter
    // to the preceding down chirp, so there is always a full symbol to prepare the next buffer.
    uint8_t code[NSYM]; uint16_t len[NSYM]; uint8_t at[NSYM]; unsigned items=0, quarters=0; uint32_t ended=0;
    for (unsigned n=0; n<plan_n; n++) {
        if (plan[n]==65) { if (dual) len[items-1]+=784; quarters++; continue; }
        code[items]=plan[n]; len[items]=ns; at[items++]=quarters; quarters+=4;
    }
    const bool sf5=rp->sf==5 || (clean_long && !dual); const int taper=rp->sf==5 ? SF5_TAPER : tune.taper;       // prepare edges while playing
    if (sf5) { clean_edges(code[0],len[0],taper); clean_fill_fast(buf[0],code[0],len[0],taper); } else clean_fill(buf[0],code[0],len[0],true,!dual);
    for (unsigned k=0; k<items; ++k) {
        const unsigned b=k&1;
        const uint32_t target=first+(at[k]*period*6u+26)/52;
        if (dual) { REG_WRITE(SRAM_OWNER_REG,base|own[b]); __asm__ volatile("memw" ::: "memory"); }
        int slack=(int32_t)(target-esp_cpu_get_cycle_count());
        if (k) { int sw=(int)(esp_cpu_get_cycle_count()-ended); if (dual && sw>clean_switch) clean_switch=sw; }
        if (slack<clean_min_slack) clean_min_slack=slack;
        while ((int32_t)(esp_cpu_get_cycle_count()-target)<0) {}
        if ((int32_t)(esp_cpu_get_cycle_count()-target)>240) { clean_fail_at=k; return -1; }
        if (ELRS_SERIAL_PENDING()) return -7;
        const uint32_t start=esp_cpu_get_cycle_count();
        clean_dac_start(len[k]);
        const bool more=k+1<items;
        if (dual && more) clean_fill(buf[b^1],code[k+1],len[k+1],false,k+2==items);
        if (sf5 && more) clean_edges(code[k+1],len[k+1],taper);
        const int filled=esp_cpu_get_cycle_count()-start;
        if ((dual || sf5) && more && filled>clean_fill_max) clean_fill_max=filled;
        const int r=clean_dac_wait(start,len[k]);
        ended=esp_cpu_get_cycle_count();
        const int over=(int)(esp_cpu_get_cycle_count()-start)-(int)len[k]*6;
        if (over>clean_dac_over) clean_dac_over=over;
        if (r) { clean_fail_at=k; return r; }
        if (!dual && more) { if (sf5) clean_fill_fast(buf[0],code[k+1],len[k+1],taper); else clean_fill(buf[0],code[k+1],len[k+1],true,true); }
    }
    while ((int32_t)(esp_cpu_get_cycle_count()-first)<(int)((quarters*period*6u+26)/52)) {}
    return 0;
}
