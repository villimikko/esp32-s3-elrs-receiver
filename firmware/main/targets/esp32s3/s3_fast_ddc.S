// SPDX-License-Identifier: GPL-3.0-or-later
// ESP32-S3 PIE receive filters. 1: packed 16 MS/s words -> 2 MS/s (mix by -fs/4, triangle over 16 samples). 2: 2 -> 1.625 MS/s, 8 taps.
    .section .iram1.s3_fast_ddc, "ax"
// void s3_fast_s1(const uint32_t *w, int16_t *out, int n, int16_t state[16], const int16_t *tab);
//   w, state, tab 16-byte aligned; n outputs from 8 words each; state: last 8 samples, zero at the start of a recording.
//   tab: fall 0-3, fall 4-7, rise 0-3, rise 4-7, lanes that belong to I, lanes that belong to Q (8 values each)
    .align  4
    .global s3_fast_s1
    .type   s3_fast_s1, @function
s3_fast_s1:
    entry   a1, 32
    movi    a7, -65536
    ee.movi.32.q q7, a7, 0
    ee.movi.32.q q7, a7, 1
    ee.movi.32.q q7, a7, 2
    ee.movi.32.q q7, a7, 3
    movi    a8, 4
    movi    a9, 3
    addi    a12, a6, 32
    ee.vld.128.ip q3, a12, 16       // rise
    ee.vld.128.ip q4, a12, 16
    ee.vld.128.ip q5, a12, 16
    ee.vld.128.ip q6, a12, 16
    ee.vld.128.ip q0, a5, 16
    ee.vld.128.ip q1, a5, -16
    ee.zero.qacc
    ee.vmulas.s16.qacc q0, q3
    ee.vmulas.s16.qacc q1, q4
    ee.vld.128.ip q3, a6, 16        // fall
    ee.vld.128.ip q4, a6, 16
    ssai    6
    loopnez a4, .Ls1_end
    ee.vld.128.ip q2, a2, 16
    ee.vsl.32   q0, q2              // I << 6 in the low halves
    ee.vsl.32   q2, q0              // Q << 6 in the high halves
    ee.xorq     q2, q2, q0
    ee.andq     q2, q2, q7
    ee.xorq     q0, q0, q2
    ee.vld.128.ip q2, a2, 16
    ee.vsl.32   q1, q2
    ee.vsl.32   q2, q1
    ee.xorq     q2, q2, q1
    ee.andq     q2, q2, q7
    ee.xorq     q1, q1, q2
    ee.vmulas.s16.qacc.ld.ip q3, a6, 16, q0, q3
    ee.vmulas.s16.qacc.ld.ip q4, a6, -48, q1, q4
    ee.srcmb.s16.qacc q2, a8, 0
    ee.zero.qacc
    ee.vmulas.s16.qacc.ld.ip q3, a6, 16, q0, q3
    ee.vmulas.s16.qacc.ld.ip q4, a6, 16, q1, q4
    ee.zero.accx
    ee.vmulas.s16.accx q2, q5
    ee.srs.accx a10, a9, 0
    ee.zero.accx
    ee.vmulas.s16.accx q2, q6
    s16i    a10, a3, 0
    ee.srs.accx a11, a9, 0
    s16i    a11, a3, 2
    addi    a3, a3, 4
.Ls1_end:
    ee.vst.128.ip q0, a5, 16
    ee.vst.128.ip q1, a5, 0
    retw.n
    .size   s3_fast_s1, . - s3_fast_s1

// void s3_fast_s2(const int16_t *s, int16_t *out, int n, const int16_t *taps, const uint8_t *step);
//   n outputs; taps: 4 vectors per output (c 0 c 0 .. for I, 0 c 0 c .. for Q), 16-byte aligned, one more vector is read; step: bytes to move on
    .align  4
    .global s3_fast_s2
    .type   s3_fast_s2, @function
s3_fast_s2:
    entry   a1, 32
    movi    a7, 16
    ee.vld.128.ip q4, a5, 16
    loopnez a4, .Ls2_end
    ee.ld.128.usar.ip q0, a2, 16
    ee.vld.128.ip q1, a2, 16
    ee.src.q.ld.ip q2, a2, -32, q0, q1
    l8ui    a8, a6, 0
    ee.zero.accx
    ee.vmulas.s16.accx.ld.ip.qup q5, a5, 16, q0, q4, q1, q2
    addi    a6, a6, 1
    ee.vmulas.s16.accx.ld.ip q6, a5, 16, q1, q5
    add     a2, a2, a8
    ee.srs.accx a9, a7, 0
    ee.zero.accx
    ee.vmulas.s16.accx.ld.ip q7, a5, 16, q0, q6
    s16i    a9, a3, 0
    ee.vmulas.s16.accx.ld.ip q4, a5, 16, q1, q7
    ee.srs.accx a10, a7, 0
    s16i    a10, a3, 2
    addi    a3, a3, 4
.Ls2_end:
    retw.n
    .size   s3_fast_s2, . - s3_fast_s2
