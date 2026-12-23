// SPDX-License-Identifier: GPL-3.0-or-later
// Vector kernels for the finer LoRa decoder (elrs_fine.h), SF5 and SF6.
// The FFT's output is bit-reversed, so the two parts of a chirp (bins k and k + M) lie next to each other: no lookup table is needed.
//
// int fine_scan(const int16_t *x, int n8, int shift, int16_t *work, const int16_t *rot)
//   x: FFT output, 2*M complex values, 16-byte aligned; n8 = M / 8. work (16-byte aligned): [0..63] the numbers 0..63, [64..127] powers out.
//   rot = 0: power |a|^2 + |b|^2 per pair, else |a + b*rot|^2 with rot = {cos, sin} in Q14 (4-byte aligned).
//   Powers are shifted right by `shift` and saturated at 32767. Returns strongest power << 16 | its position.
//
// int fine_maxima(const int16_t *pw, int sf, int16_t *out)
//   pw: M powers by position, position = bit-reversed value. out (16-byte aligned): [0..3] A B C D, [8..15] strongest value with bit 1, with bit 0
//   for Gray bits sf-4, sf-3, sf-2, sf-1. Bit 0: 1 = max(C, D), 0 = max(A, B); bit 1 (SF6 only): 1 = max(B, D), 0 = max(A, C). Returns the sum.
    .section .dram1.s3_fine, "aw"            // vector loads need the data bus
    .align  16
fine_masks:
    .short  0,0,0,0,-1,-1,-1,-1             // l2
    .short  0,0,-1,-1,-1,-1,0,0             // l2 ^ l1
    .short  0,-1,-1,0,0,-1,-1,0             // l1 ^ l0
    .short  0,-1,0,-1,0,-1,0,-1             // l0
    .short  1,1,1,1,1,1,1,1
    .section .iram1.s3_fine, "ax"
    .literal_position
    .align  4
    .global fine_scan
    .type   fine_scan, @function
fine_scan:
    entry   a1, 32
    addi    a7, a5, 127
    addi    a7, a7, 1                       // powers
    ee.zero.q q5                            // strongest so far
    ee.zero.q q6                            // its position
    bnez    a6, .Lphase
    loopnez a3, .Lsum_end
    ee.vld.128.ip   q0, a2, 16
    ee.vld.128.ip   q1, a2, 16
    ee.vld.128.ip   q2, a2, 16
    ee.vld.128.ip   q3, a2, 16
    ee.vunzip.32    q0, q1                  // a, b
    ee.zero.qacc
    ee.vunzip.32    q2, q3
    ee.vunzip.16    q0, q2                  // real, imaginary
    ee.vunzip.16    q1, q3
    ee.vmulas.s16.qacc q0, q0
    ee.vmulas.s16.qacc q2, q2
    ee.vmulas.s16.qacc.ld.ip q0, a5, 16, q1, q1
    ee.vmulas.s16.qacc q3, q3
    ee.xorq         q2, q6, q0        
    ee.srcmb.s16.qacc q4, a4, 0
    ee.vcmp.gt.s16  q3, q4, q5
    ee.vmax.s16     q5, q5, q4
    ee.andq         q2, q2, q3
    ee.vst.128.ip   q4, a7, 16
    ee.xorq         q6, q6, q2
.Lsum_end:
    j       .Lbest
.Lphase:
    ssai    14
    ee.vldbc.32.ip  q7, a6, 0
    loopnez a3, .Lphase_end
    ee.vld.128.ip   q0, a2, 16
    ee.vld.128.ip   q1, a2, 16
    ee.vld.128.ip   q2, a2, 16
    ee.vld.128.ip   q3, a2, 16
    ee.vunzip.32    q0, q1
    ee.zero.qacc
    ee.vunzip.32    q2, q3
    ee.cmul.s16     q4, q1, q7, 0
    ee.cmul.s16     q4, q1, q7, 1
    ee.cmul.s16     q1, q3, q7, 0
    ee.vadds.s16    q0, q0, q4
    ee.cmul.s16     q1, q3, q7, 1
    ee.vld.128.ip   q3, a5, 16
    ee.vadds.s16    q2, q2, q1
    ee.vunzip.16    q0, q2
    ee.vmulas.s16.qacc q0, q0
    ee.vmulas.s16.qacc q2, q2
    ee.xorq         q2, q6, q3
    ee.srcmb.s16.qacc q4, a4, 0
    ee.vcmp.gt.s16  q3, q4, q5
    ee.vmax.s16     q5, q5, q4
    ee.andq         q2, q2, q3
    ee.vst.128.ip   q4, a7, 16
    ee.xorq         q6, q6, q2
.Lphase_end:
.Lbest:                                     // strongest of the 8 lanes: power << 16 | position
    ee.vzip.16      q6, q5
    ee.movi.32.a    q6, a2, 0
    ee.movi.32.a    q6, a3, 1
    ee.movi.32.a    q6, a4, 2
    ee.movi.32.a    q6, a5, 3
    max     a2, a2, a3
    max     a4, a4, a5
    ee.movi.32.a    q5, a3, 0
    ee.movi.32.a    q5, a5, 1
    max     a2, a2, a3
    max     a4, a4, a5
    ee.movi.32.a    q5, a3, 2
    ee.movi.32.a    q5, a5, 3
    max     a2, a2, a3
    max     a4, a4, a5
    max     a2, a2, a4
    retw.n
    .size   fine_scan, . - fine_scan

    .align  4
    .global fine_maxima
    .type   fine_maxima, @function
fine_maxima:
    entry   a1, 32
    movi    a5, fine_masks
    addi    a6, a5, 64
    ee.zero.accx
    ee.vld.128.ip   q7, a6, 0               // ones
    ee.vld.128.ip   q0, a2, 16
    ee.vld.128.ip   q1, a2, 16
    ee.vmulas.s16.accx.ld.ip q2, a2, 16, q0, q7
    ee.vmulas.s16.accx.ld.ip q3, a2, 16, q1, q7
    ee.vmulas.s16.accx q2, q7
    ee.vmulas.s16.accx q3, q7
    ee.vmax.s16     q4, q0, q2              // even groups
    ee.vmax.s16     q5, q1, q3              // odd groups
    bnei    a3, 6, .Lsf5
    ee.vld.128.ip   q6, a2, 16              // 4
    ee.vmax.s16     q4, q4, q6
    ee.vmax.s16     q3, q3, q6              // C = 3, 4
    ee.vmulas.s16.accx.ld.ip q6, a2, 16, q6, q7     // 5
    ee.vmax.s16     q5, q5, q6
    ee.vmax.s16     q2, q2, q6              // D = 2, 5
    ee.vmulas.s16.accx.ld.ip q6, a2, 16, q6, q7     // 6
    ee.vmax.s16     q4, q4, q6
    ee.vmax.s16     q1, q1, q6              // B = 1, 6
    ee.vmulas.s16.accx.ld.ip q6, a2, 16, q6, q7     // 7
    ee.vmax.s16     q5, q5, q6
    ee.vmax.s16     q0, q0, q6              // A = 0, 7
    ee.vmulas.s16.accx q6, q7
    j       .Lacross
.Lsf5:
    ee.vmax.s16     q0, q0, q3              // A = B = 0, 3
    ee.vmax.s16     q2, q2, q1              // C = D = 1, 2
    mv.qr   q1, q0
    mv.qr   q3, q2
.Lacross:
    ee.vunzip.16    q0, q1
    ee.vmax.s16     q0, q0, q1
    ee.vunzip.16    q3, q2
    ee.vmax.s16     q3, q3, q2
    ee.vunzip.16    q0, q3
    ee.vmax.s16     q0, q0, q3
    mv.qr   q3, q0
    ee.vunzip.16    q0, q3
    ee.vmax.s16     q0, q0, q3
    ee.vld.128.ip   q6, a5, 16
    ee.vst.128.ip   q0, a4, 16
    ee.andq         q0, q4, q6              // the bit that depends on both: even groups with l2 and odd ones without
    ee.andq         q1, q5, q6
    ee.xorq         q2, q4, q0
    ee.xorq         q3, q5, q1
    ee.orq          q0, q0, q3              // bit 1
    ee.orq          q1, q1, q2              // bit 0
    ee.vmax.s16     q7, q4, q5              // all groups
    ee.vld.128.ip   q6, a5, 16
    ee.vunzip.16    q0, q1
    ee.vmax.s16     q0, q0, q1
    ee.andq         q1, q7, q6
    ee.xorq         q2, q7, q1
    ee.vld.128.ip   q6, a5, 16
    ee.vunzip.16    q1, q2
    ee.vmax.s16     q1, q1, q2
    ee.andq         q2, q7, q6
    ee.xorq         q3, q7, q2
    ee.vld.128.ip   q6, a5, 16
    ee.vunzip.16    q2, q3
    ee.vmax.s16     q2, q2, q3
    ee.andq         q3, q7, q6
    ee.xorq         q4, q7, q3
    ee.vunzip.16    q3, q4
    ee.vmax.s16     q3, q3, q4
    ee.vunzip.16    q0, q1
    ee.vmax.s16     q0, q0, q1
    ee.vunzip.16    q2, q3
    ee.vmax.s16     q2, q2, q3
    ee.vunzip.16    q0, q2
    ee.vmax.s16     q0, q0, q2
    movi    a3, 0
    ee.srs.accx     a2, a3, 0
    ee.vst.128.ip   q0, a4, 16
    retw.n
    .size   fine_maxima, . - fine_maxima
