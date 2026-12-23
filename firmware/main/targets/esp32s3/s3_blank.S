// SPDX-License-Identifier: GPL-3.0-or-later
    .text
// int32_t s3_energy8(const int16_t *q, int32_t *out, int n);  returns the largest of n sums of I^2 + Q^2 over 8 samples, >> 6; q 16-byte aligned, 16 bytes more are read
    .align  4
    .global s3_energy8
    .type   s3_energy8, @function
s3_energy8:
    entry   a1, 32
    movi    a7, 6
    movi    a9, 0
    ee.vld.128.ip q0, a2, 16
    loopnez a4, .Le8_end
    ee.zero.accx
    ee.vmulas.s16.accx.ld.ip q1, a2, 16, q0, q0
    ee.vmulas.s16.accx.ld.ip q0, a2, 16, q1, q1
    ee.srs.accx a8, a7, 0
    s32i    a8, a3, 0
    max     a9, a9, a8
    addi    a3, a3, 4
.Le8_end:
    mov     a2, a9
    retw.n
    .size   s3_energy8, . - s3_energy8
