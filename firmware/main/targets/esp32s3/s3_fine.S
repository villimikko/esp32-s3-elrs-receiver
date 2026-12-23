// SPDX-License-Identifier: GPL-3.0-or-later
// Vector kernels for the finer LoRa decoder (elrs_fine.h), SF5 and SF6.
// The FFT's output is bit-reversed, so the two parts of a chirp (bins k and k + M) lie next to each other: no lookup table is needed.
//
// int fine_scan(const int16_t *x, int n8, int shift, int16_t *work, const int16_t *rot)
//   x: FFT output, 2*M complex values, 16-byte aligned; n8 = M / 8. work (16-byte aligned): [0..63] the numbers 0..63, [64..127] powers out.
//   rot = 0: power |a|^2 + |b|^2 per pair, else |a + b*rot|^2 with rot = {cos, sin} in Q14 (4-byte aligned).
//   Powers are shifted right by `shift` and saturated at 32767. Returns strongest power << 16 | its position.
//
// int fine_sum(const int16_t *pw, int n8)
//   Sum of 8 * n8 powers. Reads 16 bytes too far.
//
// Repeated decoding (fine_soft), 8 symbols at a time, one per lane:
// void fine_flip(const int16_t *pw, int16_t *out, int sf)
//   pw: powers of 8 symbols, (1 << sf) each, in the order of the FFT's output. out: row g = value g (as sent, Gray code) of the 8 symbols.
// void fine_metric(int16_t *x, int rows, const int16_t *coef, int shift)
//   x = sum over 4 pieces of min(x, limit) * slope >> shift, in place. coef: 4 limits, then slopes 1 2 3 0, 8 lanes each. Reads 16 bytes too far.
// void fine_demap(const int16_t *met, int sf, const int16_t *prior, int16_t *in)
//   What 8 symbols say about their bits, given what the code words say. prior, in: sf values per symbol, in order; both used up to 2 bytes too far.
// void fine_code(const int16_t *in, int16_t *prior, int16_t *sums)
//   16 code words. in, prior, sums: 8 rows (bit; code word 0..7) of 16. sums: minus (sum of +-in) of code word c; 15 - c has the opposite.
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
    .global fine_sum
    .type   fine_sum, @function
fine_sum:
    entry   a1, 32
    ee.zero.q       q7
    ee.notq         q7, q7                  // -1
    ee.zero.accx
    ee.vld.128.ip   q0, a2, 16
    movi    a4, 0
    loopnez a3, .Ladd_end
    ee.vmulas.s16.accx.ld.ip q0, a2, 16, q0, q7
.Ladd_end:
    ee.srs.accx     a2, a4, 0
    neg     a2, a2
    retw.n
    .size   fine_sum, . - fine_sum

    .align  4
    .global fine_flip
    .type   fine_flip, @function
fine_flip:
    entry   a1, 32
    movi    a5, 1
    ssl     a4
    sll     a5, a5                          // values per symbol
    slli    a6, a5, 1                       // bytes from symbol to symbol, also from one group of rows to the next
    srli    a7, a5, 3                       // groups
    movi    a8, 0x42715360                  // place of a group's first row
    beqi    a4, 6, .Lsf6
    movi    a8, 0x2130
.Lsf6:
    slli    a9, a6, 3
    addi    a9, a9, -16                     // back to the first symbol, next 8 values
    slli    a10, a6, 1                      // 2 groups
    add     a11, a10, a6                    // 3 groups
    neg     a12, a6
    srli    a13, a6, 1                      // half a group
    loopgtz a7, .Lflip_end
    extui   a14, a8, 0, 4
    ee.vld.128.xp   q0, a2, a6
    slli    a14, a14, 4
    ee.vld.128.xp   q1, a2, a6
    srli    a8, a8, 4
    ee.vld.128.xp   q2, a2, a6
    xor     a15, a14, a13
    ee.vld.128.xp   q3, a2, a6
    add     a14, a14, a3
    ee.vld.128.xp   q4, a2, a6
    add     a15, a15, a3
    ee.vld.128.xp   q5, a2, a6
    add     a15, a15, a6
    ee.vld.128.xp   q6, a2, a6
    ee.vld.128.xp   q7, a2, a6
    sub     a2, a2, a9
    ee.vzip.16      q0, q4
    ee.vzip.16      q1, q5
    ee.vzip.16      q2, q6
    ee.vzip.16      q3, q7
    ee.vzip.16      q0, q2
    ee.vzip.16      q4, q6
    ee.vzip.16      q1, q3
    ee.vzip.16      q5, q7
    ee.vzip.16      q0, q1
    ee.vzip.16      q2, q3
    ee.vzip.16      q4, q5
    ee.vzip.16      q6, q7
    ee.vst.128.xp   q0, a14, a11            // groups 0 3 6 5
    ee.vst.128.xp   q2, a14, a11
    ee.vst.128.xp   q1, a14, a12
    ee.vst.128.xp   q3, a14, a12
    ee.vst.128.xp   q4, a15, a6             // and 1 2 4 7
    ee.vst.128.xp   q6, a15, a10
    ee.vst.128.xp   q7, a15, a11
    ee.vst.128.xp   q5, a15, a12
.Lflip_end:
    retw.n
    .size   fine_flip, . - fine_flip

    .align  4
    .global fine_metric
    .type   fine_metric, @function
fine_metric:
    entry   a1, 32
    mov     a6, a2
    ee.vld.128.ip   q4, a4, 16
    ee.vld.128.ip   q5, a4, 16
    ee.vld.128.ip   q6, a4, 16
    ee.vld.128.ip   q7, a4, 16
    addi    a7, a4, 48
    ee.vld.128.ip   q1, a7, 0               // slope 0
    ee.vld.128.ip   q0, a2, 16
    loopgtz a3, .Lmetric_end
    ee.zero.qacc
    ee.vmin.s16.ld.incp q2, a4, q3, q0, q4
    ee.vmulas.s16.qacc  q3, q1
    ee.vmin.s16.ld.incp q1, a4, q3, q0, q5
    ee.vmulas.s16.qacc  q3, q2
    ee.vmin.s16.ld.incp q2, a4, q3, q0, q6
    ee.vmulas.s16.qacc  q3, q1
    ee.vmin.s16.ld.incp q1, a4, q3, q0, q7
    ee.vmulas.s16.qacc.ld.ip q0, a2, 16, q3, q2
    addi    a4, a4, -64
    ee.srcmb.s16.qacc   q3, a5, 0
    ee.vst.128.ip   q3, a6, 16
.Lmetric_end:
    retw.n
    .size   fine_metric, . - fine_metric

// frame of fine_demap
#define PRI 0           // priors by bit, 6 rows
#define SUM 96          // sums of the priors of the low bits, 8 rows, then of the high three
#define COL 352         // strongest for every value of the low bits, 8 rows
#define ROW 480         // and of the high three
#define RES 608         // results by bit, 6 rows
#define CON 704
    .align  4
    .global fine_demap
    .type   fine_demap, @function
fine_demap:
    entry   a1, 752
    slli    a10, a3, 1                      // bytes per symbol
    addi    a14, a3, -3
    slli    a14, a14, 4                     // rows of the low bits
    mov     a9, a1
    movi    a11, 8
    loop    a11, .Lgather_end
    l16si   a12, a4, 0
    l16si   a13, a4, 2
    l16si   a15, a4, 4
    s16i    a12, a9, 0
    s16i    a13, a9, 16
    s16i    a15, a9, 32
    l16si   a12, a4, 6
    l16si   a13, a4, 8
    l16si   a15, a4, 10
    s16i    a12, a9, 48
    s16i    a13, a9, 64
    s16i    a15, a9, 80
    add     a4, a4, a10
    addi    a9, a9, 2
.Lgather_end:
    mov     a8, a1
    addi    a9, a1, SUM
    movi    a11, 2
    loop    a11, .Lsums_end
    ee.vld.128.ip   q1, a8, 16
    ee.zero.q       q0
    ee.vld.128.ip   q2, a8, 16
    ee.vst.128.ip   q0, a9, 16
    ee.vld.128.ip   q3, a8, 16
    ee.vst.128.ip   q1, a9, 16
    ee.vadds.s16.st.incp q2, a9, q4, q1, q2
    ee.vadds.s16.st.incp q4, a9, q5, q1, q3
    ee.vadds.s16.st.incp q3, a9, q6, q2, q3
    ee.vadds.s16.st.incp q5, a9, q7, q4, q3
    ee.vst.128.ip   q6, a9, 16
    ee.vst.128.ip   q7, a9, 16
    add     a8, a1, a14
.Lsums_end:                                 // a9: now COL
    movi    a12, -32768
    movi    a8, CON
    add     a8, a8, a1
    s32i    a12, a8, 0
    ee.vldbc.16.ip  q7, a8, 0
    movi    a13, 8
    mov     a11, a9
    loop    a13, .Lclear_end
    ee.vst.128.ip   q7, a11, 16
.Lclear_end:                                // a11: now ROW
    mov     a10, a11
    addi    a7, a9, -128                    // sums of the high bits
    srli    a14, a14, 4
    movi    a12, 1
    ssl     a14
    sll     a12, a12
    srli    a6, a12, 1                      // pairs of values of the low bits
    ee.vld.128.ip   q2, a2, 16
.Lrow:
    addi    a11, a1, SUM
    addmi   a12, a1, 256
    ee.vld.128.ip   q6, a7, 16
    addi    a12, a12, COL - 256
    ee.vld.128.ip   q1, a11, 16
    mov     a15, a12
    ee.vld.128.ip   q4, a12, 16
    mv.qr   q0, q7
    loop    a6, .Lvalue_end
    ee.vadds.s16.ld.incp q2, a2, q3, q2, q6
    ee.vadds.s16.ld.incp q1, a11, q3, q3, q1
    ee.vmax.s16.ld.incp  q5, a12, q0, q0, q3
    ee.vmax.s16          q4, q4, q3
    ee.vst.128.ip        q4, a15, 16
    ee.vadds.s16.ld.incp q2, a2, q3, q2, q6
    ee.vadds.s16.ld.incp q1, a11, q3, q3, q1
    ee.vmax.s16.ld.incp  q4, a12, q0, q0, q3
    ee.vmax.s16          q5, q5, q3
    ee.vst.128.ip        q5, a15, 16
.Lvalue_end:
    ee.vst.128.ip   q0, a10, 16
    addi    a13, a13, -1
    bnez    a13, .Lrow
    movi    a12, 2000                       // a10: now RES, a8: CON
    s32i    a12, a8, 0
    neg     a12, a12
    s32i    a12, a8, 4
    slli    a14, a14, 4
    mov     a9, a1                          // priors
    addmi   a11, a1, 256
    addi    a11, a11, COL - 256
    movi    a13, 2
    loop    a13, .Ltree_end                 // three bits from 8 rows; at SF5 the third of the low ones is overwritten by the high ones
    ee.vld.128.ip   q0, a11, 16
    ee.vld.128.ip   q1, a11, 16
    ee.vld.128.ip   q2, a11, 16
    ee.vld.128.ip   q3, a11, 16
    ee.vmax.s16.ld.incp q5, a11, q4, q0, q1
    ee.vmax.s16.ld.incp q6, a11, q7, q2, q3
    ee.vmax.s16     q4, q4, q7              // third bit 0
    ee.vmax.s16     q0, q0, q5
    ee.vmax.s16.ld.incp q7, a11, q1, q1, q6
    ee.vmax.s16.ld.incp q6, a11, q5, q5, q6
    ee.vmax.s16     q2, q2, q7
    ee.vmax.s16     q5, q5, q7
    ee.vmax.s16     q3, q3, q6
    ee.vmax.s16     q5, q5, q6              // third bit 1
    ee.vsubs.s16    q4, q5, q4
    ee.vmax.s16     q5, q1, q3
    ee.vmax.s16     q6, q0, q2
    ee.vsubs.s16    q5, q5, q6              // first
    ee.vmax.s16     q6, q2, q3
    ee.vmax.s16     q0, q0, q1
    ee.vsubs.s16    q6, q6, q0              // second
    ee.vld.128.ip   q0, a9, 16
    ee.vldbc.16.ip  q2, a8, 4
    ee.vsubs.s16.ld.incp q1, a9, q5, q5, q0
    ee.vldbc.16.ip  q3, a8, 0
    ee.vsubs.s16.ld.incp q0, a9, q6, q6, q1
    ee.vmin.s16     q5, q5, q2
    ee.vsubs.s16    q4, q4, q0
    ee.vmax.s16     q5, q5, q3
    ee.vmin.s16     q6, q6, q2
    ee.vmin.s16.st.incp q5, a10, q4, q4, q2
    ee.vmax.s16     q6, q6, q3
    ee.vmax.s16.st.incp q6, a10, q4, q4, q3
    ee.vst.128.ip   q4, a10, 0
    add     a9, a1, a14
    addi    a10, a10, -32
    add     a10, a10, a14
    addi    a8, a8, -4
.Ltree_end:
    sub     a9, a10, a14
    sub     a9, a9, a14                     // results
    slli    a10, a3, 1
    movi    a11, 8
    loop    a11, .Lscatter_end
    l16si   a12, a9, 0
    l16si   a13, a9, 16
    l16si   a15, a9, 32
    s16i    a12, a5, 0
    s16i    a13, a5, 2
    s16i    a15, a5, 4
    l16si   a12, a9, 48
    l16si   a13, a9, 64
    l16si   a15, a9, 80
    s16i    a12, a5, 6
    s16i    a13, a5, 8
    s16i    a15, a5, 10
    add     a5, a5, a10
    addi    a9, a9, 2
.Lscatter_end:
    retw.n
    .size   fine_demap, . - fine_demap

    .align  4
    .global fine_code
    .type   fine_code, @function
fine_code:
    entry   a1, 560                         // two work areas of 256 bytes
    ssai    15
    addmi   a8, a1, 512
    movi    a5, 21000                       // 0.64 of what is new goes back
    s16i    a5, a8, 0
    movi    a5, 16384
    s16i    a5, a8, 2
    movi    a5, 2                           // halves
.Lhalf:
    movi    a15, 0x45726103                 // the bit of a code word that is the parity of the half-byte's bits m, m = 0..7
    mov     a8, a15
    mov     a10, a1
    movi    a7, 8
    loop    a7, .Lorder_end
    extui   a9, a8, 0, 4
    srli    a8, a8, 4
    slli    a9, a9, 5
    add     a9, a9, a2
    ee.vld.128.ip   q0, a9, 0
    ee.vst.128.ip   q0, a10, 16
.Lorder_end:
    mov     a9, a1                          // from
    addmi   a10, a1, 256                    // to
    movi    a6, 3
    movi    a7, 4
.Lstage:                                    // Walsh-Hadamard transform: eight sums give the sixteen code words
    mov     a13, a10
    addi    a11, a9, 64
    mov     a12, a9
    loop    a7, .Lstage_end
    ee.vld.128.ip   q0, a12, 16
    ee.vld.128.ip   q1, a11, 16
    ee.vadds.s16    q2, q0, q1
    ee.vsubs.s16.st.incp q2, a13, q3, q0, q1
    ee.vst.128.ip   q3, a13, 16
.Lstage_end:
    mov     a13, a9
    mov     a9, a10
    mov     a10, a13
    addi    a6, a6, -1
    bnez    a6, .Lstage
    mov     a12, a9
    mov     a13, a10
    mov     a11, a4
    movi    a6, 8
    movi    a14, 32
    ee.zero.q       q2
    ee.vld.128.ip   q0, a12, 16
    loop    a6, .Lpairs_end
    ee.vsubs.s16    q1, q2, q0
    ee.vst.128.xp   q0, a11, a14
    ee.vst.128.ip   q0, a13, 16
    ee.vld.128.ip   q0, a12, 16
    ee.vst.128.ip   q1, a13, 16
.Lpairs_end:
    movi    a6, 3
    mov     a13, a9
    mov     a9, a10
    mov     a10, a13
.Ltop:                                      // the same with (largest, minus smallest) and maxima: the best code word with every bit 1 and 0
    mov     a13, a10
    addi    a11, a9, 64
    addi    a11, a11, 64
    mov     a12, a9
    loop    a7, .Ltop_end
    ee.vld.128.ip   q0, a12, 16
    ee.vld.128.ip   q1, a12, 16
    ee.vld.128.ip   q2, a11, 16
    ee.vld.128.ip   q3, a11, 16
    ee.vmax.s16     q4, q0, q2
    ee.vmax.s16.st.incp q4, a13, q5, q1, q3
    ee.vmax.s16.st.incp q5, a13, q6, q0, q3
    ee.vmax.s16.st.incp q6, a13, q7, q1, q2
    ee.vst.128.ip   q7, a13, 16
.Ltop_end:
    mov     a13, a9
    mov     a9, a10
    mov     a10, a13
    addi    a6, a6, -1
    bnez    a6, .Ltop
    addmi   a11, a1, 512
    ee.vldbc.16.ip  q6, a11, 2
    ee.vldbc.16.ip  q7, a11, 0
    movi    a7, 8
    ee.vld.128.ip   q0, a9, 16
    loop    a7, .Lback_end
    extui   a8, a15, 0, 4
    ee.vld.128.ip   q1, a9, 16
    slli    a8, a8, 5
    add     a12, a8, a2
    ee.vsubs.s16    q0, q0, q1
    ee.vld.128.ip   q2, a12, 0
    ee.vmul.s16     q1, q0, q7
    add     a13, a8, a3
    srli    a15, a15, 4
    ee.vsubs.s16    q1, q1, q2
    ee.vmul.s16     q3, q1, q6
    ee.vld.128.ip   q0, a9, 16
    ee.vst.128.ip   q3, a13, 0
.Lback_end:
    addi    a2, a2, 16
    addi    a3, a3, 16
    addi    a4, a4, 16
    addi    a5, a5, -1
    bnez    a5, .Lhalf
    retw.n
    .size   fine_code, . - fine_code
