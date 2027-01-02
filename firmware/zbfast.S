@ Kernels of the fast path (Cortex-M4, ARMv7E-M DSP instructions, no FPU). The method is described in zbdemod.c,
@ which also holds C models of every function here (host build) - keep them in step.
@
@ Common to all kernels. A sample is
@       F = *p++ & ~0x000F000F          the two gain-index nibbles out of the way: I * 16 | Q * 16 in halfwords
@       n = SMUSDX(W, F)                = W.lo * F.hi - W.hi * F.lo = -256 * (I[k-1] Q[k] - Q[k-1] I[k])
@ with n written over W (the previous word), so the registers of the pool take the roles
@       word -> d1 -> (d2 | e1) -> free -> ... in turn, one step per sample, without a single register move.
@ The pool is saved and loaded raw (zb5k_t.r[], r4 first); the C side knows the role of each slot from the
@ position ("at") it keeps.
@ A chip is the sign of a QADD / QDADD sum (saturation cannot change its sign, see zbdemod.c), shifted into a
@ register with LSLS + ADCS.
@
@ zb5k_t:  +0 r[5]   +20 b[3]   +32 e
    .syntax unified
    .thumb
    .text

.macro SMP W, F
    ldr     \F, [r1], #4
    bic     \F, \F, #0x000F000F
    smusdx  \W, \W, \F
.endm

.macro CHK step, to
  .if \step
    cmp     r1, r2
    beq     \to
  .endif
.endm

.macro FUNC name
    .global \name
    .thumb_func
    .type   \name, %function
\name:
.endm

@ ===============================================================================================================
@ P = 4: 2 samples per chip. The searched phases 0 and 2 are both "mid" decisions, one per sample, alternating:
@       e0 = QADD(n, d1);  chip = sign of QADD(e0, e1);  then d1 = n, e1 = e0.
@ Pool r4-r7: word, d1, e1, free.
@ ===============================================================================================================

@ void zb4_bits(const zb5k_t *in, const uint32_t *p, uint32_t n, zb5k_t *out)
@ n samples, n a multiple of 4 and > 0, pool position 0. Chips of the sample 0, 2, .. go to out->b[0], of the
@ samples 1, 3, .. to out->b[1] (both start from 0, newest chip in bit 0).
.macro B4 W, D1, E1, F, reg
    SMP     \W, \F
    qadd    \D1, \W, \D1
    qadd    r12, \D1, \E1
    lsls    r12, r12, #1
    adcs    \reg, \reg, \reg
.endm

FUNC zb4_bits
    push    {r4-r8}
    ldm     r0, {r4-r7}
    add     r2, r1, r2, lsl #2
    movs    r0, #0
    mov     r8, #0
1:  B4      r4, r7, r6, r5, r0
    B4      r5, r4, r7, r6, r8
    B4      r6, r5, r4, r7, r0
    B4      r7, r6, r5, r4, r8
    cmp     r1, r2
    bne     1b
    stm     r3, {r4-r7}
    strd    r0, r8, [r3, #20]
    pop     {r4-r8}
    bx      lr
    .size   zb4_bits, . - zb4_bits

@ uint32_t zb4_dec(zb5k_t *k, const uint32_t *p, uint32_t n, uint32_t arg)
@ Decoder on one phase dp with its two neighbours (timing tracking), in place: up to n > 0 samples starting at
@ pool position q = arg >> 8 (0..3). The samples at the odd positions ("B") carry the chip boundaries of dp:
@       arg & 1 = 0 (dp = 0 / 2):  dp = mid of B,   dp - 1 = full of A (the sample before),  dp + 1 = full of B
@       arg & 1 = 1 (dp = 1 / 3):  dp = full of B,  dp - 1 = mid of B,  dp + 1 = mid of the NEXT A
@ with mid = sign of e0 + e1, full = sign of e0. Chips of dp go into k->b[0] (marker bit), the "other kind" chip
@ of every A sample into k->b[1] and of every B sample into k->b[2] (plain 32-chip histories).
@ When the marker comes out of b[0] (32nd boundary of a symbol) the call ends after that sample.
@ Returns samples consumed | symbol complete << 31.
@ One copy only, with an end check after every sample (code size; 4 Msps has the larger instruction budget).
.macro D4 W, D1, E1, F, tap
    SMP     \W, \F
    qadd    \D1, \W, \D1                @ e0
    and     r12, \E1, r11
    qadd    r12, \D1, r12
    lsls    r12, r12, #1
  .if \tap
    adcs    r10, r10, r10
    and     r12, \E1, r3
    qadd    r12, \D1, r12
    lsls    r12, r12, #1
    adcs    r8, r8, r8
    bcs     d4d
  .else
    adcs    lr, lr, lr
  .endif
.endm

.macro D4CYCLE step
    D4      r4, r7, r6, r5, 0
    CHK     \step, d4x
d4s1_\step:
    D4      r5, r4, r7, r6, 1
    CHK     \step, d4x
d4s2_\step:
    D4      r6, r5, r4, r7, 0
    CHK     \step, d4x
d4s3_\step:
    D4      r7, r6, r5, r4, 1
.endm

FUNC zb4_dec
    push    {r1, r4-r11, lr}
    ldm     r0, {r4-r7}
    ldr     r8, [r0, #20]
    ldr     lr, [r0, #24]
    ldr     r10, [r0, #28]
    add     r2, r1, r2, lsl #2
    lsrs    r12, r3, #8
    and     r3, r3, #1
    subs    r3, r3, #1                  @ mask of dp: all ones for a "mid" phase, 0 for a "full" one
    mvn     r11, r3                     @ and of its neighbours
    tbb     [pc, r12]
1:  .byte   (d4b0 - 1b) / 2, (d4b1 - 1b) / 2, (d4b2 - 1b) / 2, (d4b3 - 1b) / 2
d4b1:
    cmp     r1, r2
    bne     d4s1_1
    b       d4x
d4b2:
    cmp     r1, r2
    bne     d4s2_1
    b       d4x
d4b3:
    cmp     r1, r2
    bne     d4s3_1
    b       d4x
d4b0:
    cmp     r1, r2
    beq     d4x
    D4CYCLE 1
    b       d4b0
d4d:mov     r12, #0x80000000
    b       d4c
d4x:mov     r12, #0
d4c:stm     r0, {r4-r7}
    str     r8, [r0, #20]
    str     lr, [r0, #24]
    str     r10, [r0, #28]
    pop     {r2}
    sub     r0, r1, r2
    orr     r0, r12, r0, lsr #2
    pop     {r4-r11, pc}
    .size   zb4_dec, . - zb4_dec

@ ===============================================================================================================
@ uint32_t zb_corr(const uint32_t *src, uint32_t *dst, uint32_t bits, const uint32_t *cst)
@ Sync correlator of one phase, after the chips have been collected.
@ src = {w0, w1, w2}: the 95-chip register; bits = m new chips, the oldest in bit 31;
@ cst = {SYNC0, SYNC1, (max_err + 1) << 24, m}, m = 1..32.
@ Shifts the chips in one by one; after each: popcount((w0 ^ SYNC0) | (w1 ^ SYNC1)) <= max_err ?  -> stop,
@ dst[0..1] = w0, w1 at that point, return 1 + the number of chips not yet taken.
@ Otherwise dst[0..1] = the registers after all chips, return 0. dst[2] is always w2 after ALL m chips.
@ ===============================================================================================================
.macro CSTEP k
    lsls    r2, r2, #1
    adcs    r4, r4, r4
    adcs    r5, r5, r5
    eor     r12, r4, r6
    eor     lr, r5, r7
    orr     r12, r12, lr
    and     lr, r12, #0xAAAAAAAA
    sub     r12, r12, lr, lsr #1        @ 2-bit counts
    and     lr, r12, #0xCCCCCCCC
    bic     r12, r12, #0xCCCCCCCC
    add     r12, r12, lr, lsr #2        @ 4-bit counts
    add     r12, r12, r12, lsr #4
    and     r12, r12, #0x0F0F0F0F       @ byte counts
    mul     r12, r12, r0                @ their sum in the top byte
    cmp     r12, r3
    blo     cs\k
.endm

FUNC zb_corr
    push    {r4-r8, lr}
    ldrd    r4, r5, [r0]
    ldr     r12, [r0, #8]
    ldr     r8, [r3, #12]               @ m
    lsl     r12, r12, r8
    rsb     lr, r8, #32
    lsr     lr, r5, lr
    orr     r12, r12, lr
    bic     r12, r12, #0x80000000
    str     r12, [r1, #8]               @ w2 after all chips (it is not part of the test)
    ldrd    r6, r7, [r3]
    ldr     r3, [r3, #8]
    mov     r0, #0x01010101
    rsb     r12, r8, #0
    and     r12, r12, #3                @ steps of the first round of 4 to leave out
    add     r8, r8, r12
    tbb     [pc, r12]
1:  .byte   (c0 - 1b) / 2, (c1 - 1b) / 2, (c2 - 1b) / 2, (c3 - 1b) / 2
c0: CSTEP   3
c1: CSTEP   2
c2: CSTEP   1
c3: CSTEP   0
    subs    r8, r8, #4
    bne     c0
    movs    r0, #0
6:  strd    r4, r5, [r1]
    pop     {r4-r8, pc}
cs3:adds    r8, r8, #1
cs2:adds    r8, r8, #1
cs1:adds    r8, r8, #1
cs0:subs    r0, r8, #3                  @ 1 + chips left: r8 - 4 after the last step of a round, + the steps not done
    b       6b
    .size   zb_corr, . - zb_corr

@ ===============================================================================================================
@ uint32_t zb_probe8(const uint32_t *p, uint32_t gmax)
@ Burst detector of zb_run: the words p[0], p[8], .., p[56].
@ Returns sum(|I| + |Q|) | sum(gain index) << 16 | count(gain index <= gmax) << 24.
@ |I| and |Q| of a word together: 0 - x per halfword (SSUB16), SEL takes it where it is not negative.
@ ===============================================================================================================
FUNC zb_probe8
    push    {r4-r6}
    movs    r2, #0                      @ sum (|I| + |Q|) * 16
    mov     r3, #0x80000000             @ sum of gain indices; bits 31..28 count the 8 words
    movs    r4, #0                      @ count
    movs    r5, #0
1:  ldr     r12, [r0], #32
    and     r6, r12, #15
    cmp     r1, r6
    adc     r4, r4, #0
    add     r3, r3, r6
    bic     r12, r12, #0x000F000F
    ssub16  r6, r5, r12                 @ -x; GE = (x <= 0) per halfword
    sel     r6, r6, r12
    uxtah   r2, r2, r6
    add     r2, r2, r6, lsr #16
    adds    r3, r3, #0x10000000
    bcc     1b
    lsrs    r0, r2, #4
    orr     r0, r0, r3, lsl #16
    orr     r0, r0, r4, lsl #24
    pop     {r4-r6}
    bx      lr
    .size   zb_probe8, . - zb_probe8

@ ===============================================================================================================
@ void zb_filt(uint32_t st[2], const uint32_t *src, uint32_t n, uint32_t *dst)
@ Pre-filter [1 2 1] / 4 on both halfwords: h[k] = SHADD16(x[k], x[k-1]), y[k] = SHADD16(h[k], h[k-1]) (exact:
@ the halfwords are multiples of 16 once the gain nibbles are cleared), + 8 so that the BIC of the kernels rounds
@ instead of truncating. st = {x[k-1], h[k-1]}. n > 0.
@ (zb_filtc below, the version used with the spur canceller, runs three samples per round without the moves.)
@ ===============================================================================================================
.macro FSTEP F, X, H                    @ word -> F, half-sum over X, result over H
    ldr     \F, [r1], #4
    bic     \F, \F, #0x000F000F
    shadd16 \X, \F, \X
    shadd16 \H, \X, \H
    add     \H, \H, #0x00080008
    str     \H, [r3], #4
.endm

FUNC zb_filt
    push    {r4-r6}
    ldrd    r4, r5, [r0]                @ x[k-1], h[k-1]
    add     r2, r1, r2, lsl #2
1:  FSTEP   r6, r4, r5                  @ word r6, half-sum r4, result r5
    mov     r5, r4
    mov     r4, r6
    cmp     r1, r2
    bne     1b
    strd    r4, r5, [r0]
    pop     {r4-r6}
    bx      lr
    .size   zb_filt, . - zb_filt

@ ===============================================================================================================
@ uint32_t zb_spur(zbsp_t *sp, const uint32_t *ring, uint32_t mask, uint32_t idx)
@ Spur canceller + burst detector probe on one block: the 8 words ring[(idx + 8 j) & mask]. See zbdemod.c.
@ zbsp_t: +0 p[2]  +8 rot[2][2] = {(cos, sin), (cos, -sin)} per tone, 16 samples  +24 gmax
@         +28 boff: the bank to write = t[9] (tones on the probe grid), e[8] (cancelled probes, 2-sample means)
@ p (I high, Q low) times (cos + j sin):  I' = SMUAD(p, (cos, -sin)), Q' = SMUADX(p, (cos, sin)), both >> 15.
@ ===============================================================================================================
.macro SROT P, off                      @ P *= rot
    ldrd    r10, lr, [r0, #\off]
    smuad   r11, \P, lr
    smuadx  r12, \P, r10
    lsl     r11, r11, #1
    pkhtb   \P, r11, r12, asr #15
.endm

.macro SLOAD                            @ next probe: word (nibbles cleared) -> r10, gain index -> r11, statistics
    and     r10, r3, r2
    ldr     r10, [r1, r10, lsl #2]
    adds    r3, r3, #8
    and     r11, r10, #15
    add     r7, r7, r11
    ldr     r12, [r0, #24]
    cmp     r12, r11
    it      cs
    addcs   r7, r7, #256
    bic     r10, r10, #0x000F000F
.endm

.macro SNEXT                            @ r11 = the sample after the probe less the tones r12; lr = mean with r10
    sub     r11, r3, #7
    and     r11, r11, r2
    ldr     r11, [r1, r11, lsl #2]
    bic     r11, r11, #0x000F000F
    qsub16  r11, r11, r12
    shadd16 lr, r10, r11
.endm

.macro SAMP                             @ e[j] = lr; amplitude of r10
    str     lr, [r8, #32]
    ssub16  r11, r9, r10
    sel     r11, r11, r10
    uxtah   r6, r6, r11
    add     r6, r6, r11, lsr #16
.endm

FUNC zb_spur
    push    {r4-r11, lr}
    ldrd    r4, r5, [r0]                @ p[0], p[1]
    movs    r6, #0                      @ sum (|eI| + |eQ|) * 16
    mov     r7, #0x80000000             @ sum of gain indices; count << 8; bits 31..29 count the 4 pairs
    ldr     r8, [r0, #28]
    add     r8, r8, r0                  @ t[], e[] of the bank
    mov     r9, #0
1:  SLOAD                               @ even probe: the estimates are stepped here
    cmp     r11, #13
    bhs     2f
    movs    r12, #0                     @ low gain: nothing to subtract
    str     r12, [r8], #4
    mov     lr, r10
    b       3f
2:  shadd16 r12, r4, r5                 @ T
    str     r12, [r8], #4
    qsub16  r10, r10, r12               @ e
    SNEXT
    asr     r11, lr, #3
    sxth    r12, lr
    pkhtb   r11, r11, r12, asr #3       @ mean error / 8 per halfword
    sadd16  r4, r4, r11
    sadd16  r5, r5, r11
3:  SAMP
    SROT    r4, 8
    SROT    r5, 16
    SLOAD                               @ odd probe: T = mean of its neighbours
    cmp     r11, #13
    bhs     4f
    movs    r12, #0
    str     r12, [r8], #4
    mov     lr, r10
    b       5f
4:  ldr     r12, [r8, #-4]
    shadd16 r11, r4, r5
    shadd16 r12, r12, r11
    str     r12, [r8], #4
    qsub16  r10, r10, r12
    SNEXT
5:  SAMP
    adds    r7, r7, #0x20000000
    bcc     1b
    ldr     r11, [r8, #-8]              @ t[8]: 0 if the last even probe was at a low gain
    shadd16 r12, r4, r5
    cmp     r11, #0
    it      eq
    moveq   r12, #0
    str     r12, [r8]
    strd    r4, r5, [r0]
    lsrs    r0, r6, #4
    uxtb    r1, r7
    orr     r0, r0, r1, lsl #16
    ubfx    r1, r7, #8, #4
    orr     r0, r0, r1, lsl #24
    pop     {r4-r11, pc}
    .size   zb_spur, . - zb_spur

@ void zb_spur_lite(zbsp_t *sp, const uint32_t *ring, uint32_t mask, uint32_t idx)
@ zb_spur for a block of a frame being decoded: only the estimates and t[], from the 4 even probes.
FUNC zb_spur_lite
    push    {r4-r11, lr}
    ldrd    r4, r5, [r0]
    ldr     r8, [r0, #28]
    add     r8, r8, r0
    movs    r7, #4
1:  and     r10, r3, r2
    ldr     r10, [r1, r10, lsl #2]
    adds    r3, r3, #16
    and     r9, r10, #15                @ gain index of the pair
    bic     r10, r10, #0x000F000F
    movs    r12, #0
    cmp     r9, #13
    blo     2f
    shadd16 r12, r4, r5                 @ T
    qsub16  r10, r10, r12
    sub     r11, r3, #15                @ the next sample
    and     r11, r11, r2
    ldr     r11, [r1, r11, lsl #2]
    bic     r11, r11, #0x000F000F
    qsub16  r11, r11, r12
    shadd16 lr, r10, r11
    asr     r11, lr, #3
    sxth    lr, lr
    pkhtb   r11, r11, lr, asr #3
    sadd16  r4, r4, r11
    sadd16  r5, r5, r11
2:  str     r12, [r8], #4
    mov     r6, r12
    SROT    r4, 8
    SROT    r5, 16
    movs    r12, #0
    cmp     r9, #13
    blo     3f
    shadd16 r12, r4, r5
    shadd16 r12, r6, r12
3:  str     r12, [r8], #4
    subs    r7, r7, #1
    bne     1b
    ldr     r11, [r8, #-8]
    shadd16 r12, r4, r5
    cmp     r11, #0
    it      eq
    moveq   r12, #0
    str     r12, [r8]
    strd    r4, r5, [r0]
    pop     {r4-r11, pc}
    .size   zb_spur_lite, . - zb_spur_lite

@ void zb_wcor(zbsp_t *sp, const uint32_t *e8, uint32_t lags)         lags = symbol lag | guard lag << 8, in probes
@ Weak-signal detector: sums of e8[j] conj(old[10 - lag + j]) and |e8[j]|^2 (>> 6) over the 8 new probes into the
@ leaky sums sp->pre, pim, en (+32; three quarters stay), the same at the guard lag into qre, qim (+228), then
@ old[] (+44) = its last 2 + e8[].
FUNC zb_wcor
    push    {r4-r11, lr}
    add     r8, r0, #84
    uxtb    r12, r2
    sub     r3, r8, r12, lsl #2         @ old + 10 - lag
    lsrs    r12, r2, #8
    sub     r8, r8, r12, lsl #2         @ old + 10 - guard lag
    movs    r4, #0
    movs    r5, #0
    movs    r6, #0
    mov     r9, #0
    mov     r10, #0
    add     r12, r1, #32
1:  ldr     r7, [r1], #4
    ldr     r2, [r3], #4
    ldr     r11, [r8], #4
    smuad   lr, r7, r2                  @ I I' + Q Q'
    add     r4, r4, lr, asr #6
    smusdx  lr, r7, r2                  @ Q I' - I Q'
    add     r5, r5, lr, asr #6
    smuad   lr, r7, r7
    add     r6, r6, lr, asr #6
    smuad   lr, r7, r11
    add     r9, r9, lr, asr #6
    smusdx  lr, r7, r11
    add     r10, r10, lr, asr #6
    cmp     r1, r12
    bne     1b
    ldrd    r2, r3, [r0, #32]
    sub     r2, r2, r2, asr #2
    add     r2, r2, r4
    sub     r3, r3, r3, asr #2
    add     r3, r3, r5
    strd    r2, r3, [r0, #32]
    ldr     r2, [r0, #40]
    sub     r2, r2, r2, asr #2
    add     r2, r2, r6
    str     r2, [r0, #40]
    ldrd    r2, r3, [r0, #228]
    sub     r2, r2, r2, asr #2
    add     r2, r2, r9
    sub     r3, r3, r3, asr #2
    add     r3, r3, r10
    strd    r2, r3, [r0, #228]
    ldrd    r2, r3, [r0, #76]           @ old[8], old[9]
    strd    r2, r3, [r0, #44]
    sub     r1, r1, #32
    add     r0, r0, #52
    ldm     r1, {r2-r7, r12, lr}
    stm     r0, {r2-r7, r12, lr}
    pop     {r4-r11, pc}
    .size   zb_wcor, . - zb_wcor

@ void zb_spint(const uint32_t ends[9], uint32_t *dst)
@ dst[0..63] = straight lines between the 9 values, by halving (SHADD16) on both halfwords.
FUNC zb_spint
    push    {r4-r8}
    ldr     r2, [r0], #4
    add     r12, r1, #256
1:  ldr     r3, [r0], #4
    shadd16 r4, r2, r3                  @ 4
    shadd16 r5, r2, r4                  @ 2
    shadd16 r6, r4, r3                  @ 6
    shadd16 r7, r2, r5                  @ 1
    shadd16 r8, r5, r4                  @ 3
    stm     r1!, {r2, r7}
    stm     r1!, {r5, r8}
    shadd16 r7, r4, r6                  @ 5
    shadd16 r8, r6, r3                  @ 7
    stm     r1!, {r4, r7}
    stm     r1!, {r6, r8}
    mov     r2, r3
    cmp     r1, r12
    bne     1b
    pop     {r4-r8}
    bx      lr
    .size   zb_spint, . - zb_spint

@ void zb_canc(const uint32_t *src, uint32_t n, uint32_t *buf)      n > 0
@ buf[i] = (src[i] & ~0x000F000F) - buf[i] (saturating) + rounding
FUNC zb_canc
    add     r1, r0, r1, lsl #2
1:  ldr     r3, [r0], #4
    ldr     r12, [r2]
    bic     r3, r3, #0x000F000F
    qsub16  r3, r3, r12
    add     r3, r3, #0x00080008
    str     r3, [r2], #4
    cmp     r0, r1
    bne     1b
    bx      lr
    .size   zb_canc, . - zb_canc

@ void zb_filtc(uint32_t st[2], const uint32_t *src, uint32_t n, uint32_t *buf)     n > 0
@ zb_filt on src[i] - buf[i], result over buf.
.macro FCSTEP F, X, H
    ldr     \F, [r1], #4
    ldr     lr, [r3]
    bic     \F, \F, #0x000F000F
    qsub16  \F, \F, lr
    shadd16 \X, \F, \X
    shadd16 \H, \X, \H
    add     \H, \H, #0x00080008
    str     \H, [r3], #4
.endm

FUNC zb_filtc
    push    {r4-r6, lr}
    ldrd    r4, r5, [r0]
    add     r2, r1, r2, lsl #2
    sub     r12, r2, #12
    cmp     r1, r12
    bhi     2f
1:  FCSTEP  r6, r4, r5
    FCSTEP  r5, r6, r4
    FCSTEP  r4, r5, r6
    cmp     r1, r12
    bls     1b
2:  cmp     r1, r2
    beq     3f
    FCSTEP  r6, r4, r5
    mov     r5, r4
    mov     r4, r6
    b       2b
3:  strd    r4, r5, [r0]
    pop     {r4-r6, pc}
    .size   zb_filtc, . - zb_filtc

@ ===============================================================================================================
@ uint32_t zb_sym(uint32_t w, const uint32_t tmpl[8])
@ Symbol decision, the common case: the first template i (0..7) whose distance e to the 31 chips w is <= 6 or
@ >= 25 (then its complement, template i + 8, is the one within 6). Returns e | i << 8, or ~0 if there is none
@ (the caller then does the full comparison).
@ ===============================================================================================================
FUNC zb_sym
    push    {r4, r5}
    mov     r5, #0x01010101
    movs    r2, #0
1:  ldr     r3, [r1], #4
    eors    r3, r0
    and     r12, r3, #0xAAAAAAAA
    sub     r3, r3, r12, lsr #1
    and     r12, r3, #0xCCCCCCCC
    bic     r3, r3, #0xCCCCCCCC
    add     r3, r3, r12, lsr #2
    add     r3, r3, r3, lsr #4
    and     r3, r3, #0x0F0F0F0F
    mul     r3, r3, r5
    lsrs    r3, r3, #24
    subs    r4, r3, #7
    cmp     r4, #17
    bhi     2f
    adds    r2, r2, #1
    cmp     r2, #8
    bne     1b
    mov     r0, #-1
    pop     {r4, r5}
    bx      lr
2:  orr     r0, r3, r2, lsl #8
    pop     {r4, r5}
    bx      lr
    .size   zb_sym, . - zb_sym

@ ===============================================================================================================
@ 20 Msps path
@ void zb_fe(uint32_t *dst, const uint32_t *src, uint32_t n, uint32_t sum, uint32_t *h)       n > 0
@ Front-end for the search: n words at 5 Msps from 4 n raw words. sum = 0: every 4th word; 1: the mean of the 4
@ (SHADD16 tree, rounded to the 12 bits the kernels keep), gain nibbles of the first.
@ ===============================================================================================================
.macro FESUM                            @ mean of r3..r6 -> dst, gain nibbles of r3; Z from n - 1
    and     r12, r3, #0x000F000F
    shadd16 r3, r3, r4
    bic     r3, r3, #0x000F000F
    shadd16 r5, r5, r6
    bic     r5, r5, #0x000F000F
    shadd16 r3, r3, r5
    add     r3, r3, #0x00080008
    bic     r3, r3, #0x000F000F
    orr     r3, r3, r12
    subs    r2, r2, #1
    str     r3, [r0], #4
.endm

#ifdef ZB_HAS_MF
@ sum bit 2: the means through [1 2 2 2 1] / 8, n a multiple of 4, h = the last 4 means. Only with bit 1 (every
@ sample twice): nothing else uses it. Not in the small layout, which is full. \h0 is the oldest mean and becomes the newest.
.macro FEMF h0, h1, h2, h3
    ldr     r9, [r1, #8]
    ldr     r10, [r1, #16]
    ldr     r11, [r1, #24]
    ldr     r8, [r1], #32
    and     r3, r8, #0x000F000F
    shadd16 r8, r8, r9
    shadd16 r10, r10, r11
    shadd16 r8, r8, r10                 @ the new mean
    shadd16 r9, \h0, r8
    shadd16 r9, r9, \h2
    shadd16 r11, \h1, \h3
    shadd16 r9, r9, r11
    mov     \h0, r8
    bic     r9, r9, #0x000F000F
    orr     r9, r9, r3
    str     r9, [r0], #4
.endm
#endif

FUNC zb_fe
#ifdef ZB_HAS_MF
    tst     r3, #4
    bne     8f
#endif
    lsrs    r12, r3, #2                 @ C = bit 1: every sample twice
    bcs     4f
    cbnz    r3, 2f
1:  ldr     r3, [r1], #16
    subs    r2, r2, #1
    str     r3, [r0], #4
    bne     1b
    bx      lr
2:  push    {r4-r6}
3:  ldm     r1!, {r3, r4, r5, r6}
    FESUM
    bne     3b
    pop     {r4-r6}
    bx      lr
4:  tst     r3, #1
    bne     6f
5:  ldr     r3, [r1], #32
    subs    r2, r2, #1
    str     r3, [r0], #4
    bne     5b
    bx      lr
6:  push    {r4-r6}
7:  ldr     r4, [r1, #8]
    ldr     r5, [r1, #16]
    ldr     r6, [r1, #24]
    ldr     r3, [r1], #32
    FESUM
    bne     7b
    pop     {r4-r6}
    bx      lr
#ifdef ZB_HAS_MF
8:  push    {r4-r11, lr}
    ldr     lr, [sp, #36]
    ldm     lr, {r4-r7}
9:  FEMF    r4, r5, r6, r7
    FEMF    r5, r6, r7, r4
    FEMF    r6, r7, r4, r5
    FEMF    r7, r4, r5, r6
    subs    r2, r2, #4
    bne     9b
    stm     lr, {r4-r7}
    pop     {r4-r11, pc}
#endif
    .size   zb_fe, . - zb_fe

@ uint32_t zb_fd(zb5k_t *k, const uint32_t *p, uint32_t n, uint32_t mode)        n > 0
@ mode bit 0: with the early / late chips (tracking); bit 1: every sample twice in the ring
@ Fast decoder: n chips, 10 words apart, from the 4 words at p. See zbdemod.c. k: +0 Z, E, L of the last
@ boundary; +20 symbol register (marker), +24 / +28 early / late chips. Two chips per round, the registers of the
@ "previous" and the "new" boundary swap roles.
.macro FDCHIP a, b, c, d, pz, pe, pl, trk, pair
  .if \pair
    ldr     \b, [r1, #8]
    ldr     \c, [r1, #16]
    ldr     \d, [r1, #24]
    ldr     \a, [r1], #80
  .else
    ldm     r1!, {\a, \b, \c, \d}
    adds    r1, r1, #24
  .endif
    shadd16 \a, \a, \b                  @ E
    shadd16 \c, \c, \d                  @ L
    shadd16 \b, \a, \c                  @ Z
  .if \trk
    smusdx  \d, \pe, \a
    lsls    \d, \d, #1
    adcs    r3, r3, r3
    smusdx  \d, \pl, \c
    lsls    \d, \d, #1
    adcs    lr, lr, lr
  .endif
    smusdx  \d, \pz, \b
    lsls    \d, \d, #1
    adcs    r11, r11, r11
.endm

.macro FDLOOP trk, pair
1:  FDCHIP  r4, r5, r6, r7, r9, r8, r10, \trk, \pair
    bcs     fd4
    subs    r2, r2, #1
    beq     fd5
    FDCHIP  r8, r9, r10, r12, r5, r4, r6, \trk, \pair
    bcs     fd2
    subs    r2, r2, #1
    bne     1b
    b       fd3
.endm

FUNC zb_fd
    push    {r2, r4-r11, lr}
    ldr     r9, [r0]                    @ previous Z, E, L where the second chip of a round leaves them
    ldr     r8, [r0, #4]
    ldr     r10, [r0, #8]
    ldr     r11, [r0, #20]
    mov     r12, r3
    ldr     r3, [r0, #24]
    ldr     lr, [r0, #28]
    tbb     [pc, r12]
1:  .byte   (fdl0 - 1b) / 2, (fdl1 - 1b) / 2, (fdl2 - 1b) / 2, (fdl3 - 1b) / 2
fdl1:
    FDLOOP  1, 0
fdl0:
    FDLOOP  0, 0
fdl3:
    FDLOOP  1, 1
fdl2:
    FDLOOP  0, 1
fd2:subs    r2, r2, #1                  @ symbol complete on the second chip
    mov     r12, #0x80000000
    b       6f
fd3:movs    r12, #0
6:  str     r9, [r0]
    str     r8, [r0, #4]
    str     r10, [r0, #8]
    b       7f
fd4:subs    r2, r2, #1                  @ symbol complete on the first chip
    mov     r12, #0x80000000
    b       8f
fd5:movs    r12, #0
8:  str     r5, [r0]
    str     r4, [r0, #4]
    str     r6, [r0, #8]
7:  str     r11, [r0, #20]
    str     r3, [r0, #24]
    str     lr, [r0, #28]
    pop     {r1}
    subs    r1, r1, r2
    orr     r0, r1, r12
    pop     {r4-r11, pc}
    .size   zb_fd, . - zb_fd

#ifdef ZB_FAST5
@ ===============================================================================================================
@ P = 5: 2.5 samples per chip, a cycle of 5 samples = 2 chips. Position j = 3 ph mod 5:
@       j = 0: mid -> phase 0     j = 1: mid -> phase 2     j = 2: mid -> phase 4, full -> phase 0
@       j = 3: full -> phase 2    j = 4: full -> phase 4
@       mid  = sign of n + 2 E          with E = QADD(d1, d2) from the previous sample
@       E = QADD(n, d1)
@       full = sign of d2 + 2 E
@ Pool r4-r8: word, d1, d2, free, free;  E = lr.
@ Each loop exists twice: a "step" copy that checks the end pointer after every sample (head and tail of a call)
@ and a "fast" copy that runs whole cycles without checks.
@ ===============================================================================================================
.macro TAP A, B, reg                    @ reg = reg << 1 | (A + 2 B < 0)
    qdadd   r12, \A, \B
    lsls    r12, r12, #1
    adcs    \reg, \reg, \reg
.endm

.macro BSEG W, D1, D2, F, mid, full
    SMP     \W, \F
  .ifnb \mid
    TAP     \W, lr, \mid
  .endif
    qadd    lr, \W, \D1
  .ifnb \full
    TAP     \D2, lr, \full
  .endif
.endm

.macro BCYCLE step
    BSEG    r4, r8, r7, r5, r9
    CHK     \step, bxc
bs1_\step:
    BSEG    r5, r4, r8, r6, r10
    CHK     \step, bxc
bs2_\step:
    BSEG    r6, r5, r4, r7, r11, r9
    CHK     \step, bxc
bs3_\step:
    BSEG    r7, r6, r5, r8, , r10
    CHK     \step, bxc
bs4_\step:
    BSEG    r8, r7, r6, r4, , r11
.endm

@ void zb5_bits(const zb5k_t *in, const uint32_t *p, uint32_t n, zb5k_t *out)
@ n samples (any number) starting at position out->b[0] (in). Chips of phases 0 / 2 / 4 go to out->b[0..2],
@ each started from a marker bit 1.
FUNC zb5_bits
    push    {r3-r11, lr}
    ldr     r12, [r3, #20]
    ldr     lr, [r0, #32]
    ldm     r0, {r4-r8}
    mov     r9, #1
    mov     r10, #1
    mov     r11, #1
    add     r2, r1, r2, lsl #2          @ end
    sub     r3, r2, #20                 @ last start of a whole cycle
    tbb     [pc, r12]
1:  .byte   (bb0 - 1b) / 2, (bb1 - 1b) / 2, (bb2 - 1b) / 2, (bb3 - 1b) / 2, (bb4 - 1b) / 2
    .balign 2
bb1:cmp     r1, r2
    bne     bs1_1
    b       bxc
bb2:cmp     r1, r2
    bne     bs2_1
    b       bxc
bb3:cmp     r1, r2
    bne     bs3_1
    b       bxc
bb4:cmp     r1, r2
    bne     bs4_1
    b       bxc
bb0:cmp     r1, r2
    beq     bxc
    cmp     r1, r3
    bls     bf
    BCYCLE  1
    b       bb0
bxc:pop     {r0}
    stm     r0, {r4-r11, lr}
    pop     {r4-r11, pc}
bf: BCYCLE  0
    cmp     r1, r3
    bls     bf
    b       bb0
    .size   zb5_bits, . - zb5_bits

@ uint32_t zb5_dec(zb5k_t *k, const uint32_t *p, uint32_t n, uint32_t r)
@ Decoder on one phase dp with its two neighbours (timing tracking), in place: up to n samples starting at
@ position r (0..4) of the decoder's cycle:
@       r = 0: mid -> dp, full -> dp + 1      r = 2: mid -> dp - 1, full -> dp
@       r = 3: mid -> dp + 1                  r = 4: full -> dp - 1
@ Chips of dp go into k->b[0] (marker bit), of dp - 1 into k->b[1], of dp + 1 into k->b[2] (32-chip histories).
@ When the marker comes out of b[0] the call ends after that sample.
@ Returns samples consumed | symbol complete << 31. k->e is valid at every position.
@ With ZB_DEC2 there is a second copy of the loop for whole cycles without the end check per sample (+160 bytes,
@ 2 instructions per sample less).
.macro NTAP A, B, reg                   @ neighbour chip: reg = reg << 1 | (A + 2 B < 0)
    qdadd   r0, \A, \B
    lsls    r0, r0, #1
    adcs    \reg, \reg, \reg
.endm

.macro DCYCLE step
    SMP     r4, r5                      @ r = 0
    qdadd   r12, r4, lr                 @ mid of dp
    qadd    lr, r4, r8
    NTAP    r7, lr, r11                 @ full of dp + 1
    lsls    r12, r12, #1
    adcs    r9, r9, r9
    bcs     dxd
    CHK     \step, dxc
ds1_\step:
    SMP     r5, r6
    qadd    lr, r5, r4
    CHK     \step, dxc
ds2_\step:
    SMP     r6, r7                      @ r = 2
    NTAP    r6, lr, r10                 @ mid of dp - 1
    qadd    lr, r6, r5
    qdadd   r12, r4, lr                 @ full of dp
    lsls    r12, r12, #1
    adcs    r9, r9, r9
    bcs     dxd
    CHK     \step, dxc
ds3_\step:
    SMP     r7, r8                      @ r = 3
    NTAP    r7, lr, r11                 @ mid of dp + 1
    qadd    lr, r7, r6
    CHK     \step, dxc
ds4_\step:
    SMP     r8, r4                      @ r = 4
    qadd    lr, r8, r7
    NTAP    r6, lr, r10                 @ full of dp - 1
.endm

FUNC zb5_dec
    push    {r0, r1, r4-r11, lr}
    ldr     lr, [r0, #32]
    ldrd    r9, r10, [r0, #20]
    ldr     r11, [r0, #28]
    ldm     r0, {r4-r8}
    mov     r12, r3
    add     r2, r1, r2, lsl #2
    sub     r3, r2, #20
    tbb     [pc, r12]
1:  .byte   (db0 - 1b) / 2, (db1 - 1b) / 2, (db2 - 1b) / 2, (db3 - 1b) / 2, (db4 - 1b) / 2
    .balign 2
db1:cmp     r1, r2
    bne     ds1_1
    b       dxc
db2:cmp     r1, r2
    bne     ds2_1
    b       dxc
db3:cmp     r1, r2
    bne     ds3_1
    b       dxc
db4:cmp     r1, r2
    bne     ds4_1
    b       dxc
db0:cmp     r1, r2
    beq     dxc
#ifdef ZB_DEC2
    cmp     r1, r3
    bls     df
#endif
    DCYCLE  1
    b       db0
dxd:mov     r12, #0x80000000
    b       dxe
dxc:mov     r12, #0
dxe:pop     {r0, r2}
    stm     r0, {r4-r8}
    strd    r9, r10, [r0, #20]
    str     r11, [r0, #28]
    str     lr, [r0, #32]
    sub     r0, r1, r2
    orr     r0, r12, r0, lsr #2
    pop     {r4-r11, pc}
#ifdef ZB_DEC2
df: DCYCLE  0
    cmp     r1, r3
    bls     df
    b       db0
#endif
    .size   zb5_dec, . - zb5_dec
#endif
