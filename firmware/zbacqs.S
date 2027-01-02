@ The scan loop of zbacq.c (AQ_LAG), for builds with -DAQ_ASM. Same results as the C version.
@ void aq_lag<S>(int64_t s[3], uint32_t *z, const uint32_t *p, uint32_t n)
@   s: sums of Re, Im (chip x conj(chip one symbol earlier)) and of |chip|^2; z: the older chips, replaced; n >= 1 chips
@   from p on, S ring words per sample. A chip is [1 2 2 1] / 4 over four sums of 5 samples, the next one starts two
@   sums later. All loads of a chip that can be are in groups of two or three: back to back they take one cycle each.
    .syntax unified
    .cpu cortex-m4
    .thumb
    .text

    .macro SUM5 d, o, S                     @ five samples from p + o samples on
    ldr     \d, [r2, #4*(\o)*\S]
    ldr     r0, [r2, #4*(\o+1)*\S]
    ldr     r3, [r2, #4*(\o+2)*\S]
    qadd16  \d, \d, r0
    qadd16  \d, \d, r3
    ldr     r0, [r2, #4*(\o+3)*\S]
    ldr     r3, [r2, #4*(\o+4)*\S]
    qadd16  \d, \d, r0
    qadd16  \d, \d, r3
    .endm

    .macro CHIP a, b, c, d, o, S            @ a, b: the first two sums (a, b are free after it), c, d: the next two
    SUM5    \c, \o, \S
    SUM5    \d, \o+5, \S
    shadd16 \a, \a, \d
    qadd16  \b, \b, \c
    ldr     r0, [r1]
    shadd16 \a, \a, \b
    smlald  r10, r11, \a, \a
    str     \a, [r1], #4
    smlald  r6, r7, \a, r0
    smlsldx r8, r9, \a, r0
    .endm

    .macro LAG name, S
    .global \name
    .type   \name, %function
    .thumb_func
\name:
    push    {r0, r4-r11, lr}
    add     r4, r1, r3, lsl #2
    push    {r3, r4}                        @ [sp, #4] = end of z
    ldrd    r6, r7, [r0]
    ldrd    r8, r9, [r0, #8]
    ldrd    r10, r11, [r0, #16]
    SUM5    r4, 0, \S
    SUM5    r5, 5, \S
    ldr     r0, [sp]
    lsls    r0, r0, #31
    beq     1f
    mov     r12, r4                         @ odd: enter in the middle
    mov     lr, r5
    sub     r2, r2, #40*\S
    b       2f
1:  CHIP    r4, r5, r12, lr, 10, \S
2:  CHIP    r12, lr, r4, r5, 20, \S
    ldr     r0, [sp, #4]
    add     r2, r2, #80*\S
    cmp     r1, r0
    bne     1b
    pop     {r3, r4}
    pop     {r0}
    strd    r6, r7, [r0]
    strd    r8, r9, [r0, #8]
    strd    r10, r11, [r0, #16]
    pop     {r4-r11, pc}
    .size   \name, . - \name
    .endm

@ the same from a ring of sums
    .macro CHIP0 a, b, c, d, o
    ldrd    \c, \d, [r2, #4*(\o)]
    ldr     r0, [r1]
    shadd16 \a, \a, \d
    qadd16  \b, \b, \c
    shadd16 \a, \a, \b
    smlald  r10, r11, \a, \a
    str     \a, [r1], #4
    smlald  r6, r7, \a, r0
    smlsldx r8, r9, \a, r0
    .endm

    .global aq_lag0
    .type   aq_lag0, %function
    .thumb_func
aq_lag0:
    push    {r0, r4-r11, lr}
    add     r3, r1, r3, lsl #2              @ end of z
    ldrd    r6, r7, [r0]
    ldrd    r8, r9, [r0, #8]
    ldrd    r10, r11, [r0, #16]
    ldrd    r4, r5, [r2]
    subs    r0, r3, r1
    lsls    r0, r0, #29
    beq     1f
    mov     r12, r4                         @ odd: enter in the middle
    mov     lr, r5
    subs    r2, r2, #8
    b       2f
1:  CHIP0   r4, r5, r12, lr, 2
2:  CHIP0   r12, lr, r4, r5, 4
    adds    r2, r2, #16
    cmp     r1, r3
    bne     1b
    pop     {r0}
    strd    r6, r7, [r0]
    strd    r8, r9, [r0, #8]
    strd    r10, r11, [r0, #16]
    pop     {r4-r11, pc}
    .size   aq_lag0, . - aq_lag0

    LAG     aq_lag1, 1
    LAG     aq_lag2, 2
