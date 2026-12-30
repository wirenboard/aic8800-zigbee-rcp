@ 802.15.4 transmit kernel: O-QPSK sent as MSK through the TX NCO (0x4034206C), one frequency word per chip interval.
@ void zb_txchips(const uint32_t *words, uint32_t nchips, uint32_t delay, const uint32_t *par)
@   words  - one 32-bit word per symbol, bit k = frequency sign of chip interval k (1 = +dev), bit 0 first
@   nchips - chip intervals to send (32 per symbol)
@   delay  - iterations of the padding loop (3 cycles each); the chip period is constant: every chip runs the same
@            straight-line code, the reload of the symbol word is arithmetic, not a branch
@   par    - {NCO register address, NCO word for +dev, NCO word for -dev, NCO word to leave at the end}
@ Runs with interrupts off (a 127-octet frame is 4.3 ms).
    .syntax unified
#ifndef TX_PAD
#define TX_PAD 0
#endif
    .thumb
    .section .text.zb_txchips, "ax"
    .global zb_txchips
    .type zb_txchips, %function
zb_txchips:
    push    {r4-r10, lr}
    ldr     r8, [r3, #4]
    ldr     r9, [r3, #8]
    ldr     lr, [r3, #12]
    ldr     r3, [r3]
    ldr     r4, [r0], #4            @ first symbol word
    movs    r6, #32                 @ chips left in it
    cpsid   i
1:  lsrs    r4, r4, #1
    ite     cs
    movcs   r5, r8
    movcc   r5, r9
    str     r5, [r3]
    subs    r6, #1
    clz     r12, r6
    lsr     r12, r12, #5            @ 1 when the symbol is finished
    ldr     r7, [r0]                @ next symbol word (read every chip, used when finished)
    rsb     r10, r12, #0
    bic     r4, r4, r10
    and     r7, r7, r10
    orr     r4, r4, r7
    add     r0, r0, r12, lsl #2
    add     r6, r6, r12, lsl #5
    .rept TX_PAD
    nop
    .endr
    mov     r5, r2
2:  subs    r5, #1
    bne     2b
    subs    r1, #1
    bne     1b
    str     lr, [r3]
    cpsie   i
    pop     {r4-r10, pc}
    .size zb_txchips, . - zb_txchips
