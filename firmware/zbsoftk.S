@ Kernels of the soft-decision decoder (zbsoft.c, which also holds their C models for the host: keep them in step).
@ Cortex-M4, DSP instructions, no FPU. The tables are those of zbsoft_tab.h.
    .syntax unified
    .thumb
    .text
.macro FUNC name
    .global \name
    .thumb_func
    .type   \name, %function
    .align  2
\name:
.endm

@ uint32_t fs_kfront1(uint32_t *c, const uint32_t *p, uint32_t ph, uint32_t dw, uint32_t ng), see the C model
FUNC fs_kfront1
    push    {r4-r11, lr}
    ldr     r4, [sp, #36]
    rsb     r4, r4, #8
    lsls    r4, r4, #1
    bfi     r2, r4, #0, #4          @ the low bits of the phase count the pairs
    movs    r4, #1
    bfi     r3, r4, #0, #4
    adr.w   r12, fs_nco_1
    ldr     r4, [r1, #0]
    ldr     r6, [r1, #4]
    ldr     r7, [r1, #8]
    ldr     r8, [r1, #12]
    ldr     r9, [r1, #16]
    qadd16  r4, r4, r6
    qadd16  r7, r7, r8
    qadd16  r4, r4, r7
    qadd16  r4, r4, r9
    ldr     r5, [r1, #20]
    ldr     r6, [r1, #24]
    ldr     r7, [r1, #28]
    ldr     r8, [r1, #32]
    ldr     r9, [r1, #36]
    qadd16  r5, r5, r6
    qadd16  r7, r7, r8
    qadd16  r5, r5, r7
    qadd16  r5, r5, r9
1:
@ chips 0 and 1 of the group; r4, r5 = the last two sums
    ldr     r6, [r1, #40]
    ldr     r8, [r1, #44]
    ldr     r7, [r1, #48]
    ldr     r9, [r1, #52]
    ldr     r10, [r1, #56]
    qadd16  r6, r6, r8
    qadd16  r7, r7, r9
    qadd16  r6, r6, r7
    qadd16  r6, r6, r10
    qadd16  r5, r5, r6
    ldr     r7, [r1, #60]
    ldr     r8, [r1, #64]
    ldr     r9, [r1, #68]
    ldr     r10, [r1, #72]
    ldr     r11, [r1, #76]
    qadd16  r7, r7, r8
    qadd16  r9, r9, r10
    qadd16  r7, r7, r9
    qadd16  r7, r7, r11
    shadd16 r4, r4, r7
    shadd16 r5, r5, r4              @ the even chip
    ldr     r4, [r1, #80]!
    ldr     r8, [r1, #4]
    ldr     r9, [r1, #8]
    ldr     r10, [r1, #12]
    ldr     lr, [r1, #16]
    qadd16  r4, r4, r8
    qadd16  r9, r9, r10
    qadd16  r4, r4, r9
    qadd16  r4, r4, lr
    qadd16  r7, r7, r4
    ldr     r8, [r1, #20]
    ldr     r9, [r1, #24]
    ldr     r10, [r1, #28]
    ldr     r11, [r1, #32]
    ldr     lr, [r1, #36]
    qadd16  r8, r8, r9
    qadd16  r10, r10, r11
    qadd16  r8, r8, r10
    qadd16  r8, r8, lr
    shadd16 r6, r6, r8
    shadd16 r7, r7, r6              @ the odd chip
    lsrs    r6, r2, #25
    ldr     r6, [r12, r6, lsl #2]
    add     r2, r2, r3
    smuad   r9, r5, r6
    smusdx  r10, r7, r6
    pkhtb   r10, r10, r9, asr #16
    smusdx  r9, r5, r6
    smuad   lr, r7, r6
    pkhtb   lr, lr, r9, asr #16
    strd    r10, lr, [r0], #8
@ chips 2 and 3 of the group; r4, r8 = the last two sums
    ldr     r6, [r1, #40]
    ldr     r5, [r1, #44]
    ldr     r7, [r1, #48]
    ldr     r9, [r1, #52]
    ldr     r10, [r1, #56]
    qadd16  r6, r6, r5
    qadd16  r7, r7, r9
    qadd16  r6, r6, r7
    qadd16  r6, r6, r10
    qadd16  r8, r8, r6
    ldr     r7, [r1, #60]
    ldr     r5, [r1, #64]
    ldr     r9, [r1, #68]
    ldr     r10, [r1, #72]
    ldr     r11, [r1, #76]
    qadd16  r7, r7, r5
    qadd16  r9, r9, r10
    qadd16  r7, r7, r9
    qadd16  r7, r7, r11
    shsub16 r11, r7, r4             @ the slope of the even chip
    shadd16 r4, r4, r7
    shadd16 r8, r8, r4              @ the even chip
    ldr     r4, [r1, #80]!
    ldr     r5, [r1, #4]
    ldr     r9, [r1, #8]
    ldr     r10, [r1, #12]
    ldr     lr, [r1, #16]
    qadd16  r4, r4, r5
    qadd16  r9, r9, r10
    qadd16  r4, r4, r9
    qadd16  r4, r4, lr
    qadd16  r7, r7, r4
    ldr     r5, [r1, #20]
    ldr     r9, [r1, #24]
    ldr     r10, [r1, #28]
    ldr     lr, [r1, #32]
    qadd16  r5, r5, r9
    qadd16  r10, r10, lr
    ldr     r9, [r1, #36]
    qadd16  r5, r5, r10
    qadd16  r5, r5, r9
    shadd16 r6, r6, r5
    shadd16 r7, r7, r6              @ the odd chip
    lsrs    r6, r2, #25
    ldr     r6, [r12, r6, lsl #2]
    add     r2, r2, r3
    smuad   r9, r8, r6
    smusdx  r10, r7, r6
    pkhtb   r10, r10, r9, asr #16
    smuad   r9, r11, r6
    strd    r10, r9, [r0], #8
    tst     r2, #15
    bne     1b
    mov     r0, r2
    pop     {r4-r11, pc}
    .align 2
fs_nco_1:
    .word 0x05a00023, 0x059c006a, 0x059500b0, 0x058b00f6, 0x057d013c, 0x056c0180
    .word 0x055701c4, 0x05400206, 0x05240248, 0x05060287, 0x04e502c6, 0x04c10302
    .word 0x0499033d, 0x046f0376, 0x044203ad, 0x041303e1, 0x03e10413, 0x03ad0442
    .word 0x0376046f, 0x033d0499, 0x030204c1, 0x02c604e5, 0x02870506, 0x02480524
    .word 0x02060540, 0x01c40557, 0x0180056c, 0x013c057d, 0x00f6058b, 0x00b00595
    .word 0x006a059c, 0x002305a0, 0xffdd05a0, 0xff96059c, 0xff500595, 0xff0a058b
    .word 0xfec4057d, 0xfe80056c, 0xfe3c0557, 0xfdfa0540, 0xfdb80524, 0xfd790506
    .word 0xfd3a04e5, 0xfcfe04c1, 0xfcc30499, 0xfc8a046f, 0xfc530442, 0xfc1f0413
    .word 0xfbed03e1, 0xfbbe03ad, 0xfb910376, 0xfb67033d, 0xfb3f0302, 0xfb1b02c6
    .word 0xfafa0287, 0xfadc0248, 0xfac00206, 0xfaa901c4, 0xfa940180, 0xfa83013c
    .word 0xfa7500f6, 0xfa6b00b0, 0xfa64006a, 0xfa600023, 0xfa60ffdd, 0xfa64ff96
    .word 0xfa6bff50, 0xfa75ff0a, 0xfa83fec4, 0xfa94fe80, 0xfaa9fe3c, 0xfac0fdfa
    .word 0xfadcfdb8, 0xfafafd79, 0xfb1bfd3a, 0xfb3ffcfe, 0xfb67fcc3, 0xfb91fc8a
    .word 0xfbbefc53, 0xfbedfc1f, 0xfc1ffbed, 0xfc53fbbe, 0xfc8afb91, 0xfcc3fb67
    .word 0xfcfefb3f, 0xfd3afb1b, 0xfd79fafa, 0xfdb8fadc, 0xfdfafac0, 0xfe3cfaa9
    .word 0xfe80fa94, 0xfec4fa83, 0xff0afa75, 0xff50fa6b, 0xff96fa64, 0xffddfa60
    .word 0x0023fa60, 0x006afa64, 0x00b0fa6b, 0x00f6fa75, 0x013cfa83, 0x0180fa94
    .word 0x01c4faa9, 0x0206fac0, 0x0248fadc, 0x0287fafa, 0x02c6fb1b, 0x0302fb3f
    .word 0x033dfb67, 0x0376fb91, 0x03adfbbe, 0x03e1fbed, 0x0413fc1f, 0x0442fc53
    .word 0x046ffc8a, 0x0499fcc3, 0x04c1fcfe, 0x04e5fd3a, 0x0506fd79, 0x0524fdb8
    .word 0x0540fdfa, 0x0557fe3c, 0x056cfe80, 0x057dfec4, 0x058bff0a, 0x0595ff50
    .word 0x059cff96, 0x05a0ffdd
.size fs_kfront1, .-fs_kfront1

@ uint32_t fs_kfronts(uint32_t *c, const uint32_t *p, uint32_t ph, uint32_t dw, uint32_t ng): the same from sums of 5 samples
FUNC fs_kfronts
    push    {r4-r11, lr}
    ldr     r4, [sp, #36]
    rsb     r4, r4, #8
    lsls    r4, r4, #1
    bfi     r2, r4, #0, #4          @ the low bits of the phase count the pairs
    movs    r4, #1
    bfi     r3, r4, #0, #4
    ldr     r12, =fs_nco_1
    ldrd    r4, r5, [r1], #8
1:
    ldr     r6, [r1, #0]
    ldr     r7, [r1, #4]
    ldr     r8, [r1, #12]
    qadd16  r5, r5, r6
    shadd16 r4, r4, r7
    shadd16 r5, r5, r4              @ the even chip
    ldr     r4, [r1, #8]
    shadd16 r6, r6, r8
    qadd16  r7, r7, r4
    shadd16 r7, r7, r6              @ the odd chip
    lsrs    r6, r2, #25
    ldr     r6, [r12, r6, lsl #2]
    add     r2, r2, r3
    smuad   r9, r5, r6
    smusdx  r10, r7, r6
    pkhtb   r10, r10, r9, asr #16
    smusdx  r9, r5, r6
    smuad   lr, r7, r6
    pkhtb   lr, lr, r9, asr #16
    strd    r10, lr, [r0], #8
@ r4, r8 = the last two sums
    ldr     r6, [r1, #16]
    ldr     r7, [r1, #20]
    ldr     r5, [r1, #28]
    qadd16  r8, r8, r6
    shsub16 r11, r7, r4             @ the slope of the even chip
    shadd16 r4, r4, r7
    shadd16 r8, r8, r4              @ the even chip
    ldr     r4, [r1, #24]
    adds    r1, r1, #32
    shadd16 r6, r6, r5
    qadd16  r7, r7, r4
    shadd16 r7, r7, r6              @ the odd chip
    lsrs    r6, r2, #25
    ldr     r6, [r12, r6, lsl #2]
    add     r2, r2, r3
    smuad   r9, r8, r6
    smusdx  r10, r7, r6
    pkhtb   r10, r10, r9, asr #16
    smuad   r9, r11, r6
    strd    r10, r9, [r0], #8
    tst     r2, #15
    bne     1b
    mov     r0, r2
    pop     {r4-r11, pc}
    .ltorg
    .size fs_kfronts, . - fs_kfronts

@ uint32_t fs_kfront2(uint32_t *c, const uint32_t *p, uint32_t ph, uint32_t dw, uint32_t ng), see the C model
FUNC fs_kfront2
    push    {r4-r11, lr}
    ldr     r4, [sp, #36]
    rsb     r4, r4, #8
    lsls    r4, r4, #1
    bfi     r2, r4, #0, #4          @ the low bits of the phase count the pairs
    movs    r4, #1
    bfi     r3, r4, #0, #4
    adr.w   r12, fs_nco_1
    ldr     r4, [r1, #0]
    ldr     r6, [r1, #8]
    ldr     r7, [r1, #16]
    ldr     r8, [r1, #24]
    ldr     r9, [r1, #32]
    qadd16  r4, r4, r6
    qadd16  r7, r7, r8
    qadd16  r4, r4, r7
    qadd16  r4, r4, r9
    ldr     r5, [r1, #40]
    ldr     r6, [r1, #48]
    ldr     r7, [r1, #56]
    ldr     r8, [r1, #64]
    ldr     r9, [r1, #72]
    qadd16  r5, r5, r6
    qadd16  r7, r7, r8
    qadd16  r5, r5, r7
    qadd16  r5, r5, r9
1:
@ chips 0 and 1 of the group; r4, r5 = the last two sums
    ldr     r6, [r1, #80]
    ldr     r8, [r1, #88]
    ldr     r7, [r1, #96]
    ldr     r9, [r1, #104]
    ldr     r10, [r1, #112]
    qadd16  r6, r6, r8
    qadd16  r7, r7, r9
    qadd16  r6, r6, r7
    qadd16  r6, r6, r10
    qadd16  r5, r5, r6
    ldr     r7, [r1, #120]
    ldr     r8, [r1, #128]
    ldr     r9, [r1, #136]
    ldr     r10, [r1, #144]
    ldr     r11, [r1, #152]
    qadd16  r7, r7, r8
    qadd16  r9, r9, r10
    qadd16  r7, r7, r9
    qadd16  r7, r7, r11
    shadd16 r4, r4, r7
    shadd16 r5, r5, r4              @ the even chip
    ldr     r4, [r1, #160]!
    ldr     r8, [r1, #8]
    ldr     r9, [r1, #16]
    ldr     r10, [r1, #24]
    ldr     lr, [r1, #32]
    qadd16  r4, r4, r8
    qadd16  r9, r9, r10
    qadd16  r4, r4, r9
    qadd16  r4, r4, lr
    qadd16  r7, r7, r4
    ldr     r8, [r1, #40]
    ldr     r9, [r1, #48]
    ldr     r10, [r1, #56]
    ldr     r11, [r1, #64]
    ldr     lr, [r1, #72]
    qadd16  r8, r8, r9
    qadd16  r10, r10, r11
    qadd16  r8, r8, r10
    qadd16  r8, r8, lr
    shadd16 r6, r6, r8
    shadd16 r7, r7, r6              @ the odd chip
    lsrs    r6, r2, #25
    ldr     r6, [r12, r6, lsl #2]
    add     r2, r2, r3
    smuad   r9, r5, r6
    smusdx  r10, r7, r6
    pkhtb   r10, r10, r9, asr #16
    smusdx  r9, r5, r6
    smuad   lr, r7, r6
    pkhtb   lr, lr, r9, asr #16
    strd    r10, lr, [r0], #8
@ chips 2 and 3 of the group; r4, r8 = the last two sums
    ldr     r6, [r1, #80]
    ldr     r5, [r1, #88]
    ldr     r7, [r1, #96]
    ldr     r9, [r1, #104]
    ldr     r10, [r1, #112]
    qadd16  r6, r6, r5
    qadd16  r7, r7, r9
    qadd16  r6, r6, r7
    qadd16  r6, r6, r10
    qadd16  r8, r8, r6
    ldr     r7, [r1, #120]
    ldr     r5, [r1, #128]
    ldr     r9, [r1, #136]
    ldr     r10, [r1, #144]
    ldr     r11, [r1, #152]
    qadd16  r7, r7, r5
    qadd16  r9, r9, r10
    qadd16  r7, r7, r9
    qadd16  r7, r7, r11
    shsub16 r11, r7, r4             @ the slope of the even chip
    shadd16 r4, r4, r7
    shadd16 r8, r8, r4              @ the even chip
    ldr     r4, [r1, #160]!
    ldr     r5, [r1, #8]
    ldr     r9, [r1, #16]
    ldr     r10, [r1, #24]
    ldr     lr, [r1, #32]
    qadd16  r4, r4, r5
    qadd16  r9, r9, r10
    qadd16  r4, r4, r9
    qadd16  r4, r4, lr
    qadd16  r7, r7, r4
    ldr     r5, [r1, #40]
    ldr     r9, [r1, #48]
    ldr     r10, [r1, #56]
    ldr     lr, [r1, #64]
    qadd16  r5, r5, r9
    qadd16  r10, r10, lr
    ldr     r9, [r1, #72]
    qadd16  r5, r5, r10
    qadd16  r5, r5, r9
    shadd16 r6, r6, r5
    shadd16 r7, r7, r6              @ the odd chip
    lsrs    r6, r2, #25
    ldr     r6, [r12, r6, lsl #2]
    add     r2, r2, r3
    smuad   r9, r8, r6
    smusdx  r10, r7, r6
    pkhtb   r10, r10, r9, asr #16
    smuad   r9, r11, r6
    strd    r10, r9, [r0], #8
    tst     r2, #15
    bne     1b
    mov     r0, r2
    pop     {r4-r11, pc}
.size fs_kfront2, .-fs_kfront2

@ uint64_t fs_kcorr(const uint32_t *c): r0 = the largest of the 16 real correlations, r1 = its symbol
FUNC fs_kcorr
    push    {r4-r11, lr}
@ the chips 0 and 1 of every group: X[g] = (c1, c0). Sums and differences of the groups g and g + 4
    ldr     r1, [r0, #0]
    ldr     r2, [r0, #16]
    ldr     r3, [r0, #32]
    ldr     r4, [r0, #48]
    ldr     r5, [r0, #64]
    ldr     r6, [r0, #80]
    ldr     r7, [r0, #96]
    ldr     r8, [r0, #112]
    sadd16  r9, r1, r5
    sadd16  r10, r2, r6
    sadd16  r11, r3, r7
    sadd16  r12, r4, r8
    ssub16  r1, r1, r5
    ssub16  r2, r2, r6
    ssub16  r3, r3, r7
    ssub16  r4, r4, r8
    ssub16  r5, r9, r10             @ A[k]
    ssub16  r6, r10, r11
    ssub16  r7, r11, r12
    ssub16  r8, r12, r9
    sadd16  r9, r1, r2
    sadd16  r10, r3, r4
    ssub16  r11, r3, r4
    ssub16  r12, r2, r1
    sadd16  lr, r1, r4
    ssub16  r2, r3, r2
    sadd16  r1, r9, r11
    pkhbt   r1, r1, r11             @ B[k]
    sadd16  r3, r9, r10
    pkhbt   r3, r3, lr
    sadd16  r4, r10, r12
    pkhbt   r4, r4, r12
    ssub16  r9, r10, r9
    pkhbt   r9, r9, r2
    push    {r1, r3-r9}             @ B0 B1 B2 A0 A1 A2 A3 B3
@ the chips 2 and 3
    ldr     r1, [r0, #8]
    ldr     r2, [r0, #24]
    ldr     r3, [r0, #40]
    ldr     r4, [r0, #56]
    ldr     r5, [r0, #72]
    ldr     r6, [r0, #88]
    ldr     r7, [r0, #104]
    ldr     r8, [r0, #120]
    sadd16  r9, r1, r5
    sadd16  r10, r2, r6
    sadd16  r11, r3, r7
    sadd16  r12, r4, r8
    ssub16  r1, r1, r5
    ssub16  r2, r2, r6
    ssub16  r3, r3, r7
    ssub16  r4, r4, r8
    ssub16  r5, r12, r9
    ssub16  r6, r9, r10
    ssub16  r7, r10, r11
    ssub16  r8, r11, r12
    ssub16  r9, r9, r11
    ssub16  r10, r10, r12
    ldrd    r11, r12, [sp, #12]
    ldrd    lr, r0, [sp, #20]
    sadd16  r11, r11, r9
    sadd16  r12, r12, r10
    ssub16  lr, lr, r9
    ssub16  r0, r0, r10
    pkhbt   r5, r5, r11
    pkhbt   r6, r6, r12
    pkhbt   r7, r7, lr
    pkhbt   r8, r8, r0
    ldm     sp, {r9-r11}
    ldr     r12, [sp, #28]
    sadd16  r0, r9, r2
    sadd16  r0, r0, r4
    ssub16  r9, r9, r2
    ssub16  r9, r9, r3
    pkhbt   r9, r9, r0
    ssub16  r0, r1, r3
    sadd16  lr, r3, r4
    pkhbt   lr, lr, r0
    ssub16  r10, r10, lr
    ssub16  r0, r4, r2
    ssub16  lr, r1, r4
    pkhbt   lr, lr, r0
    sadd16  r11, r11, lr
    ssub16  r0, r12, r1
    ssub16  r0, r0, r3
    sadd16  r12, r12, r1
    sadd16  r12, r12, r2
    pkhbt   r12, r12, r0
@ V[k] = A + B, V[k + 4] = A - B, each (odd chips, even chips); the symbols k and k + 8 are their sum and difference
    add     sp, sp, #32
    movs    r1, #8                  @ best so far: value and symbol, two lanes
    mov     r2, r1
    sadd16  r0, r5, r9
    sasx    r0, r0, r0
    ssub16  r5, r5, r9
    sasx    r5, r5, r5
    add     r2, r2, #0x00040004
    ssub16  lr, r0, r5
    sel     r0, r0, r5
    sel     r1, r1, r2
    sadd16  r3, r6, r10
    sasx    r3, r3, r3
    sub     r2, r2, #0x00030003
    ssub16  lr, r0, r3
    sel     r0, r0, r3
    sel     r1, r1, r2
    ssub16  r6, r6, r10
    sasx    r6, r6, r6
    add     r2, r2, #0x00040004
    ssub16  lr, r0, r6
    sel     r0, r0, r6
    sel     r1, r1, r2
    sadd16  r3, r7, r11
    sasx    r3, r3, r3
    sub     r2, r2, #0x00030003
    ssub16  lr, r0, r3
    sel     r0, r0, r3
    sel     r1, r1, r2
    ssub16  r7, r7, r11
    sasx    r7, r7, r7
    add     r2, r2, #0x00040004
    ssub16  lr, r0, r7
    sel     r0, r0, r7
    sel     r1, r1, r2
    sadd16  r3, r8, r12
    sasx    r3, r3, r3
    sub     r2, r2, #0x00030003
    ssub16  lr, r0, r3
    sel     r0, r0, r3
    sel     r1, r1, r2
    ssub16  r8, r8, r12
    sasx    r8, r8, r8
    add     r2, r2, #0x00040004
    ssub16  lr, r0, r8
    sel     r0, r0, r8
    sel     r1, r1, r2
    asrs    r2, r0, #16
    sxth    r0, r0
    cmp     r2, r0
    itte    ge
    movge   r0, r2
    lsrge   r1, r1, #16
    uxthlt  r1, r1
    pop     {r4-r11, pc}
.size fs_kcorr, .-fs_kcorr

@ uint64_t fs_ktrack(const uint32_t *c, uint32_t k): r0 = phase error sum, r1 = timing error sum
FUNC fs_ktrack
    push    {r4-r7, lr}
    adr     r2, fs_sgn_s
    lsls    r3, r1, #28
    it      mi
    addmi   r2, r2, #120
    rsb     r1, r1, #0
    and     r1, r1, #7
    add     r2, r2, r1, lsl #3
    movs    r6, #0
    movs    r7, #0
    ldrd    r3, r4, [r2, #0]
    ldr     r5, [r0, #4]
    ldr     r12, [r0, #12]
    smlad   r6, r3, r5, r6
    smlabt  r7, r4, r12, r7
    ldrd    r3, r4, [r2, #8]
    ldr     r5, [r0, #20]
    ldr     r12, [r0, #28]
    smlad   r6, r3, r5, r6
    smlabt  r7, r4, r12, r7
    ldrd    r3, r4, [r2, #16]
    ldr     r5, [r0, #36]
    ldr     r12, [r0, #44]
    smlad   r6, r3, r5, r6
    smlabt  r7, r4, r12, r7
    ldrd    r3, r4, [r2, #24]
    ldr     r5, [r0, #52]
    ldr     r12, [r0, #60]
    smlad   r6, r3, r5, r6
    smlabt  r7, r4, r12, r7
    ldrd    r3, r4, [r2, #32]
    ldr     r5, [r0, #68]
    ldr     r12, [r0, #76]
    smlad   r6, r3, r5, r6
    smlabt  r7, r4, r12, r7
    ldrd    r3, r4, [r2, #40]
    ldr     r5, [r0, #84]
    ldr     r12, [r0, #92]
    smlad   r6, r3, r5, r6
    smlabt  r7, r4, r12, r7
    ldrd    r3, r4, [r2, #48]
    ldr     r5, [r0, #100]
    ldr     r12, [r0, #108]
    smlad   r6, r3, r5, r6
    smlabt  r7, r4, r12, r7
    ldrd    r3, r4, [r2, #56]
    ldr     r5, [r0, #116]
    ldr     r12, [r0, #124]
    smlad   r6, r3, r5, r6
    smlabt  r7, r4, r12, r7
    mov     r0, r6
    mov     r1, r7
    pop     {r4-r7, pc}
    .align 2
fs_sgn_s:
    .word 0xffff0001, 0x0001ffff, 0x00010001, 0x0001ffff, 0xffff0001, 0xffffffff
    .word 0x0001ffff, 0x00010001, 0xffffffff, 0x0001ffff, 0x0001ffff, 0xffff0001
    .word 0x0001ffff, 0xffff0001, 0xffff0001, 0xffff0001, 0xffff0001, 0x0001ffff
    .word 0x00010001, 0x0001ffff, 0xffff0001, 0xffffffff, 0x0001ffff, 0x00010001
    .word 0xffffffff, 0x0001ffff, 0x0001ffff, 0xffff0001, 0x0001ffff, 0xffff0001
    .word 0x00010001, 0xffffffff, 0xffff0001, 0xffffffff, 0x00010001, 0x0001ffff
    .word 0xffffffff, 0xffff0001, 0x0001ffff, 0xffffffff, 0xffffffff, 0x00010001
    .word 0xffffffff, 0x00010001, 0x00010001, 0x00010001, 0x00010001, 0xffffffff
    .word 0xffff0001, 0xffffffff, 0x00010001, 0x0001ffff, 0xffffffff, 0xffff0001
    .word 0x0001ffff, 0xffffffff, 0xffffffff, 0x00010001, 0xffffffff, 0x00010001
.size fs_ktrack, .-fs_ktrack
