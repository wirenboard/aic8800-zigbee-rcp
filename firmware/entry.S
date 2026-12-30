    .syntax unified
    .thumb
    .section .entry, "ax"
    .global _start
    .thumb_func
_start:                         @ same context as the firmware handler: r0-r3 = its arguments, lr = its caller
    push {r0-r3, r4, lr}
    bl stub_main
    mov r12, r0
    pop {r0-r3, r4, lr}
    bx r12
