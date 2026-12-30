/* BASE, CODE_MAX and CB_OFF are given on the command line (Makefile) */
ENTRY(_start)
SECTIONS {
    . = BASE;
    .text : { *(.entry) *(.text*) *(.rodata*) }
    ASSERT(. <= BASE + CODE_MAX, "code too big")
    cb = BASE + CB_OFF;
    /DISCARD/ : { *(.ARM.*) *(.comment) *(.note*) }
}
