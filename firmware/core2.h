/* The spare Cortex-M4 (CPU_S0) as a preamble searcher, see core2.c */
#ifndef CORE2_H
#define CORE2_H
#include <stdint.h>
typedef struct {
    /* written by the Wi-Fi core. seq: odd while the three words below are being changed */
    volatile uint32_t seq, run, lo, lim;    /* run: count of recorder starts; [lo, lim) = readable raw offsets */
    /* written by the spare core */
    volatile uint32_t beat;                 /* counts pieces of work and idle turns */
    volatile uint32_t done;                 /* = seq once everything in [lo, lim) is searched */
    volatile uint32_t mode;                 /* not 0: a preamble was found, the SFD is being looked for */
    volatile uint32_t hit;                  /* count of sync patterns found; the last one: */
    volatile uint32_t hrun, pos, ref, quality, gain;
    volatile int32_t w;
    volatile uint32_t srun, slo, sn;        /* C2_SUMS holds the sums [slo, sn) of that run, no more than the last C2_NSUMS */
} core2_t;
extern core2_t c2;
/* its copy of the samples, a zb_sums_t ring of 1 ms: in the RAM that is free when the stub is not the small one */
#define C2_SUMS ((uint32_t *)0x1DA000u)
#define C2_NSUMS 4096u
void c2_kill(void);
uint32_t c2_start(void);                                    /* 1: it runs */
void c2_post(uint32_t run, uint32_t lo, uint32_t lim);      /* lo == lim: hands off the ring */
#endif
