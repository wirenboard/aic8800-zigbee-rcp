/* Acquisition of an 802.15.4 frame in 20 Msps samples by its preamble, see zbacq.c */
#ifndef ZBACQ_H
#define ZBACQ_H
#include <stdint.h>

#define AQ_HIST 8               /* lag products kept (periods) */
#define AQ_AMPS 16              /* amplitudes kept: a window and the hops until it is looked at */

typedef struct {
    /* input position */
    uint32_t at;                /* raw offset of the next sample to scan */
    /* result, valid after AQ_FOUND (pos, w also while the SFD is still to come) */
    uint32_t pos;               /* raw offset of the first sample of the first pulse of the PHR */
    int32_t w;                  /* carrier offset, turn per symbol, 65536 = one turn */
    uint32_t quality;           /* of the sync (last preamble symbol + SFD), 256 = no noise */
    uint32_t ref, level;        /* correlation with the SFD, I << 16 | Q, turned to its last symbol: 24576 = no noise;
                                 * the amplitude of a chip there, signal + noise, [1 2 2 1] / 64 */
    /* counters */
    uint32_t nfold, nsfd;       /* preamble candidates looked at; of them confirmed by the template */
    /* state */
    uint32_t mode;              /* 0 scan, 1 SFD walk */
    uint32_t k;                 /* chips done of the current hop or symbol */
    uint32_t hops;              /* hops done: index into p[] and a[] */
    uint32_t n;                 /* hops in the history */
    uint32_t best, since, failed, fend;
    uint32_t bat, bw, bph;      /* best window: raw offset of its first period, lags, phase */
    uint32_t sym, dead, need, cpos, u[2], v[3], e;    /* SFD walk */
    int64_t s[3];               /* lag product and energy of the current hop */
    uint32_t p[AQ_HIST];        /* normalized lag products */
    uint16_t a[AQ_AMPS];        /* amplitudes of the hops */
    uint32_t fat, fi, fn, f[67];    /* fold: raw offset of the first period, done, total (0 = no fold under way), sums */
    uint32_t z[32];             /* the chips of the last hop; SFD walk: the phasors */
} zb_acq_t;

#define AQ_MORE 0               /* all samples up to hi are used; call again with a larger hi */
#define AQ_FOUND 1
#define AQ_BUSY 2               /* AQ_STEP only: one piece is done, call again */
#define AQ_FLUSH 1              /* flush: bits */
#define AQ_STEP 2

void zb_acq_reset(zb_acq_t *q, uint32_t at);
/* ring word of raw offset o: ring[(raw0 + st * o) & mask]; st = 1, or 2 for a ring with every sample stored twice.
 * st = 0: the ring holds sums of 5 samples, zb_sums_t; lo, hi and the offset given to zb_acq_reset() are multiples of 5.
 * [lo, hi) = readable raw offsets. flush: hi is a border behind which the samples before it will be gone: look at a
 * preamble that is not over yet. AQ_STEP: return after every piece of work (about 5000 instructions at most): the MAC
 * loop has to switch the banks of the recorder in time. After AQ_FOUND: zb_acq_reset() before the next search. */
uint32_t zb_acq(zb_acq_t *q, const uint32_t *ring, uint32_t mask, uint32_t raw0, uint32_t st, uint32_t lo, uint32_t hi,
                uint32_t flush);
#endif
