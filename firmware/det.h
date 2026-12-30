/* Preamble detector on the live samples of the receive path (see det.c). Shared by the stub (rcp.c) and by the
 * bench on the host, so the code that is measured on recordings is the code that runs. */
#ifndef DET_H
#define DET_H
#include <stdint.h>

#define DET_WMAX 40             /* products in the window */
#define DET_RING 16             /* samples kept (two periods back: 2 x lag <= 12) */

typedef struct {
    /* settings */
    uint32_t lag;               /* samples in 16 us: 6 (one sample in 2.67 us) or 5 (in 3.2 us) */
    uint32_t win;               /* products in the window, <= DET_WMAX (about 107 us) */
    uint32_t thr;               /* threshold of the periodicity ratio, x 1/64 */
    uint32_t hold;              /* samples the ratio must hold */
    uint32_t nrd;               /* readings summed into a sample (for the narrow-band test) */
    uint32_t nb;                /* narrow-band test, x 1/16 of what a narrow signal of that ratio would give; 0 = off */
    uint32_t l1;                /* one-sample test: no hit if |sum x[n] x*[n-1]| > l1/64 of the energy over the last
                                 * 16 samples (a narrow emitter off the channel centre; the preamble is not
                                 * correlated at 3.2 us); 0 = off */
    /* state */
    uint32_t part;              /* decide on a part of the window (>= 8 products): set after a reset at a strong
                                 * burst, whose AGC step would spoil a full window for most of the preamble */
    uint32_t n, wi, run;
    int16_t xi[DET_RING], xq[DET_RING];
    int64_t s1r, s1i, s2r, s2i;                 /* sums of x[n] conj(x[n - lag]) and of x[n] conj(x[n - 2 lag]) */
    uint64_t e, es, ei;                         /* energy of the pairs, of the samples, of the single readings */
    int32_t w1r[DET_WMAX], w1i[DET_WMAX], w2r[DET_WMAX], w2i[DET_WMAX];
    uint32_t we[DET_WMAX], wes[DET_WMAX], wei[DET_WMAX];
    uint32_t ratio;             /* the last ratio, x 1/128 (for the log) */
} det_t;

void det_reset(det_t *d);
/* one sample: (si, sq) = sum of the readings, ei = sum of their |.|^2. Returns 1 when the detector fires */
uint32_t det_push(det_t *d, int32_t si, int32_t sq, uint32_t ei);
#endif
