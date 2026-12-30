/* Preamble detector on the live samples of the receive path.
 *
 * An 802.15.4 preamble is one 16 us symbol eight times over. A sample s[n] (the sum of several readings of the live
 * register, 0.125 us apart: a low-pass) is multiplied by the conjugate of the sample 16 us before; over the
 * preamble all these products have the same angle (the carrier offset), so their sum S1 grows as the energy E does,
 * while for noise, Wi-Fi or BLE it stays near E / sqrt(N). The products two periods apart (S2) turn by twice that
 * angle: turned back by the angle of S1 they add to it, which halves the false hits at the same sensitivity.
 *   ratio = (|S1| + Re(S2 conj(S1^2)) / |S1|^2) / 2 / E,   fires when ratio > thr for `hold` samples.
 * Narrow-band test: Wi-Fi 6 symbols are 16 us long too and their training symbols repeat, but that signal is 20 MHz
 * wide. For a narrow signal the readings of a sample add in step, |sum|^2 = nrd x sum |reading|^2; for a wide one
 * |sum|^2 = sum |reading|^2. With a share `ratio` of narrow signal in wide noise the energy of the sums is
 * 1 / (ratio / 0.8 + nrd (1 - ratio)) of nrd x the energy of the readings; the test asks for nb/16 of that.
 * Tuned on recordings from a crowded band.
 *
 * Integer arithmetic only, no library calls: 32 x 32 -> 64 multiplications and 32-bit divisions (Cortex-M4). */
#include "det.h"

void det_reset(det_t *d)
{
    d->n = d->wi = d->run = d->part = 0;
    d->s1r = d->s1i = d->s2r = d->s2i = 0;
    d->e = d->es = d->ei = 0;
    d->ratio = 0;
}

static inline uint32_t bits64(uint64_t v)
{
    const uint32_t hi = (uint32_t)(v >> 32);
    return hi ? 64 - (uint32_t)__builtin_clz(hi) : (uint32_t)v ? 32 - (uint32_t)__builtin_clz((uint32_t)v) : 0;
}

/* |a + j b| within 4 %: 31/32 max + 13/32 min */
static inline uint32_t mag(int32_t a, int32_t b)
{
    uint32_t x = a < 0 ? -a : a, y = b < 0 ? -b : b;
    if (x < y) { const uint32_t t = x; x = y; y = t; }
    return (x * 31 + y * 13) >> 5;
}

#ifdef __arm__
__attribute__((optimize("O2")))         /* (rcp.c is built for size; this runs on every sample) */
#endif
uint32_t det_push(det_t *d, int32_t si, int32_t sq, uint32_t ei)
{
    const uint32_t L = d->lag, W = d->win, u = d->n & (DET_RING - 1), wi = d->wi;
    const int32_t ai = d->xi[(u - L) & (DET_RING - 1)], aq = d->xq[(u - L) & (DET_RING - 1)];
    const int32_t bi = d->xi[(u - 2 * L) & (DET_RING - 1)], bq = d->xq[(u - 2 * L) & (DET_RING - 1)];
    uint32_t fire = 0;
    d->xi[u] = si, d->xq[u] = sq;
    if (d->n >= 2 * L) {
        const uint32_t es = si * si + sq * sq;
        const int32_t p1r = si * ai + sq * aq, p1i = sq * ai - si * aq;
        const int32_t p2r = si * bi + sq * bq, p2i = sq * bi - si * bq;
        const uint32_t e = (es >> 1) + ((uint32_t)(ai * ai + aq * aq) >> 1);
        if (d->n >= 2 * L + W) {
            d->s1r -= d->w1r[wi], d->s1i -= d->w1i[wi], d->s2r -= d->w2r[wi], d->s2i -= d->w2i[wi];
            d->e -= d->we[wi], d->es -= d->wes[wi], d->ei -= d->wei[wi];
        }
        d->w1r[wi] = p1r, d->w1i[wi] = p1i, d->w2r[wi] = p2r, d->w2i[wi] = p2i;
        d->we[wi] = e, d->wes[wi] = es, d->wei[wi] = ei;
        d->s1r += p1r, d->s1i += p1i, d->s2r += p2r, d->s2i += p2i;
        d->e += e, d->es += es, d->ei += ei;
        d->wi = wi + 1 == W ? 0 : wi + 1;
        if (d->n >= 2 * L + (d->part ? 8 : W)) {
            /* everything scaled to 14 bits of the energy */
            const uint32_t nbit = bits64(d->e), sh = nbit > 14 ? nbit - 14 : 0;
            const uint32_t E = (uint32_t)(d->e >> sh);
            const int32_t s1r = (int32_t)(d->s1r >> sh), s1i = (int32_t)(d->s1i >> sh);
            const uint32_t a1 = mag(s1r, s1i);
            uint32_t ok = 0;
            /* cheap first: the one-period ratio alone must be within reach of the threshold */
            if (E && a1 * 64 * 2 > d->thr * E) {
                /* S2 turns by twice the angle of S1: Re(S2 conj(S1^2)) / |S1|^2 is its part in step with S1.
                 * (|S1|, |S2| <= E < 2^14: S1^2 < 2^28, taken down to 14 bits, the product fits 32 bits) */
                const int32_t s2r = (int32_t)(d->s2r >> sh), s2i = (int32_t)(d->s2i >> sh);
                const int32_t zr = (s1r * s1r - s1i * s1i) >> 14, zi = (2 * s1r * s1i) >> 14;
                const int32_t q = (int32_t)((a1 * a1) >> 14) + 1;
                const int32_t c2 = (int32_t)a1 + (s2r * zr + s2i * zi) / q;       /* 2 x the combined |.| */
                if (c2 > 0 && (uint32_t)c2 * 32 > d->thr * E) {
                    uint32_t c = (uint32_t)c2 / 2;
                    if (c > E)
                        c = E;
                    d->ratio = c * 128 / E;
                    ok = 1;
                    if (d->nb) {
                        const uint32_t ES = (uint32_t)(d->es >> sh), EI = (uint32_t)(d->ei >> sh);
                        /* ES (c / 0.8 + nrd (E - c)) > nb/16 nrd EI E */
                        ok = (uint64_t)ES * (5 * c / 4 + d->nrd * (E - c)) * 16 > (uint64_t)(d->nb * d->nrd * EI) * E;
                    }
                    if (ok && d->l1) {
                        /* one sample apart (3.2 us) over the 16 samples kept, against the ratio one period apart:
                         * a narrow emitter off the channel centre is as correlated at 3.2 us as at 16 us, the
                         * preamble is not. Second bench place (a ~40 kHz wide emitter 0.5 MHz off centre, 500
                         * false hits a second): rho1 > 0.6 rho16 rejects 87 % of its samples, 6 % of preambles */
                        int64_t cr = 0, ci = 0, en = 0;
                        for (uint32_t k = 0; k < DET_RING - 1; k++) {
                            const int32_t xr = d->xi[(u - k) & (DET_RING - 1)], xq = d->xq[(u - k) & (DET_RING - 1)];
                            const int32_t yr = d->xi[(u - k - 1) & (DET_RING - 1)], yq = d->xq[(u - k - 1) & (DET_RING - 1)];
                            cr += xr * yr + xq * yq, ci += xq * yr - xr * yq, en += xr * xr + xq * xq;
                        }
                        const uint32_t nb2 = bits64((uint64_t)en), s2 = nb2 > 24 ? nb2 - 24 : 0;
                        const uint32_t r1 = mag((int32_t)(cr >> s2), (int32_t)(ci >> s2)), e1 = (uint32_t)(en >> s2) + 1;
                        ok = (uint64_t)r1 * 128 * 64 <= (uint64_t)d->l1 * d->ratio * e1;
                    }
                }
            }
            d->run = ok ? d->run + 1 : 0;
            if (d->run >= d->hold) {
                d->run = 0;
                fire = 1;
            }
        }
    }
    d->n++;
    return fire;
}
