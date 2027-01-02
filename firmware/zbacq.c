/* Acquisition: finds the preamble, the symbol timing, the carrier offset and the SFD in 20 Msps samples. Meant for weak
 * frames, where no chip can be decided by itself: everything is a sum over one or more symbols.
 *
 *  1. Scan. Sums of 5 samples, pulse filter [1 2 2 1], one value per chip. Every 16 us the product with the values one
 *     symbol earlier is summed up and divided by the amplitudes, so that a burst counts no more than silence. The
 *     sums of the last 2 .. 7 symbols are compared with what noise gives; the best moment is taken, not the first.
 *  2. Fold. The phase of that sum is the turn from symbol to symbol (up to whole turns). The periods of the window are read
 *     again, turned back and added up: one symbol with up to 9 dB less noise. Here a chip is good enough to multiply
 *     with its neighbour: the sign of Im(z[n + 1] conj(z[n])) does not depend on the carrier offset, so one real
 *     correlation over the 64 half-chip shifts gives the timing. Five offsets, one turn apart, are tried at that shift.
 *  3. SFD. From there on, symbol by symbol, the sum (0) (7) (A) with the known turn. */
#include "zbacq.h"

#ifndef AQ_THR
#define AQ_THR 2200             /* |sum| / sqrt(lags), 4096 = coherent: noise alone exceeds it 50 times a second */
#endif
#ifndef AQ_QFOLD
#define AQ_QFOLD 90             /* of 256: |correlation|^2 of the folded symbol */
#endif
#ifndef AQ_QSFD
#define AQ_QSFD 90               /* of 256: |correlation| of the SFD */
#endif
#define AQ_QSURE 170
#define AQ_Q0 2800                /* of 8192: one preamble symbol */
#ifndef AQ_WAIT
#define AQ_WAIT 1                /* hops without a better window before the best one is looked at */
#endif
#ifndef AQ_BACK
#define AQ_BACK 200               /* samples from the start of the last period to where the SFD walk begins */
#endif
#ifndef AQ_STRONG
#define AQ_STRONG 2600            /* coherence (4096 = 1) from which 4 periods are enough */
#endif
#ifndef AQ_NMAX
#define AQ_NMAX 6                 /* periods folded otherwise */
#endif
#define AQ_SYM0 0x8BB53C64u       /* symbol 0, bit k = 1: chip k is a negative pulse */
#define AQ_WMIN 2
#define AQ_WMAX 7

#ifdef __arm__
#include <arm_acle.h>
#define aq_qadd16(a, b) ((uint32_t)__qadd16((int16x2_t)(a), (int16x2_t)(b)))
#define aq_qsub16(a, b) ((uint32_t)__qsub16((int16x2_t)(a), (int16x2_t)(b)))
#define aq_shadd16(a, b) ((uint32_t)__shadd16((int16x2_t)(a), (int16x2_t)(b)))
#define aq_qasx(a, b) ((uint32_t)__qasx((int16x2_t)(a), (int16x2_t)(b)))
#define aq_qsax(a, b) ((uint32_t)__qsax((int16x2_t)(a), (int16x2_t)(b)))
#define aq_smuad(a, b) ((int32_t)__smuad((int16x2_t)(a), (int16x2_t)(b)))
#define aq_smusdx(a, b) ((int32_t)__smusdx((int16x2_t)(a), (int16x2_t)(b)))
#define aq_smlald(s, a, b) __smlald((int16x2_t)(a), (int16x2_t)(b), s)
#define aq_smlsldx(s, a, b) __smlsldx((int16x2_t)(a), (int16x2_t)(b), s)
#define AQ_FN __attribute__((noinline, optimize("O2")))
#else
#define AQ_FN __attribute__((noinline))
static inline uint32_t aq_s(int32_t x) { return (uint32_t)(x > 32767 ? 32767 : x < -32768 ? -32768 : x) & 0xFFFF; }
#define AQ_H(x) ((int32_t)(int16_t)((x) >> 16))
#define AQ_L(x) ((int32_t)(int16_t)(x))
static inline uint32_t aq_qadd16(uint32_t a, uint32_t b) { return aq_s(AQ_H(a) + AQ_H(b)) << 16 | aq_s(AQ_L(a) + AQ_L(b)); }
static inline uint32_t aq_qsub16(uint32_t a, uint32_t b) { return aq_s(AQ_H(a) - AQ_H(b)) << 16 | aq_s(AQ_L(a) - AQ_L(b)); }
static inline uint32_t aq_shadd16(uint32_t a, uint32_t b)
{
    return ((uint32_t)((AQ_H(a) + AQ_H(b)) >> 1) & 0xFFFF) << 16 | ((uint32_t)((AQ_L(a) + AQ_L(b)) >> 1) & 0xFFFF);
}
static inline uint32_t aq_qasx(uint32_t a, uint32_t b) { return aq_s(AQ_H(a) + AQ_L(b)) << 16 | aq_s(AQ_L(a) - AQ_H(b)); }
static inline uint32_t aq_qsax(uint32_t a, uint32_t b) { return aq_s(AQ_H(a) - AQ_L(b)) << 16 | aq_s(AQ_L(a) + AQ_H(b)); }
static inline int32_t aq_smuad(uint32_t a, uint32_t b) { return (int32_t)((uint32_t)(AQ_L(a) * AQ_L(b)) + (uint32_t)(AQ_H(a) * AQ_H(b))); }
static inline int32_t aq_smusdx(uint32_t a, uint32_t b) { return AQ_L(a) * AQ_H(b) - AQ_H(a) * AQ_L(b); }
#define aq_smlald(s, a, b) ((s) + AQ_L(a) * AQ_L(b) + (int64_t)(AQ_H(a) * AQ_H(b)))
#define aq_smlsldx(s, a, b) ((s) + AQ_L(a) * AQ_H(b) - (int64_t)(AQ_H(a) * AQ_L(b)))
#endif

/* where the samples are */
typedef struct {
    const uint32_t *ring;
    uint32_t mask, raw0, st, lo, hi, flush;
} aq_in_t;

/* x conj(p) / 2^16; I is the high halfword, p = (cos, sin): Re = smuad, Im = Q cos - I sin = smusdx(x, p) */
static inline uint32_t aq_rot(uint32_t x, uint32_t p)
{
#ifdef __arm__
    int32_t re = aq_smuad(x, p), im = aq_smusdx(x, p);
    __asm__("pkhtb %0, %0, %1, asr #16" : "+r"(re) : "r"(im));
    return (uint32_t)re;
#else
    return ((uint32_t)aq_smuad(x, p) & 0xFFFF0000u) | (uint32_t)aq_smusdx(x, p) >> 16;
#endif
}
/* the same with a phasor of length 32767, without the loss of the factor 2 */
static inline uint32_t aq_turn(uint32_t x, uint32_t p)
{
    x = aq_rot(x, p);
    return aq_qadd16(x, x);
}

/* amp x (cos, sin) of a turn of a / 65536 */
static uint32_t aq_cis(uint32_t a, int32_t amp)
{
    int32_t v[2];
    for (uint32_t i = 0; i < 2; i++) {
        int32_t x = (int16_t)(a + (i ? 0x4000 : 0));
        if (x > 0x4000)
            x = 0x8000 - x;
        else if (x < -0x4000)
            x = -0x8000 - x;
        const int32_t z2 = (x * x) >> 14;
        const int32_t k = 25733 - ((z2 * (10538 - ((z2 * 1191) >> 14))) >> 14);
        const int32_t s = (((x * k) >> 14) * amp + 8192) >> 14;
        v[i] = s > amp ? amp : s < -amp ? -amp : s;
    }
    return (uint32_t)v[1] << 16 | ((uint32_t)v[0] & 0xFFFF);
}

/* the turn of re + j im, 65536 = one, within 0.3 degree */
static uint32_t aq_angle(int32_t re, int32_t im)
{
    const uint32_t ar = (uint32_t)(re < 0 ? -re : re), ai = (uint32_t)(im < 0 ? -im : im);
    uint32_t lo = ar < ai ? ar : ai, hi = ar < ai ? ai : ar;
    if (!hi)
        return 0;
    const uint32_t sh = (uint32_t)__builtin_clz(hi);
    lo = lo << sh >> 1, hi = hi << sh >> 15;
    const int32_t t = (int32_t)(lo / hi);
    int32_t a = (t * (8192 + 2847) - t * ((2847 * t) >> 14)) >> 14;
    if (ai > ar)
        a = 0x4000 - a;
    if (re < 0)
        a = 0x8000 - a;
    return (uint32_t)(im < 0 ? -a : a) & 0xFFFF;
}

static uint32_t aq_sqrt(uint32_t x)
{
    if (x < 2)
        return x;
    uint32_t y = 1u << ((33 - (uint32_t)__builtin_clz(x)) >> 1);    /* >= the root */
    for (uint32_t i = 0; i < 4; i++)
        y = (y + x / y) >> 1;
    return y;
}

/* n phasors AQ_ROT long, step apart (65536 = one turn) */
#define AQ_ROT 4096
static void aq_rots(uint32_t *r, uint32_t step, uint32_t n)
{
    const uint32_t s = aq_cis(0u - step, 32767);
    uint32_t p = 32767u << 16;
    for (uint32_t i = 0; i < n; i++) {
        r[i] = aq_shadd16(aq_shadd16(aq_shadd16(p, 0), 0), 0);
        p = aq_qadd16(aq_turn(p, s), 0x00010001u);              /* (+ what the cut costs; without it they shrink) */
    }
}

/* ------ the three loops over samples; each exists for a ring with every sample once and twice (s = 1, 2)
 * and for a ring of sums of 5 (s = 0) ------
 * All start from sums of 5 samples, the first step of the filter. The pulse of a chip takes 4 of them, [1 2 2 1] / 4;
 * the next chip begins 2 later. They read one contiguous piece of the ring. */
#define AQ_SUM5(p, s) aq_qadd16(aq_qadd16(aq_qadd16(aq_qadd16((p)[0], (p)[s]), (p)[2 * (s)]), (p)[3 * (s)]), (p)[4 * (s)])
#define AQ_B(p, i, s) ((s) ? AQ_SUM5((p) + 5 * (i) * (s), (s) ? (s) : 1) : (p)[i])      /* sum i from p on */
#define AQ_NEXT(s) ((s) ? 10 * (s) : 2)                                                 /* two sums on */
#define AQ_MF(b0, b1, b2, b3) aq_shadd16(aq_shadd16(b0, b3), aq_qadd16(b1, b2))

/* scan: n chips from p; the sums of their products with the chips in z, one symbol older, which they replace */
#define AQ_LAG(name, S) \
static AQ_FN void name(int64_t *s, uint32_t *z, const uint32_t *p, uint32_t n) \
{ \
    int64_t re = s[0], im = s[1], e = s[2]; \
    uint32_t b0 = AQ_B(p, 0, S), b1 = AQ_B(p, 1, S); \
    for (const uint32_t *end = z + n; z != end;) { \
        p += AQ_NEXT(S); \
        const uint32_t b2 = AQ_B(p, 0, S), b3 = AQ_B(p, 1, S), x = AQ_MF(b0, b1, b2, b3), y = *z; \
        *z++ = x; \
        re = aq_smlald(re, x, y); \
        im = aq_smlsldx(im, x, y); \
        e = aq_smlald(e, x, x); \
        b0 = b2, b1 = b3; \
    } \
    s[0] = re, s[1] = im, s[2] = e; \
}

/* fold: n sums, turned back by one phasor, added to f */
#define AQ_FOLD(name, S) \
static AQ_FN void name(uint32_t *f, const uint32_t *p, uint32_t ph, uint32_t n) \
{ \
    for (const uint32_t *end = f + (n & ~1u); f != end; p += AQ_NEXT(S), f += 2) { \
        f[0] = aq_qadd16(f[0], aq_rot(AQ_B(p, 0, S), ph)); \
        f[1] = aq_qadd16(f[1], aq_rot(AQ_B(p, 1, S), ph)); \
    } \
    if (n & 1) { \
        f[0] = aq_qadd16(f[0], aq_rot(AQ_B(p, 0, S), ph)); \
    } \
}

/* SFD walk: n chips, turned back, to z; returns their energy / 32 */
#define AQ_CHIPS(name, S) \
static AQ_FN uint32_t name(uint32_t *z, const uint32_t *p, const uint32_t *rot, uint32_t n) \
{ \
    uint32_t e = 0, b0 = AQ_B(p, 0, S), b1 = AQ_B(p, 1, S); \
    for (const uint32_t *end = z + n; z != end;) { \
        p += AQ_NEXT(S); \
        const uint32_t b2 = AQ_B(p, 0, S), b3 = AQ_B(p, 1, S), x = aq_rot(AQ_MF(b0, b1, b2, b3), *rot++); \
        *z++ = x; \
        e += (uint32_t)aq_smuad(x, x) >> 5; \
        b0 = b2, b1 = b3; \
    } \
    return e; \
}
#ifndef AQ_ASM
AQ_LAG(aq_lag0, 0)
AQ_LAG(aq_lag1, 1)
AQ_LAG(aq_lag2, 2)
#else
void aq_lag0(int64_t *s, uint32_t *z, const uint32_t *p, uint32_t n);
void aq_lag1(int64_t *s, uint32_t *z, const uint32_t *p, uint32_t n);       /* zbacqs.S */
void aq_lag2(int64_t *s, uint32_t *z, const uint32_t *p, uint32_t n);
#endif
AQ_FOLD(aq_fold0, 0)
AQ_FOLD(aq_fold1, 1)
AQ_FOLD(aq_fold2, 2)
AQ_CHIPS(aq_chips0, 0)
AQ_CHIPS(aq_chips1, 1)
AQ_CHIPS(aq_chips2, 2)

/* real correlation with the chip-to-chip turns of symbol 0 (++-- ---- +++- ++++ -+-+ ++-- ++-+ +--+) at all 32 shifts,
 * two sets of timings at once in the halfwords of d; d[32 .. 63] = scratch. r = [even, odd] shift results */
static AQ_FN uint32_t aq_shift(const uint32_t *d, int16_t *r)
{
    uint32_t t[2 * 64], *const p = t, *const m = t + 64, bi = 0;
    for (uint32_t i = 0; i < 32; i++) {
        const uint32_t x = d[i], y = d[(i + 1) & 31];
        p[i] = p[i + 32] = aq_qadd16(x, y);
        m[i] = m[i + 32] = aq_qsub16(x, y);
    }
    int32_t bv = INT32_MIN;
    for (uint32_t i = 0; i < 32; i++) {
        const uint32_t *P = p + i, *M = m + i;
        uint32_t a = aq_qadd16(P[0], P[20]), s = aq_qadd16(P[2], P[22]);    /* ++-- */
        s = aq_qadd16(s, aq_qadd16(P[4], P[6]));                            /* ---- */
        a = aq_qadd16(a, aq_qadd16(P[8], M[10]));                           /* +++- */
        a = aq_qadd16(a, aq_qadd16(P[12], P[14]));                          /* ++++ */
        s = aq_qadd16(s, aq_qadd16(M[16], M[18]));                          /* -+-+ */
        a = aq_qadd16(a, aq_qsub16(P[24], M[26]));                          /* ++-+ */
        a = aq_qadd16(a, aq_qsub16(M[28], M[30]));                          /* +--+ */
        a = aq_qsub16(a, s);
        const int32_t h = (int32_t)a >> 16, l = (int16_t)a;
        r[2 * i] = (int16_t)h, r[2 * i + 1] = (int16_t)l;
        if (h > bv)
            bv = h, bi = 2 * i;
        if (l > bv)
            bv = l, bi = 2 * i + 1;
    }
    return bi;
}

/* correlation of symbol k (k + 8: the same with the odd chips inverted) with chips turned back and summed in groups of 4:
 * d[4 g ..] = c0 + c2, c0 - c2, c1 + c3, c1 - c3, written twice so that a rotation is an offset; cf. fs_pair() */
static AQ_FN uint32_t aq_corr(const uint32_t *d, uint32_t k)
{
    d += 4 * (k & 7);
    uint32_t e = aq_qadd16(d[1], d[5]), o = aq_qsub16(d[2], d[7]);
    e = aq_qadd16(e, d[9]), o = aq_qadd16(o, d[11]);
    e = aq_qsub16(e, d[13]), o = aq_qsub16(o, d[15]);
    e = aq_qsub16(e, d[16]), o = aq_qadd16(o, d[18]);
    e = aq_qsub16(e, d[21]), o = aq_qsub16(o, d[22]);
    e = aq_qsub16(e, d[25]), o = aq_qsub16(o, d[26]);
    e = aq_qadd16(e, d[28]), o = aq_qadd16(o, d[31]);
    return k & 8 ? aq_qsax(e, o) : aq_qasx(e, o);
}

/* the contiguous piece of the ring at word i: *n = how many units of u samples (+ tail) fit in front of the wrap */
static const uint32_t *aq_run(const aq_in_t *r, uint32_t o, uint32_t u, uint32_t tail, uint32_t *n)
{
    if (!r->st)                                 /* sums: up to 2 samples beside o; no wrap within a symbol, see zb_sums_t */
        return r->ring + ((o + 2) / 5 & r->mask);
    const uint32_t i = (r->raw0 + r->st * o) & r->mask, w = r->mask + 1 - i;
    if (w < (u * *n + tail) * r->st)
        *n = w < tail * r->st ? 0 : (w / r->st - tail) / u;
    return r->ring + i;
}

void zb_acq_reset(zb_acq_t *q, uint32_t at)
{
    q->at = at;
    q->mode = q->fn = q->n = q->k = q->best = q->since = q->failed = 0;
    q->s[0] = q->s[1] = q->s[2] = 0;
}

/* the window q->bat, q->bw, q->bph: one symbol out of all its periods. First what is to be added up. 0: too little is left */
static uint32_t aq_fold_begin(zb_acq_t *q, const aq_in_t *r)
{
    uint32_t *const f = q->f, n = q->bw + 1, at = q->bat;
    for (uint32_t i = 0; i < 64; i++)
        f[i] = 0;
    const uint32_t sure = q->failed > (uint32_t)AQ_STRONG * AQ_STRONG * q->bw ? 4 : AQ_NMAX;
    for (; n && (n > sure || (int32_t)(at - r->lo) < 0); n--)   /* gone already, or not needed */
        at += 320;
    q->fat = at, q->fn = n, q->fi = 0;
    return n >= 2;
}

/* then one period */
static void aq_fold_step(zb_acq_t *q, const aq_in_t *r)
{
    uint32_t *const f = q->f;
    const uint32_t i = q->fi++, at = q->fat;
    if ((int32_t)(at + 320 * i - r->lo) >= 0) {                 /* (the bank it is in may have gone since the step before) */
        const uint32_t h = q->hops - (q->at - at) / 320 + i;    /* its hop, for the amplitude */
        /* every period to the same level: what disturbs one of them must not decide the sum */
        const uint32_t a = 20000000u / (q->a[h % AQ_AMPS] + 1u), ph = aq_cis(q->bph * i, (int32_t)(a > 32767 ? 32767 : a));
        for (uint32_t k = 0; k < 64;) {
            uint32_t m = 64 - k;
            const uint32_t *p = aq_run(r, at + 320 * i + 5 * k, 5, 0, &m);
            if (!m)                                             /* (the one that wraps is left out) */
                m = 1;
            else if (!r->st)
                aq_fold0(f + k, p, ph, m);
            else if (r->st == 2)
                aq_fold2(f + k, p, ph, m);
            else
                aq_fold1(f + k, p, ph, m);
            k += m;
        }
    }
}

/* and the symbol's timing and carrier offset */
static uint32_t aq_verify(zb_acq_t *q)
{
    uint32_t *const f = q->f, d[32];
    const uint32_t at = q->fat;
    /* the filter, around the period: what follows it is its beginning, one symbol later = turned on by the phase */
    const uint32_t on = aq_cis(0u - q->bph, 32767);
    for (uint32_t i = 0; i < 3; i++)
        f[64 + i] = aq_turn(f[i], on);
    for (uint32_t i = 0; i < 64; i++)
        f[i] = AQ_MF(f[i], f[i + 1], f[i + 2], f[i + 3]);
    for (uint32_t i = 0; i < 2; i++)
        f[64 + i] = aq_turn(f[i], on);
    uint32_t en = 0;
    for (uint32_t i = 0; i < 64; i++)
        en += (uint32_t)aq_smuad(f[i], f[i]) >> 8;
    uint32_t sh = 0;                                            /* mean power -> below 2^9 */
    while (en >> (sh + 7))                                      /* (en = 64 / 256 of it) */
        sh++;
    for (uint32_t i = 0; i < 32; i++) {
        int32_t x = aq_smusdx(f[2 * i + 2], f[2 * i]) >> sh, y = aq_smusdx(f[2 * i + 3], f[2 * i + 1]) >> sh;
        d[i] = (uint32_t)x << 16 | ((uint32_t)y & 0xFFFF);
    }
    int16_t c[64];
    const uint32_t s = aq_shift(d, c);
    /* the chips there in 8 groups of 4, turned back by what is known. The whole turns per symbol that are not: 5 of
     * them are tried, the bins -2 .. 2 of a DFT over the groups */
    uint32_t v[8], rot[8], e2 = 0, sg = AQ_SYM0;
    aq_rots(rot, (uint32_t)((int16_t)q->bph >> 3), 8);
    for (uint32_t g = 0, k = s; g < 8; g++, k += 8, sg >>= 4) {
        uint32_t x[4];
        for (uint32_t i = 0; i < 4; i++) {
            x[i] = f[(k + 2 * i) & 63];
            e2 += (uint32_t)aq_smuad(x[i], x[i]) >> 8;
            if (k + 2 * i > 63)
                x[i] = aq_turn(x[i], on);
            if (sg >> i & 1)
                x[i] = aq_qsub16(0, x[i]);
        }
        v[g] = aq_rot(aq_qasx(aq_qadd16(x[0], x[2]), aq_qadd16(x[1], x[3])), rot[g]);
    }
    for (uint32_t i = 0; i < 4; i++) {
        const uint32_t x = v[i], y = v[i + 4];
        v[i] = aq_qadd16(x, y), v[i + 4] = aq_qsub16(x, y);
    }
    uint32_t bin[5], bv = 0;
    int32_t bw = 0;
    bin[2] = aq_qadd16(aq_qadd16(v[0], v[1]), aq_qadd16(v[2], v[3]));
    bin[4] = aq_qasx(aq_qsub16(v[0], v[2]), aq_qsub16(v[1], v[3]));           /* e - j o: + 2 turns */
    bin[0] = aq_qsax(aq_qsub16(v[0], v[2]), aq_qsub16(v[1], v[3]));
    bin[3] = aq_qadd16(aq_qasx(v[4], v[6]), aq_turn(aq_qasx(v[5], v[7]), 23170u << 16 | 23170u));
    bin[1] = aq_qadd16(aq_qsax(v[4], v[6]), aq_turn(aq_qsax(v[5], v[7]), 23170u << 16 | (uint16_t)-23170));
    for (int32_t k = 0; k < 5; k++) {
        const uint32_t m = (uint32_t)aq_smuad(bin[k], bin[k]) >> 6;             /* (|sum| / 16)^2 / 64 */
        if (m > bv)
            bv = m, bw = (int16_t)q->bph + (k - 2) * 65536;
    }
    q->quality = bv / ((e2 >> 9) + 1);                          /* |sum|^2 / (32 x energy) x 256 */
    q->w = bw;
    if (q->quality < AQ_QFOLD)
        return 0;
    /* between the half chips: the parabola through the three values around the top */
    const int32_t l = c[(s - 1) & 63], m = c[s], n1 = c[(s + 1) & 63], den = 2 * m - l - n1;
    const int32_t t = den > 0 ? ((n1 - l) * 10 / den + 2 + 8) / 4 - 2 : 0;       /* 5 x (h - l) / (2 den) */
    q->pos = at + 5 * s + (uint32_t)t;
    return 1;
}

/* The chips of the 320 samples from p on that are readable in [lo, hi) and not done yet: [*i, return value). A chip
 * takes 20 samples. What lies across lo is lost: a chip or two of 32 where a bank of the ring ends, no more. */
static uint32_t aq_part(uint32_t p, uint32_t lo, uint32_t hi, uint32_t *i)
{
    int32_t a = (int32_t)(lo - p), b = (int32_t)(hi - p) - 10;
    if (a > (int32_t)(10 * *i))
        *i = a >= 320 ? 32 : ((uint32_t)a + 9) / 10;
    return b < 10 ? 0 : b >= 320 ? 32 : (uint32_t)b / 10;
}

/* SFD walk, one symbol (or what is readable of it). 0: wait for more samples, 1: go on, 2: over */
static uint32_t aq_walk(zb_acq_t *q, const aq_in_t *r)
{
    uint32_t i = q->k;
    const uint32_t m = aq_part(q->pos, r->lo, r->hi, &i);
    if (m < 32 && (!(r->flush & AQ_FLUSH) || m <= i))
        return 0;
    if (m > i) {
        uint32_t d[64];
        for (uint32_t k = 0; k < 32; k++)
            d[k] = 0;
        while (i < m) {
            uint32_t n = m - i;
            const uint32_t *p = aq_run(r, q->pos + 10 * i, 10, 10, &n);
            if (!n)
                n = 1;
            else
                q->e += (!r->st ? aq_chips0 : r->st == 2 ? aq_chips2 : aq_chips1)(d + i, p, q->z + i, n);
            i += n;
        }
        for (uint32_t *g = d; g < d + 32; g += 4) {
            const uint32_t c0 = g[0], c1 = g[1], c2 = g[2], c3 = g[3];
            g[0] = g[32] = aq_qadd16(c0, c2), g[1] = g[33] = aq_qsub16(c0, c2);
            g[2] = g[34] = aq_qadd16(c1, c3), g[3] = g[35] = aq_qsub16(c1, c3);
        }
        q->v[0] = aq_qadd16(q->v[0], aq_corr(d, 0));
        q->v[1] = aq_qadd16(q->v[1], aq_corr(d, 7));
        q->v[2] = aq_qadd16(q->v[2], aq_corr(d, 10));
    }
    q->k = m;
    if (m < 32)
        return 0;
    const int32_t a = (int32_t)aq_sqrt(q->e) + 1;
    uint32_t v[3];
    for (i = 0; i < 3; i++) {                       /* to unit energy: 8192 = no noise */
        v[i] = (uint32_t)(((int32_t)q->v[i] >> 16) * 256 / a) << 16 | ((uint32_t)((int16_t)q->v[i] * 256 / a) & 0xFFFF);
        q->v[i] = 0;
    }
    q->e = q->k = 0;
    /* u[0] = 0, 7 ending with the symbol before this one, u[1] = 0 there; turned on to this one */
    const uint32_t on = aq_cis((uint32_t)-q->w, 32767);
    const uint32_t s0 = aq_turn(q->u[0], on), s1 = aq_turn(q->u[1], on);
    const uint32_t t = aq_qadd16(s0, v[2]), c = aq_sqrt((uint32_t)aq_smuad(t, t)) / 96;
    q->pos += 320;
    if (++q->sym > 1 && c > q->quality)
        q->quality = c, q->cpos = q->pos, q->ref = t, q->level = (uint32_t)a;
    q->u[0] = aq_qadd16(s1, v[1]);
    q->u[1] = v[0];
    if ((uint32_t)aq_smuad(v[0], v[0]) < AQ_Q0 * AQ_Q0)
        q->dead++;
    /* over: a sure one, or a good one that the next symbol did not beat, with no preamble in it, or the preamble is long gone */
    return q->quality >= AQ_QSURE || (q->quality >= q->need && q->cpos != q->pos && q->dead > 1) || q->dead > 3 || q->sym > 12 ? 2 : 1;
}

/* one hop of 32 chips (or what is readable of it). 0: wait, 1: done */
static uint32_t aq_hop(zb_acq_t *q, const aq_in_t *r)
{
    uint32_t i = q->k;
    const uint32_t m = aq_part(q->at, r->lo, r->hi, &i);
    if (m < 32 && (!(r->flush & AQ_FLUSH) || m <= i))
        return 0;
    for (uint32_t k = q->k; k < i; k++)
        q->z[k] = 0;
    while (i < m) {
        uint32_t n = m - i;
        const uint32_t *p = aq_run(r, q->at + 10 * i, 10, 10, &n);
        if (!n)
            q->z[i] = 0, n = 1;
        else
            (!r->st ? aq_lag0 : r->st == 2 ? aq_lag2 : aq_lag1)(q->s, q->z + i, p, n);
        i += n;
    }
    q->k = m;
    if (m < 32)
        return 0;
    q->k = 0;
    q->at += 320;
    const uint32_t a = aq_sqrt((uint32_t)((uint64_t)q->s[2] >> 5)) + 1, hp = q->hops++;
    q->a[hp % AQ_AMPS] = (uint16_t)a;
    /* the lag product over the two amplitudes, 4096 = the same waveform twice */
    uint32_t g = a * q->a[(hp - 1) % AQ_AMPS], sh = (uint32_t)__builtin_clz(g | 1);
    sh = sh < 2 ? 0 : sh > 13 ? 12 : sh - 1;
    g = (g >> (12 - sh)) + 1;
    q->p[hp % AQ_HIST] = (uint32_t)(((int32_t)(q->s[0] >> 5) << sh) / (int32_t)g) << 16 |
                         ((uint32_t)(((int32_t)(q->s[1] >> 5) << sh) / (int32_t)g) & 0xFFFF);
    q->s[0] = q->s[1] = q->s[2] = 0;
    if (q->n <= AQ_WMAX)
        q->n++;
    int32_t x = 0, y = 0;
    uint32_t top = 0;
    for (uint32_t w = 1; w < q->n; w++) {
        const uint32_t v = q->p[(hp + 1 - w) % AQ_HIST];
        x += (int32_t)v >> 16, y += (int16_t)v;
        if (w < AQ_WMIN)
            continue;
        const uint32_t t = (uint32_t)(x * x + y * y) / w;
        if (t <= top)
            continue;
        top = t;
        if (t > (uint32_t)AQ_THR * AQ_THR && t > q->best &&
            (t > q->failed || (int32_t)(q->at - 320 * (w + 1) - q->fend) >= 0)) {
            q->best = t, q->bw = w, q->bph = aq_angle(x, y);
            q->bat = q->at - 320 * (w + 1);
            q->since = 0;
        }
    }
    if (top < (uint32_t)AQ_THR * AQ_THR)
        q->failed = 0;
    return 1;
}

uint32_t zb_acq(zb_acq_t *q, const uint32_t *ring, uint32_t mask, uint32_t raw0, uint32_t st, uint32_t lo, uint32_t hi,
                uint32_t flush)
{
    const aq_in_t in = {ring, mask, raw0, st, lo, hi, flush};
    for (;;) {
        /* samples were lost: start again. (The last chip of a symbol ends 10 samples after it: that one may be gone) */
        if (!q->fn && (int32_t)(lo - (q->mode ? q->pos : q->at)) >= 330)
            zb_acq_reset(q, lo);
        if (q->mode) {
            const uint32_t r = aq_walk(q, &in);
            if (r == 0)
                return AQ_MORE;
            if (flush & AQ_STEP && r == 1)
                return AQ_BUSY;
            if (r == 2) {
                q->mode = q->n = 0;               /* (the phasors took the place of the last hop) */
                if (q->quality >= q->need) {
                    q->pos = q->cpos;
                    return AQ_FOUND;
                }
            }
            continue;
        }
        if (!q->fn) {
            if (aq_hop(q, &in)) {
                if (!q->best || ++q->since <= AQ_WAIT) {
                    if (flush & AQ_STEP)
                        return AQ_BUSY;
                    continue;
                }
            } else if (!(flush & AQ_FLUSH) || !q->best)
                return AQ_MORE;
            q->nfold++;
            q->failed = q->best;
            q->fend = q->bat + 320 * q->bw;         /* (a later one need not be better) */
            q->best = q->since = 0;
            if (!aq_fold_begin(q, &in)) {
                q->fn = 0;
                continue;
            }
        }
        while (q->fi < q->fn) {
            aq_fold_step(q, &in);
            if (flush & AQ_STEP)
                return AQ_BUSY;
        }
        q->fn = 0;
        if (aq_verify(q)) {
            q->nsfd++;
            /* the preamble ends within the last period of the window or up to half a period later */
            const uint32_t from = q->bat + 320 * q->bw - AQ_BACK - (q->failed > (uint32_t)AQ_STRONG * AQ_STRONG * q->bw ? 0 : 320);
            while ((int32_t)(q->pos - from) < 0 || (int32_t)(q->pos + 280 - lo) < 0)
                q->pos += 320;
            /* the SFD should look as good as the preamble did: the coherence of two symbols is the square of what one
             * has with the template. 0.6 of that, but not less than AQ_QSFD */
            const uint32_t c = aq_sqrt(aq_sqrt(q->failed / q->bw)) * 77 / 32;
            q->need = c > AQ_QSFD ? c : AQ_QSFD;
            q->mode = 1, q->sym = q->dead = q->quality = q->k = q->e = 0;
            q->u[0] = q->u[1] = q->v[0] = q->v[1] = q->v[2] = 0;
            q->s[0] = q->s[1] = q->s[2] = 0;
            aq_rots(q->z, (uint32_t)((q->w + 16) >> 5), 32);
        }
        if (flush & AQ_STEP)
            return AQ_BUSY;
    }
}
