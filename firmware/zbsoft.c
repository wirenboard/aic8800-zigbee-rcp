/* Soft-decision frame decoder for the 20 Msps path, included by zbdemod.c (-DZB_SOFTDEC). zb_fdec() uses it
 * for frames whose sync pattern had more than FS_MINERR chip errors; the others go to the old decoder, which is twice
 * as fast and loses nothing there.
 *
 * zb_fd() uses 4 of the 10 samples of a chip and decides every chip by itself; 31 such decisions then vote for a
 * symbol. Here nothing is decided before the whole symbol is in: every sample goes through a filter matched to the
 * chip pulse, and the 32 chips are correlated with all 16 symbols. On synthetic noise that is worth about 9 dB. It needs
 * the carrier offset, which the old decoder did not: over one symbol, 20 kHz are a third of a turn.
 *
 *   samples --5-sums--> 4 Msps --[1 2 2 1]/4--> one value per chip --turn back the carrier--> one REAL number per chip
 *                                                                                      --> 16 real correlations
 *
 * - Start (fs_start): carrier offset and phase from the last 3 symbols of preamble + SFD, which are known. With fewer
 *   than 2 of them in the ring: 13 trial offsets (fs_offset), on the first symbols of the frame if need be.
 * - Then a phase loop and a timing loop, both fed by the decided symbol (fs_symbol).
 *
 * The 16 symbols are 8 rotations by 4 chips, and the same 8 with the odd chips inverted.
 * Complex values are packed as everywhere here, I in the high halfword. */
#define FS_NG 68                                    /* 5-sums in a symbol: 1 early, 2 x 32 + 2, 1 late */
#define FS_NEED (5 * FS_NG)
#define FS_AMP 1448                                 /* of the derotating phasor: the correlation of 32 chips fits */
#define FS_NF 13
#define FS_DF 683                                   /* 20.8 kHz as a turn per chip, 65536 = one turn */
#define FS_BADQ 46                                  /* quality (x/256) below this: no symbol there; noise gives ~30 */
#define FS_BADLIM 24
#ifndef FS_OFS
#define FS_OFS -8                                   /* from the first word zb_fd() would read to the start of the pulse */
#endif
#ifndef FS_MINERR
#define FS_MINERR 3
#endif
#ifndef FS_TLIM
#define FS_TLIM 200
#endif

#ifdef __arm__
#include <arm_acle.h>
#define fs_qadd16(a, b) ((uint32_t)__qadd16((int16x2_t)(a), (int16x2_t)(b)))
#define fs_qsub16(a, b) ((uint32_t)__qsub16((int16x2_t)(a), (int16x2_t)(b)))
#define fs_shadd16(a, b) ((uint32_t)__shadd16((int16x2_t)(a), (int16x2_t)(b)))
#define fs_qasx(a, b) ((uint32_t)__qasx((int16x2_t)(a), (int16x2_t)(b)))
#define fs_qsax(a, b) ((uint32_t)__qsax((int16x2_t)(a), (int16x2_t)(b)))
#define fs_smuad(a, b) ((int32_t)__smuad((int16x2_t)(a), (int16x2_t)(b)))
#define fs_smusdx(a, b) ((int32_t)__smusdx((int16x2_t)(a), (int16x2_t)(b)))
#define FS_FN __attribute__((noinline, optimize("O2")))
#else
#define FS_FN __attribute__((noinline))
static inline uint32_t fs_qadd16(uint32_t a, uint32_t b)
{
    return sat16((int16_t)(a >> 16) + (int16_t)(b >> 16)) << 16 | sat16((int16_t)a + (int16_t)b);
}
#define fs_qsub16 qsub16
#define fs_shadd16 shadd16
static inline uint32_t fs_qasx(uint32_t a, uint32_t b)      /* a - j b */
{
    return sat16((int16_t)(a >> 16) + (int16_t)b) << 16 | sat16((int16_t)a - (int16_t)(b >> 16));
}
static inline uint32_t fs_qsax(uint32_t a, uint32_t b)      /* a + j b */
{
    return sat16((int16_t)(a >> 16) - (int16_t)b) << 16 | sat16((int16_t)a + (int16_t)(b >> 16));
}
static inline int32_t fs_smuad(uint32_t a, uint32_t b)
{
    return (int16_t)a * (int16_t)b + (int16_t)(a >> 16) * (int16_t)(b >> 16);
}
#define fs_smusdx smusdx
#endif

/* x conj(p) / 2^16, p = (cos, sin) */
static inline uint32_t fs_rot(uint32_t x, uint32_t p)
{
    return ((uint32_t)fs_smuad(x, p) & 0xFFFF0000u) | (uint32_t)fs_smusdx(x, p) >> 16;
}

/* amp x (cos, sin) of a turn of a / 65536, packed; good to 0.1 % */
static uint32_t fs_cis(uint32_t a, int32_t amp)
{
    int32_t v[2];
    for (uint32_t i = 0; i < 2; i++) {              /* sin(a), then cos(a) = sin(a + quarter) */
        int32_t x = (int16_t)(a + (i ? 0x4000 : 0));
        if (x > 0x4000)
            x = 0x8000 - x;
        else if (x < -0x4000)
            x = -0x8000 - x;
        /* x = +-16384 for a quarter turn: sin = z (1.5706 - z^2 (0.6432 - 0.0727 z^2)), z = x / 16384 */
        const int32_t z2 = (x * x) >> 14;
        const int32_t k = 25733 - ((z2 * (10538 - ((z2 * 1191) >> 14))) >> 14);
        v[i] = (((x * k) >> 14) * amp + 8192) >> 14;
        if (v[i] > amp)                             /* (the polynomial ends a hair above 1) */
            v[i] = amp;
        if (v[i] < -amp)
            v[i] = -amp;
    }
    return (uint32_t)v[1] << 16 | ((uint32_t)v[0] & 0xFFFF);
}

/* the FS_NG sums of 5 samples from ring word i0 on; st = ring words per sample */
static FS_FN void fs_sums(uint32_t *b, const uint32_t *ring, uint32_t mask, uint32_t i0, uint32_t st)
{
    uint32_t n = FS_NG;
    while (n) {
        i0 &= mask;
        uint32_t m = (mask + 1 - i0 + st - 1) / (5 * st);       /* whole groups in front of the wrap */
        if (m > n)
            m = n;
        n -= m;
        const uint32_t *p = ring + i0;
        i0 += 5 * st * m;
        if (!m) {
            uint32_t a = 0;
            for (uint32_t i = 0; i < 5; i++, i0 += st)
                a = fs_qadd16(a, ring[i0 & mask]);
            *b++ = a;
            n--;
        } else if (st == 2)
            for (; m; m--, p += 10)
                *b++ = fs_qadd16(fs_qadd16(fs_qadd16(p[0], p[2]), fs_qadd16(p[4], p[6])), p[8]);
        else
            for (; m; m--, p += 5)
                *b++ = fs_qadd16(fs_qadd16(fs_qadd16(p[0], p[1]), fs_qadd16(p[2], p[3])), p[4]);
    }
}

/* the 32 chips from the sums: a chip pulse is 4 sums long and starts every 2 sums */
static FS_FN void fs_chips(uint32_t *z, const uint32_t *b)
{
    for (uint32_t i = 0; i < 32; i++, b += 2) {
        const uint32_t h = fs_shadd16(b[1], b[2]);
        z[i] = fs_shadd16(fs_shadd16(fs_shadd16(b[0], b[3]), h), h);
    }
}

/* chips turned back by w per chip, summed in groups of 4: d[4 g ..] = c0 + c2, c0 - c2, c1 + c3, c1 - c3 */
static FS_FN void fs_groups(uint32_t *d, const uint32_t *z, const uint32_t *rot)
{
    for (uint32_t g = 0; g < 8; g++, z += 4, rot += 4, d += 4) {
        const uint32_t a = fs_rot(z[0], rot[0]), b = fs_rot(z[1], rot[1]), c = fs_rot(z[2], rot[2]), e = fs_rot(z[3], rot[3]);
        d[0] = d[32] = fs_qadd16(a, c);
        d[1] = d[33] = fs_qsub16(a, c);
        d[2] = d[34] = fs_qadd16(b, e);
        d[3] = d[35] = fs_qsub16(b, e);
    }
}

/* ---- one symbol with the carrier phase known: four kernels, in assembly in zbsoftk.S; the C models give the same bits ----
 *
 * The decision needs only Re(correlation x conj(reference)). So the samples are turned by the predicted phase first, and
 * from then on a chip is ONE number: the real part for an even chip, the imaginary part for an odd one. Two of them fit
 * into a register, and the 16 correlations cost a third of the complex ones. The other component is kept for half
 * of the chips, to see where the phase has gone; a quarter of the chips gives the timing. */
#include "zbsoft_tab.h"
#ifdef __arm__
uint32_t fs_kfront1(uint32_t *c, const uint32_t *p, uint32_t ph, uint32_t dw, uint32_t ng);
uint32_t fs_kfront2(uint32_t *c, const uint32_t *p, uint32_t ph, uint32_t dw, uint32_t ng);
uint32_t fs_kfronts(uint32_t *c, const uint32_t *p, uint32_t ph, uint32_t dw, uint32_t ng);
uint64_t fs_kcorr(const uint32_t *c);
uint64_t fs_ktrack(const uint32_t *c, uint32_t k);
#else
#include "zbsoft_model.h"
#endif

/* correlation with the symbols k and k + 8; d = groups (written twice, so that a rotation is an offset).
 * Symbol 0 = 1101 1001 1100 0011 0101 0010 0010 1110, a 1 is a positive pulse. */
static inline void fs_pair(const uint32_t *d, uint32_t k, uint32_t *v0, uint32_t *v8)
{
    d += 4 * k;
    uint32_t e = fs_qadd16(d[4 * 0 + 1], d[4 * 1 + 1]), o = fs_qsub16(d[4 * 0 + 2], d[4 * 1 + 3]);
    e = fs_qadd16(e, d[4 * 2 + 1]), o = fs_qadd16(o, d[4 * 2 + 3]);
    e = fs_qsub16(e, d[4 * 3 + 1]), o = fs_qsub16(o, d[4 * 3 + 3]);
    e = fs_qsub16(e, d[4 * 4 + 0]), o = fs_qadd16(o, d[4 * 4 + 2]);
    e = fs_qsub16(e, d[4 * 5 + 1]), o = fs_qsub16(o, d[4 * 5 + 2]);
    e = fs_qsub16(e, d[4 * 6 + 1]), o = fs_qsub16(o, d[4 * 6 + 2]);
    e = fs_qadd16(e, d[4 * 7 + 0]), o = fs_qadd16(o, d[4 * 7 + 3]);
    *v0 = fs_qasx(e, o);
    *v8 = fs_qsax(e, o);
}

/* the symbol with the largest Re(v conj(ref)), or the largest |v| when ref = 0 */
static FS_FN uint32_t fs_best(const uint32_t *d, uint32_t ref, uint32_t *v)
{
    int32_t best = INT32_MIN;
    uint32_t bi = 0;
    for (uint32_t k = 0; k < 8; k++) {
        uint32_t a, b;
        fs_pair(d, k, &a, &b);
        const int32_t ma = fs_smuad(a, ref ? ref : a), mb = fs_smuad(b, ref ? ref : b);
        if (ma > best)
            best = ma, bi = k, *v = a;
        if (mb > best)
            best = mb, bi = k + 8, *v = b;
    }
    return bi;
}

_Static_assert(sizeof(zbs_t) <= ZB_FBUF * 4, "zbs_t does not fit into fbuf");

/* |v| within 4 % */
static inline uint32_t fs_mag(uint32_t v)
{
    const int32_t a = (int16_t)(v >> 16), b = (int16_t)v;
    const uint32_t x = (uint32_t)(a < 0 ? -a : a), y = (uint32_t)(b < 0 ? -b : b);
    return x > y ? (x * 31 + y * 13) >> 5 : (y * 31 + x * 13) >> 5;
}

static void fs_rots(uint32_t *rot, int32_t w)
{
    /* chip 0 carries no turn; the recursion is exact enough over 32 chips at 15 bits */
    const uint32_t s = fs_cis((uint32_t)-w, 32767);         /* (conjugated: fs_rot() turns back) */
    uint32_t p = 32767u << 16;
    for (uint32_t i = 0; i < 32; i++) {
        const int32_t c = (int16_t)(p >> 16), q = (int16_t)p;
        rot[i] = (uint32_t)((c * FS_AMP + 16384) >> 15) << 16 | ((uint32_t)((q * FS_AMP + 16384) >> 15) & 0xFFFF);
        const int32_t re = (fs_smuad(p, s) + 16384) >> 15, im = (fs_smusdx(p, s) + 16384) >> 15;
        p = (uint32_t)(re > 32767 ? 32767 : re) << 16 | ((uint32_t)(im > 32767 ? 32767 : im) & 0xFFFF);
    }
}

/* the turn (65536 = one) from b to a, from Im and Re of a conj(b) */
static int32_t fs_angle(int32_t re, int32_t im)
{
    const uint32_t ar = (uint32_t)(re < 0 ? -re : re), ai = (uint32_t)(im < 0 ? -im : im);
    uint32_t lo = ar < ai ? ar : ai, hi = ar < ai ? ai : ar;
    if (!hi)
        return 0;
    const uint32_t sh = (uint32_t)__builtin_clz(hi);
    lo = lo << sh >> 1, hi = hi << sh >> 15;                    /* lo / hi, Q14 */
    const int32_t t = (int32_t)(lo / hi);
    int32_t a = (t * (8192 + 2847) - t * ((2847 * t) >> 14)) >> 14;     /* pi/4 t + 0.273 t (1 - t): within 0.3 degree */
    if (ai > ar)
        a = 0x4000 - a;
    if (re < 0)
        a = 0x8000 - a;
    return im < 0 ? -a : a;
}

/* correlation of one known symbol, in 8 parts of 4 chips; d = groups that were not turned back */
static FS_FN void fs_parts(uint32_t *v, const uint32_t *d, uint32_t k)
{
    /* the 4 chips of symbol 0, group by group: bit 0 / 1: which sum of the even / odd chips, bit 2 / 3: inverted */
    static const uint8_t nib[8] = {0x1, 0xB, 0x3, 0xF, 0x4, 0xD, 0xD, 0x2};
    for (uint32_t g = 0; g < 8; g++, d += 4) {
        const uint32_t c = nib[(g - k) & 7];
        uint32_t e = d[c & 1], o = d[2 + (c >> 1 & 1)];
        if (c & 4)
            e = fs_qsub16(0, e);
        if ((c >> 3 ^ k >> 3) & 1)
            o = fs_qsub16(0, o);
        v[g] = fs_qasx(e, o);
    }
}

/* the parts added up with the turn of trial offset i taken out */
static FS_FN uint32_t fs_join(const uint32_t *v, uint32_t i)
{
    static const uint32_t ph[FS_NF][2] = {  /* turn to the middle of the first group; minus the turn from group to group */
        {0x6a68b8dcu, 0xffe77fffu}, {0x70dec3a3u, 0x210c7ba8u}, {0x763eceffu, 0x3ff16ee1u},
        {0x7a7bdad4u, 0x5a795a8bu}, {0x7d89e704u, 0x6ed54007u}, {0x7f61f373u, 0x7ba12125u},
        {0x7fff0000u, 0x7fff0000u}, {0x7f610c8du, 0x7ba1dedbu}, {0x7d8918fcu, 0x6ed5bff9u},
        {0x7a7b252cu, 0x5a79a575u}, {0x763e3101u, 0x3ff1911fu}, {0x70de3c5du, 0x210c8458u},
        {0x6a684724u, 0xffe78001u},
    };
    const uint32_t s = ph[i][1];
    uint32_t p = ph[i][0], a = 0;
    for (uint32_t g = 0; g < 8; g++) {
        a = fs_qadd16(a, fs_rot(v[g], p));
        p = fs_rot(p, s);
        p = fs_qadd16(p, p);
    }
    return fs_qadd16(a, a);
}

static void fs_offset(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t raw0, uint32_t st)
{
    zbs_t *f = (zbs_t *)(void *)s->fbuf;
    uint32_t b[FS_NG], z[32], rot[32], d[64], part[8];
    const int32_t n = (int32_t)f->cn - (int32_t)f->back;        /* symbol, counted from the PHR */
    static const uint8_t sync[4] = {0, 0, 7, 10};
    fs_sums(b, ring, mask, raw0 + st * (f->pos + 320 * (uint32_t)n - 5), st);
    fs_chips(z, b + 1);
    if (n < 0) {
        for (uint32_t i = 0; i < 32; i++)
            rot[i] = (uint32_t)FS_AMP << 16;
        fs_groups(d, z, rot);
        fs_parts(part, d, sync[n + 4]);
    }
    for (uint32_t i = 0; i < FS_NF; i++) {
        const int32_t w = ((int32_t)i - FS_NF / 2) * FS_DF;
        uint32_t v;
        if (n < 0)
            v = fs_join(part, i);
        else {
            fs_rots(rot, w);
            fs_groups(d, z, rot);
            fs_best(d, 0, &v);
        }
        f->u.o.sum[i] += fs_mag(v);
        if (f->cn) {                                            /* v conj(v of the symbol before) */
            f->u.o.cr[i] += fs_smuad(v, f->u.o.last[i]) >> 2;
            f->u.o.ci[i] += fs_smusdx(v, f->u.o.last[i]) >> 2;
        }
        f->u.o.last[i] = v;
    }
    if (++f->cn < f->nc)
        return;
    uint32_t m = 0;
    for (uint32_t i = 1; i < FS_NF; i++)
        if (f->u.o.sum[i] > f->u.o.sum[m])
            m = i;
    /* w x 32 = the turn per symbol: take the value next to the trial offset that gives the measured turn. Each
     * symbol was turned back from its own chip 0 on, so the turn between them is the whole of it */
    const int32_t w = ((int32_t)m - FS_NF / 2) * FS_DF;
    f->w = w * 32 + (int16_t)(fs_angle(f->u.o.cr[m], f->u.o.ci[m]) - w * 32);
    /* the phase of the first decision, where the last of these symbols is the one before the PHR: its correlation has the
     * phase of its middle, as the trial offset w saw it; from there to the first chip of the next one */
    const int32_t a = fs_angle((int16_t)(f->u.o.last[m] >> 16), (int16_t)f->u.o.last[m]);
    f->ref = n == -1;
    f->u.r.ph = (uint32_t)(a + ((f->w + w * 32) >> 1)) << 16;
    f->u.r.q = 256;
    f->u.r.tau = 0, f->u.r.have = 0;
}


#ifdef __arm__
#define fs_shsub16(a, b) ((uint32_t)__shsub16((int16x2_t)(a), (int16x2_t)(b)))
#define fs_shasx(a, b) ((uint32_t)__shasx((int16x2_t)(a), (int16x2_t)(b)))
#else
static inline uint32_t fs_shasx(uint32_t a, uint32_t b)     /* (a - j b) / 2 */
{
    return (uint32_t)(((int16_t)(a >> 16) + (int16_t)b) >> 1) << 16 | (((uint32_t)((int16_t)a - (int16_t)(b >> 16)) >> 1) & 0xFFFF);
}
#endif

/* correlation of a known symbol in 8 parts of 4 chips, from the sums b (the first one starts 2.5 samples into the pulse) */
static FS_FN void fs_known(uint32_t *v, const uint32_t *b, uint32_t k)
{
    for (uint32_t g = 0; g < 8; g++, b += 8) {
        const uint32_t *t = fs_sgn + (k & 8 ? 30 : 0) + 2 * ((g - k) & 7);
        const uint32_t z0 = fs_shadd16(fs_shadd16(b[0], b[2]), b[1]), z1 = fs_shadd16(fs_shadd16(b[2], b[4]), b[3]);
        const uint32_t z2 = fs_shadd16(fs_shadd16(b[4], b[6]), b[5]), z3 = fs_shadd16(fs_shadd16(b[6], b[8]), b[7]);
        /* (the signs: t[0] = -c1, c0; t[1] = c3, c2) */
        uint32_t e = (t[0] ^ t[1]) & 0x8000 ? fs_shsub16(z0, z2) : fs_shadd16(z0, z2);
        uint32_t o = (t[0] ^ t[1]) >> 31 ? fs_shadd16(z1, z3) : fs_shsub16(z1, z3);
        /* e, o have the signs of c0, c1: a common one is taken out at the end */
        e = (int32_t)(t[0] << 16 ^ t[0]) < 0 ? fs_shasx(e, o) : fs_shasx(e, fs_qsub16(0, o));
        v[g] = t[0] & 0x8000 ? fs_qsub16(0, e) : e;
    }
}

/* sum of v[i + lag] conj(v[i]) as a turn */
static FS_FN int32_t fs_lag(const uint32_t *v, uint32_t n, uint32_t lag)
{
    int32_t re = 0, im = 0;
    for (const uint32_t *e = v + n - lag; v != e; v++)
        re += fs_smuad(v[lag], v[0]) >> 6, im += fs_smusdx(v[lag], v[0]) >> 6;
    return fs_angle(re, im);
}

/* carrier offset and phase from the last n = 1 .. 3 symbols of the sync pattern, all known: 13 trial offsets are not needed,
 * the turn from part to part (2 us: unique within +-250 kHz), over 4 parts and over 12 or 8 give it step by step */
static FS_FN void fs_start(zbs_t *f, const uint32_t *ring, uint32_t mask, uint32_t raw0, uint32_t st, uint32_t n)
{
    static const uint8_t sync[3] = {0, 7, 10};
    uint32_t b[FS_NG], v[24];
    for (uint32_t i = 0; i < n; i++) {
        fs_sums(b, ring, mask, raw0 + st * (f->pos + 2 - 320 * (n - i)), st);
        fs_known(v + 8 * i, b, sync[3 - n + i]);
    }
    int32_t w = 4 * fs_lag(v, 8 * n, 1);
    w += (int16_t)(fs_lag(v, 8 * n, 4) - w);
    if (n == 3)
        w *= 3, w += (int16_t)(fs_lag(v, 24, 12) - w), w = w * 2 / 3;     /* 12 parts -> one symbol */
    else if (w *= 2, n == 2)
        w += (int16_t)(fs_lag(v, 16, 8) - w);
    /* the whole with that offset taken out: what is left from the first symbol to the last one, and the phase */
    int32_t re[3], im[3];
    uint32_t ph = ((uint32_t)w << 11) + ((uint32_t)w << 10);        /* the middle of a part: chip 1.5 */
    for (uint32_t i = 0; i < n; i++) {
        re[i] = im[i] = 0;
        for (uint32_t g = 0; g < 8; g++, ph += (uint32_t)w << 13) {
            const uint32_t r = fs_nco[ph >> 25], x = v[8 * i + g];
            re[i] += fs_smuad(x, r) >> 8, im[i] += fs_smusdx(x, r) >> 8;
        }
    }
    const uint32_t l = n - 1;
    int32_t a = fs_angle(re[0], im[0]), d = 0;
    if (l) {
        d = (int16_t)(fs_angle(re[l], im[l]) - a);
        if (n == 3)
            re[0] += re[1], im[0] += im[1], d >>= 1;
        a = fs_angle(re[0] + re[l], im[0] + im[l]);
    }
    const int32_t w1 = w + d;
    /* a: the phase in the middle of the n symbols, seen through w; from there to the next symbol with w1 */
    f->u.r.ph = ((uint32_t)a << 16) + ((uint32_t)(w + w1) << 15) * n;
    f->w = w1;
    f->ref = 1;
}

/* gains of the loops, as shifts: for the first symbols of a frame, and after them */
#define FS_CLEAN 3                                  /* chip errors in the sync pattern */
#define FS_YOUNG 6
#define FS_KP0 1
#define FS_KI0 3
#define FS_KT0 2
#define FS_KP 2
#define FS_KI 5
#define FS_KT 4
#define FS_KNEED 330                                /* samples they read */
#ifdef __arm__
#define fs_ssat(x, n) ((int32_t)__ssat((x), (n)))
#else
#define fs_ssat(x, n) ((x) > (1 << ((n) - 1)) - 1 ? (1 << ((n) - 1)) - 1 : (x) < -(1 << ((n) - 1)) ? -(1 << ((n) - 1)) : (x))
#endif

/* the soft chips of a symbol that runs across the end of the ring: in parts, the group of chips at the end from a copy */
static FS_FN void fs_split(uint32_t *c, const uint32_t *ring, uint32_t mask, uint32_t i0, uint32_t st, uint32_t ph, uint32_t dw)
{
    uint32_t t[50], left = 8;
    while (left) {
        const uint32_t *p = ring + i0;
        const uint32_t have = (mask + 1 - i0) / st;
        uint32_t s = st, n = have >= 50 ? (have - 10) / 40 : 0;
        if (!n) {
            for (uint32_t i = 0; i < 50; i++)
                t[i] = ring[(i0 + st * i) & mask];
            p = t, s = 1, n = 1;
        } else if (n > left)
            n = left;
        ph = s == 2 ? fs_kfront2(c, p, ph, dw, n) : fs_kfront1(c, p, ph, dw, n);
        left -= n, c += 4 * n, i0 = (i0 + 40 * st * n) & mask;
    }
}

/* the first symbol of a frame when the carrier phase is not known: the largest |v| */
static __attribute__((noinline)) uint32_t fs_first(zbs_t *f, const uint32_t *ring, uint32_t mask, uint32_t raw0, uint32_t st)
{
    uint32_t b[FS_NG], z[32], d[64], rot[32], v = 0;
    fs_sums(b, ring, mask, raw0 + st * (f->pos - 5), st);
    fs_chips(z, b + 1);
    fs_rots(rot, (f->w + 16) >> 5);
    fs_groups(d, z, rot);
    const uint32_t k = fs_best(d, 0, &v);
    f->u.r.ph = (uint32_t)(fs_angle((int16_t)(v >> 16), (int16_t)v) + f->w) << 16;
    f->ref = 1;
    return k;
}

/* one symbol at f->pos. The phase f->u.r.ph is that of its first chip, predicted from the symbols before */
/* The samples of a frame are also taken from a ring of sums of 5 (zb_sums_t), filled beforehand: a bank of the recorder is
 * readable for 0.33 ms only, and a preamble found late in it leaves no time to decode what follows. */

static inline __attribute__((always_inline)) void fs_symbol(zb_t *s, zbs_t *f, const uint32_t *ring, uint32_t mask, uint32_t raw0, uint32_t st)
{
    uint32_t c[32], k, q = f->u.r.q, pos = f->pos, bad = s->bad;
    const uint32_t nsym = s->nsym, i0 = (raw0 + st * pos) & mask;
    if (f->ref) {
        int32_t w = f->w, tau = f->u.r.tau;
        const uint32_t ph = f->u.r.ph + ((uint32_t)w << 10), dw = (uint32_t)w << 12;
        int32_t gd = 0;
        if (!st) {
            const uint32_t i = (pos + 2) / 5;
            gd = (int32_t)(5 * i - pos);             /* the sums begin up to 2 samples beside the symbol */
            fs_kfronts(c, ring + (i & mask), ph, dw, 8);
        } else if (i0 + st * FS_KNEED > mask + 1)
            fs_split(c, ring, mask, i0, st, ph, dw);
        else if (st == 2)
            fs_kfront2(c, ring + i0, ph, dw, 8);
        else
            fs_kfront1(c, ring + i0, ph, dw, 8);
        const uint64_t r = fs_kcorr(c);
        int32_t m = (int32_t)r;
        k = (uint32_t)(r >> 32);
        if (m < 1)
            m = 1;
        /* quality: m^2 against 32 x the energy of the chips: 256 for a clean symbol, ~25 for noise; on every second symbol
         * first, then on every eighth */
        if (!(nsym & (nsym < 8 ? 1 : 7))) {
            uint32_t en = 0;
            for (const uint32_t *x = c; x != c + 32; x += 4)
                en += (uint32_t)fs_smuad(x[0], x[0]) + (uint32_t)fs_smuad(x[2], x[2]);
            q = (uint32_t)(m * m) / ((en >> 3) + 1);
            if (q > 256)
                q = 256;
            f->u.r.q = q;
            if (nsym >= 2) {                        /* it counts for all symbols until the next one */
                const uint32_t n = nsym < 8 ? 2 : 8;
                bad = q < FS_BADQ ? bad + 2 * n : bad > n ? bad - n : 0;
                s->bad = bad;
            }
        }
        const uint64_t e = fs_ktrack(c, k);
        /* the phase error, 65536 = one turn: half of the chips, 2 x 65536 / 2 pi; at most 1/8 turn */
        int32_t t = (int32_t)(uint32_t)e * 20860 / m, d = (int32_t)(e >> 32) * 7876 / m;
        t = fs_ssat(t, 14);
        /* d: the timing error, 1/256 sample: the slope of the sums gives 0.033 x m per sample; at most 4 samples */
        d = fs_ssat(d, 11) + gd * 256 - tau;
        if (nsym < FS_YOUNG) {
            f->u.r.ph += (uint32_t)(w + (t >> FS_KP0)) << 16;
            w += t >> FS_KI0, tau += d >> FS_KT0;
        } else {
            f->u.r.ph += (uint32_t)(w + (t >> FS_KP)) << 16;
            w += t >> FS_KI, tau += d >> FS_KT;
        }
        if (__builtin_expect((uint32_t)(tau + 160) > 320, 0)) {     /* a step */
            const int32_t one = tau > 0 ? 1 : -1;
            pos += (uint32_t)one, tau -= one * 256, s->nstep++;
        }
        f->w = w, f->u.r.tau = tau;
    } else
        k = fs_first(f, ring, mask, raw0, st);
    if (nsym < 2 && st)
        s->tag = ring[(i0 + st * 310) & mask] & 15;                 /* (goes to the record with the PHR) */
    f->pos = pos + 320;
    zb_fd_pos(s) = pos + 320;
    if (nsym >= 2 && nsym + 1 != s->total_sym) {    /* put_symbol() for all but the PHR and the last one */
        s->chip_err += (256 - q) >> 4;
        s->nsym = nsym + 1;
        if (nsym & 1)
            ((zb_rec_t *)(uintptr_t)(s->out + s->rec))->psdu[(nsym >> 1) - 1] = (uint8_t)(s->lownib | k << 4);
        else
            s->lownib = k;
    } else {
        put_symbol(s, k, (256 - q) >> 4);
        if (s->nsym == 2)
            zb_fd_end(s) = f->pos + (s->total_sym - 2) * 320;       /* the peak of the last pulse */
    }
    if (bad >= FS_BADLIM && s->state == ZB_DECODE) {
        s->nabort++;
        to_search(s);
    }
}

/* samples of the symbol at hand, from ring word i0 on, n of them readable: copied as far as they go */
static FS_FN const uint32_t *fs_part(zbs_t *f, const uint32_t *ring, uint32_t mask, uint32_t i0, uint32_t st, int32_t n)
{
    static uint32_t t[FS_KNEED];
    uint32_t i = f->u.r.have;
    if (n > FS_KNEED)
        n = FS_KNEED;
    while ((int32_t)i < n) {
        const uint32_t *p = ring + ((i0 + st * i) & mask);
        uint32_t m = ((uint32_t)(ring + mask - p) + st) / st;     /* in front of the wrap */
        if (m > (uint32_t)n - i)
            m = (uint32_t)n - i;
        for (const uint32_t *e = t + i + m; t + i != e; i++, p += st)
            t[i] = *p;
    }
    f->u.r.have = i;
    return t;
}

/* same contract as the decoder it replaces, see zbdemod.h */
#ifdef __arm__
__attribute__((optimize("O2")))
#endif
uint32_t zb_fdec(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t raw0, uint32_t limit)
{
    zbs_t *f = (zbs_t *)(void *)s->fbuf;
    const uint32_t st = s->use & ZB_USE_PAIRS ? 2 : 1;
#if FS_MINERR >= 0
    if ((int32_t)s->best_err <= FS_MINERR)
        return zb_fdec_hard(s, ring, mask, raw0, limit);
#endif
    if (s->state == ZB_DECODE && !s->tk_pend) {          /* hand-over: zb_fd_pos is 2 samples before a pulse's peak */
        s->tk_pend = 1;
        f->pos = zb_fd_pos(s) + FS_OFS;
        f->back = f->cn = f->ref = 0, f->w = 0;
        while (f->back < 3 && (int32_t)(f->pos - 320 * (f->back + 1) - 5 - f->lo) >= 0)
            f->back++;
        f->nc = f->back > 2 ? f->back : 2;
        const uint32_t clean = (int32_t)s->best_err <= FS_CLEAN;
        if (f->back > 1 || (clean && f->back)) {
            /* (it wants 7 samples more than the end of the sync pattern and reads 22. It does not wait for them: where the
             * readable part ends just there, they are a percent of the sum.) A clean sync pattern needs one symbol only:
             * 20 us less at the start, when the reader is late anyway */
            fs_start(f, ring, mask, raw0, st, clean ? 1 : f->back);
            f->cn = f->nc;
            f->u.r.q = 256, f->u.r.tau = 0, f->u.r.have = 0;
            zb_fd_pos(s) = f->pos;
        } else
            for (uint32_t i = 0; i < sizeof f->u.o / 4; i++)
                ((uint32_t *)(void *)&f->u)[i] = 0;
    }
    while (s->state == ZB_DECODE && f->cn < f->nc) {
        const int32_t n = (int32_t)f->cn - (int32_t)f->back;
        zb_fd_pos(s) = f->pos + 320 * (uint32_t)(n > 0 ? 0 : n) - 5;
        if ((int32_t)(limit - (f->pos + 320 * (uint32_t)n - 5 + FS_NEED)) < 0)
            return ZB_DECODE;
        fs_offset(s, ring, mask, raw0, st);
        zb_fd_pos(s) = f->pos - 5;
    }
    uint32_t done = 0;
    while (s->state == ZB_DECODE) {
        const int32_t n = (int32_t)(limit - f->pos);
        const uint32_t *r = ring;
        uint32_t m = mask, o = raw0, t = st;
        if (n < (f->ref ? FS_KNEED : FS_NEED - 5) || f->u.r.have) {
            if (!f->ref || done)                    /* (the callers limit one call to about a symbol: see the next one) */
                break;
            /* A symbol that the readable part of the ring ends in. By the time the rest is there this part may be gone (a
             * bank of the ring is readable only until the next one is full): keep it */
            r = fs_part(f, ring, mask, raw0 + st * f->pos, st, n);
            zb_fd_pos(s) = f->pos + f->u.r.have;
            if (f->u.r.have < FS_KNEED)
                break;
            f->u.r.have = 0;
            m = 511, o = -f->pos, t = 1;
        }
        fs_symbol(s, f, r, m, o, t);
        done = 1;
    }
    return s->state;
}

/* hand-over from zb_acq(): PHR at raw offset pos, turn per symbol w, ref = the correlation with the symbol before it */
void zb_fdec_start(zb_t *s, uint32_t pos, int32_t w, uint32_t ref, uint32_t gain)
{
    zbs_t *f = (zbs_t *)(void *)s->fbuf;
    for (uint32_t i = 0; i < sizeof *f / 4; i++)
        s->fbuf[i] = 0;
    s->best_p = s->hit_first = s->hit_last = 0;
    s->best_err = FS_CLEAN + 1;                 /* not one for the hard decoder */
    s->best_samp = pos >> 2;
    s->tag = gain;
    sync_done(s);
    s->tk_pend = 1;
    f->pos = pos, f->w = w, f->ref = 1;
    f->u.r.ph = (uint32_t)(fs_angle((int32_t)ref >> 16, (int16_t)ref) + w) << 16;
    f->u.r.q = 256;
    zb_fd_pos(s) = pos;
}

/* take samples out of the recorder's ring, up to lim, no more than room sums (and two symbols a call). 0: nothing to do,
 * 1: done some, 2: some were gone already */
FS_FN uint32_t zb_sums_fill(zb_sums_t *f, const uint32_t *ring, uint32_t mask, uint32_t st, uint32_t lo, uint32_t lim, uint32_t room)
{
    uint32_t o = f->next, *const b = f->buf;
    if ((int32_t)(lo - o) > 0)
        return 2;
    if ((int32_t)(lim - o) <= 0 || (int32_t)room < 8)
        return 0;
    if (room > 128)
        room = 128;
    uint32_t n = o / 5, part = o - 5 * n;
    while (room && (int32_t)(lim - o) > 0) {
        const uint32_t i = (st * o) & mask, k = n & f->mask;
        const uint32_t *p = ring + i;
        uint32_t v, m = (mask + 1 - i) / (5 * st);  /* whole sums in front of the wrap, of the limit, of the buffer's end */
        if (!part && m && lim - o >= 5) {
            uint32_t *q = b + k;
            if (m > (lim - o) / 5)
                m = (lim - o) / 5;
            if (m > f->mask + 1 - k)
                m = f->mask + 1 - k;
            if (m > room)
                m = room;
            uint32_t *const e = q + m;
#define FS_S2(o) fs_qadd16(fs_qadd16(fs_qadd16(p[o], p[(o) + 2]), fs_qadd16(p[(o) + 4], p[(o) + 6])), p[(o) + 8])
            if (st == 2) {
                for (; e - q >= 4; p += 40, q += 4)     /* the loop that has to keep up with the recorder */
                    q[0] = FS_S2(0), q[1] = FS_S2(10), q[2] = FS_S2(20), q[3] = FS_S2(30);
                for (; q != e; p += 10)
                    *q++ = FS_S2(0);
            } else
                for (; q != e; p += 5)
                    *q++ = fs_qadd16(fs_qadd16(fs_qadd16(p[0], p[1]), fs_qadd16(p[2], p[3])), p[4]);
            for (uint32_t j = k; j < ZB_SUMS_TAIL && j < k + m; j++)
                b[f->mask + 1 + j] = b[j];
            n += m, o += 5 * m, room -= m;
            continue;
        }
        /* a sum that the end of the ring or of its readable part cuts */
        v = *p;
        f->acc = part ? fs_qadd16(f->acc, v) : v;
        o++;
        if (++part == 5) {
            part = 0;
            b[k] = f->acc;
            if (k < ZB_SUMS_TAIL)
                b[f->mask + 1 + k] = f->acc;
            n++, room--;
        }
    }
    f->next = o;
    return 1;
}

/* the next symbol of the frame that zb_fdec_start() has begun; it needs the sums zb_sums_at(s) .. + ZB_SUMS_TAIL - 1 */
uint32_t zb_fdec_sums(zb_t *s, const uint32_t *buf, uint32_t mask)
{
    fs_symbol(s, (zbs_t *)(void *)s->fbuf, buf, mask, 0, 0);
    return s->state;
}
