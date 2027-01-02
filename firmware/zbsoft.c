/* Soft-decision frame decoder for the 20 Msps path, included by zbdemod.c (-DZB_SOFTDEC). zb_fdec() uses it
 * for frames whose sync pattern had more than FS_MINERR chip errors; the others go to the old decoder, which is twice
 * as fast and loses nothing there.
 *
 * zb_fd() uses 4 of the 10 samples of a chip and decides every chip by itself; 31 such decisions then vote for a
 * symbol. Here nothing is decided before the whole symbol is in: every sample goes through a filter matched to the
 * chip pulse, and the 32 chips are correlated with all 16 symbols as complex numbers. On synthetic noise that is
 * worth about 9 dB. It needs the carrier offset, which the old decoder did not: over one symbol, 20 kHz are a third
 * of a turn.
 *
 *   samples --5-sums--> 4 Msps --[1 3 3 1]/8--> one value per chip --turn back the offset--> 16 correlations
 *
 * - Carrier offset: 13 trial offsets, 20.8 kHz apart, over the last 3 symbols of preamble + SFD, or as many of them
 *   as the ring still has (zb_fd_lo); with fewer than 2, the first ones of the frame are taken, symbol unknown. The
 *   turn from symbol to symbol refines the best one, and the same turn is followed through the frame.
 * - Decision: Re(correlation x conj(reference)), the reference being the average of the last symbols.
 * - Timing: the correlation of the decided symbol half a chip early against half a chip late, every eighth symbol.
 *
 * The 16 symbols are 8 rotations by 4 chips, and the same 8 with the odd chips inverted. So the even and the odd
 * chips are summed separately, in groups of 4 chips that all rotations share: about 200 additions for 16 x 32 chips.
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

/* fs_sums + fs_chips + fs_groups in one pass for a symbol that does not wrap: nothing is stored on the way.
 * p = first sample of the symbol (not the early one) */
#define FS_SUM5(p, s) fs_qadd16(fs_qadd16(fs_qadd16((p)[0], (p)[s]), fs_qadd16((p)[2 * (s)], (p)[3 * (s)])), (p)[4 * (s)])
#define FS_CHIP(out, s) do { \
        const uint32_t b2 = FS_SUM5(p, s), b3 = FS_SUM5(p + 5 * (s), s), h = fs_shadd16(b1, b2); \
        p += 10 * (s); \
        out = fs_shadd16(fs_shadd16(fs_shadd16(b0, b3), h), h); \
        out = fs_rot(out, *rot++); \
        b0 = b2, b1 = b3; \
    } while (0)
#define FS_FRONT(name, s) \
static FS_FN void name(uint32_t *d, const uint32_t *p, const uint32_t *rot) \
{ \
    uint32_t b0 = FS_SUM5(p, s), b1 = FS_SUM5(p + 5 * (s), s); \
    p += 10 * (s); \
    for (const uint32_t *end = d + 32; d != end; d += 4) { \
        uint32_t x, y; \
        FS_CHIP(x, s); d[0] = x; \
        FS_CHIP(x, s); d[2] = x; \
        FS_CHIP(y, s); x = d[0]; \
        d[0] = d[32] = fs_qadd16(x, y), d[1] = d[33] = fs_qsub16(x, y); \
        FS_CHIP(y, s); x = d[2]; \
        d[2] = d[34] = fs_qadd16(x, y), d[3] = d[35] = fs_qsub16(x, y); \
    } \
}
FS_FRONT(fs_front1, 1)
FS_FRONT(fs_front2, 2)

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
    /* the reference for the first decision, where the last of these symbols is the one before the PHR */
    f->ref = n == -1 ? f->u.o.last[m] : 0;
    f->u.r.w = f->w;
    f->u.r.q = 256;
    fs_rots(f->u.r.rot, (f->w + 16) >> 5);
}

/* one symbol at f->pos */
static void fs_symbol(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t raw0, uint32_t st)
{
    zbs_t *f = (zbs_t *)(void *)s->fbuf;
    uint32_t b[FS_NG], z[32], d[64], v = 0, *const rot = f->u.r.rot;
    /* timing and quality are measured on every second symbol first, then on every eighth */
    const uint32_t meas = !(s->nsym & (s->nsym < 8 ? 1 : 7));
    if (f->w - f->u.r.w > 400 || f->w - f->u.r.w < -400) {      /* 0.4 kHz */
        f->u.r.w = f->w;
        fs_rots(rot, (f->w + 16) >> 5);
    }
    const uint32_t i0 = (raw0 + st * f->pos) & mask;
    if (!meas && i0 + st * 330 <= mask + 1) {
        if (st == 2)
            fs_front2(d, ring + i0, rot);
        else
            fs_front1(d, ring + i0, rot);
    } else {
        fs_sums(b, ring, mask, raw0 + st * (f->pos - 5), st);
        fs_chips(z, b + 1);
        fs_groups(d, z, rot);
    }
    uint32_t ref = f->ref;
    if (ref)                                        /* where the reference has turned to since the last symbol */
        ref = fs_rot(ref, fs_cis((uint32_t)-f->w, 32767)), ref = fs_qadd16(ref, ref);
    const uint32_t k = fs_best(d, ref, &v);
    if (meas) {
        /* quality: |v|^2 against 32 x the energy of the chips: 256 for a clean symbol, ~30 for noise. The groups hold
         * twice that energy */
        uint32_t en = 1;
        for (uint32_t i = 0; i < 32; i++)
            en += (uint32_t)fs_smuad(d[i], d[i]) >> 1;
        const uint32_t q = (uint32_t)fs_smuad(v, v) / ((en >> 3) + 1);
        f->u.r.q = q > 256 ? 256 : q;
    }
    const uint32_t q = f->u.r.q;
    if (ref) {
        int32_t t = fs_angle(fs_smuad(v, ref), fs_smusdx(v, ref));
        f->w += t >> 4;
        /* 3/4 of the old, 1/4 of the new */
        ref = fs_shadd16(ref, fs_shadd16(ref, v));
    } else
        ref = v;
    f->ref = ref ? ref : 1;
    s->tag = ring[(raw0 + st * (f->pos + 310)) & mask] & 15;
    f->pos += 320;
    if (meas) {                                     /* half a chip late minus half a chip early, in one correlation */
        uint32_t x, x2;
        for (uint32_t i = 0; i < FS_NG - 2; i++)
            b[i] = fs_shadd16(b[i + 2], fs_qsub16(0, b[i]));
        fs_chips(z, b);
        fs_groups(d, z, rot);
        fs_pair(d, k & 7, &x, &x2);
        if (k & 8)
            x = x2;
        f->tim += fs_smuad(x, v) / ((fs_smuad(v, v) >> 9) + 1);
        if (f->tim > FS_TLIM)
            f->pos++, f->tim = 0, s->nstep++;
        else if (f->tim < -FS_TLIM)
            f->pos--, f->tim = 0, s->nstep++;
    }
    put_symbol(s, k, (256 - q) >> 4);
    if (s->state == ZB_DECODE && s->nsym > 2) {
        if (q < FS_BADQ)
            s->bad += 2;
        else if (s->bad)
            s->bad--;
        if (s->bad >= FS_BADLIM) {
            s->nabort++;
            to_search(s);
        }
    }
}

/* same contract as the decoder it replaces, see zbdemod.h */
uint32_t zb_fdec(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t raw0, uint32_t limit)
{
    zbs_t *f = (zbs_t *)(void *)s->fbuf;
    const uint32_t st = s->use & ZB_USE_PAIRS ? 2 : 1;
    if ((int32_t)s->best_err <= FS_MINERR)
        return zb_fdec_hard(s, ring, mask, raw0, limit);
    if (s->state == ZB_DECODE && !s->tk_pend) {          /* hand-over: zb_fd_pos is 2 samples before a pulse's peak */
        for (uint32_t i = 1; i < sizeof *f / 4; i++)            /* (all but lo) */
            s->fbuf[i] = 0;
        s->tk_pend = 1;
        f->pos = zb_fd_pos(s) + FS_OFS;
        while (f->back < 3 && (int32_t)(f->pos - 320 * (f->back + 1) - 5 - f->lo) >= 0)
            f->back++;
        f->nc = f->back > 2 ? f->back : 2;
    }
    while (s->state == ZB_DECODE) {
        const int32_t n = f->cn < f->nc ? (int32_t)f->cn - (int32_t)f->back : 0;
        zb_fd_pos(s) = f->pos + 320 * (uint32_t)(n > 0 ? 0 : n) - 5;
        if ((int32_t)(limit - (f->pos + 320 * (uint32_t)n - 5 + FS_NEED)) < 0)
            break;
        if (f->cn < f->nc) {
            fs_offset(s, ring, mask, raw0, st);
            continue;
        }
        fs_symbol(s, ring, mask, raw0, st);
        zb_fd_pos(s) = f->pos - 5;
        if (s->state == ZB_DECODE && s->nsym == 2)
            zb_fd_end(s) = f->pos + 10 + (s->total_sym - 2) * 320 - 10;     /* the peak of the last pulse */
    }
    return s->state;
}
