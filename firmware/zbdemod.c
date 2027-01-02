#include <stddef.h>
#include "zbdemod.h"
#include "zb_tables.h"

#ifndef ZB_NO_GENERIC
#define ZB_PIQ0 s->pi = s->pq = 0,
#else
#define ZB_PIQ0
#endif
#ifndef ZB_SOFT_CAP
#define ZB_SOFT_CAP 2
#endif

static inline uint32_t pc32(uint32_t v)
{
    v = v - ((v >> 1) & 0x55555555u);
    v = (v & 0x33333333u) + ((v >> 2) & 0x33333333u);
    v = (v + (v >> 4)) & 0x0F0F0F0Fu;
    v += v >> 8;
    v += v >> 16;
    return v & 0x3F;
}

void zb_reset(zb_t *s)
{
    uint32_t *p = &s->out_len, *e = (uint32_t *)(s + 1);
    while (p < e)
        *p++ = 0;
}

static uint32_t crc16(const uint8_t *d, uint32_t n)
{
    uint32_t c = 0;
    while (n--) {
        c ^= *d++;
        for (int i = 0; i < 8; i++)
            c = (c >> 1) ^ ((c & 1) ? 0x8408u : 0);
    }
    return c;
}

static void frame_done(zb_t *s, zb_rec_t *r, uint32_t complete)
{
    uint32_t n = r->len;
    r->chip_err = (uint16_t)s->chip_err;
    r->flags = 0;
    if (complete) {
        r->flags = 2;
        if (n >= 3 && crc16(r->psdu, n - 2) == (r->psdu[n - 2] | (uint32_t)r->psdu[n - 1] << 8))
            r->flags = 3;
    }
    s->out_len = s->rec + ((8 + 4 + n + 3) & ~3u);
    s->nframes++;
}

/* 4 or 5 if this configuration has a fast path, else 0 */
static inline uint32_t fastp(const zb_t *s)
{
    if (s->P == 4 && (s->use & 0xF) == 0x5)
        return 4;
#if defined(ZB_FAST5) || defined(ZB_NO_GENERIC)
    if (s->P == 5 && (s->use & 0x1F) == 0x15)
        return 5;
#endif
    return 0;
}

static int32_t qadd(int32_t a, int32_t b);

static void to_search(zb_t *s)
{
    s->state = ZB_SEARCH;
    if (fastp(s)) {
        zb5k_t *k = &s->k[s->sel];
        for (uint32_t *w = k->w[0]; w < k->w[3]; w++)
            *w = 0;
        s->nz = 0;
        s->lock = 0;
        if (s->P == 5) {                            /* zb5_dec does not keep e */
            uint32_t i = s->at ? s->at - 1 : 4;
            k->e = qadd((int32_t)k->r[i], (int32_t)k->r[i ? i - 1 : 4]);
        }
        return;
    }
#ifndef ZB_NO_GENERIC
    for (uint32_t i = 0; i < s->P; i++)
        s->w[i][0] = s->w[i][1] = s->w[i][2] = 0;
#endif
}

uint32_t zb_sym(uint32_t w, const uint32_t *tmpl);

static void put_symbol(zb_t *s, uint32_t bi, uint32_t best);

static void symbol(zb_t *s, uint32_t w)
{
    /* zb_tmpl[i + 8] == ~zb_tmpl[i] in 31 bits, so e[i + 8] = 31 - e[i]: 8 distances give all 16. The result is
     * the one of the plain scan over 16 templates: the lowest index among the minima. */
    uint32_t best = 99, bi = 0, worst = 0, wi = 0;
#ifdef __arm__
    uint32_t hit = zb_sym(w, zb_tmpl);              /* the same search for a template within 6 chips, in assembly */
    if (hit != ~0u)
        best = worst = hit & 0xFF, bi = wi = hit >> 8;
    else
#endif
    for (uint32_t i = 0; i < 8; i++) {
        uint32_t e = pc32(w ^ zb_tmpl[i]);
        /* any two of the 16 templates differ in at least 13 chips, so a template within 6 chips is the only one
         * that close: stop looking */
        if (e <= 6 || e >= 25) {
            best = e;
            bi = i;
            worst = e;
            wi = i;
            break;
        }
        if (e < best) {
            best = e;
            bi = i;
        }
        if (e > worst) {
            worst = e;
            wi = i;
        }
    }
    if (31 - worst < best) {
        best = 31 - worst;
        bi = wi + 8;
    }
#ifdef ZB_SOFT
    if (s->sv_force) {
        bi = s->sv_force - 1;
        best = pc32(w ^ zb_tmpl[bi]);
        s->sv_force = 0;
    }
#endif
    put_symbol(s, bi, best);
}

/* a decided symbol goes into the frame; e = its chip errors (or what stands for them) */
static void put_symbol(zb_t *s, uint32_t bi, uint32_t best)
{
    s->chip_err += best;
    s->sym_e = best;
    s->sym_i = bi;
    zb_rec_t *r = (zb_rec_t *)(uintptr_t)(s->out + s->rec);
    uint32_t k = s->nsym++;
    if (k & 1) {
        uint32_t byte = s->lownib | bi << 4;
        if (k == 1) {                               /* PHR */
            uint32_t len = byte & 0x7F;
            if (len < 3 || s->rec + 12 + ((len + 3) & ~3u) > s->out_cap) {
                to_search(s);
                return;
            }
            r->len = (uint8_t)len;
            r->sfd_err = (uint8_t)s->best_err;
            r->phase = (uint8_t)s->dp;
            r->gain = (uint8_t)s->tag;
            r->cap = (uint8_t)(s->cap_pos >> 7);
            r->samp = s->best_samp;
            s->total_sym = 2 + 2 * len;
        } else {
            r->psdu[(k >> 1) - 1] = (uint8_t)byte;
            if (s->nsym == s->total_sym) {
                frame_done(s, r, 1);
                to_search(s);
            }
        }
    } else {
        s->lownib = bi;
    }
}

/* sync pattern seen on timing phase p with e chip errors (rare path) */
static __attribute__((noinline)) void sync_hit(zb_t *s, uint32_t p, uint32_t e)
{
    if (s->state == ZB_SEARCH) {
        s->state = ZB_CAND;
        s->cand_left = s->P;
        s->best_err = 99;
        s->nsync++;
    }
    uint32_t off = s->P - s->cand_left;         /* half-samples since the first hit */
    if (e < s->best_err) {
        s->best_err = e;
        s->best_p = p;                          /* phase of the first of the best hits */
        s->hit_first = s->hit_last = off;
        s->best_samp = s->nsamp;
    } else if (e == s->best_err) {
        s->hit_last = off;
    }
}

/* every phase has had its chance within one chip: take the middle of the run of best hits (it need not be one of
 * the searched phases). The next chip of the winner is the unused boundary interval of the first PHR symbol. */
static __attribute__((noinline)) void sync_done(zb_t *s)
{
    uint32_t p = s->best_p + ((s->hit_last - s->hit_first) >> 1);
    s->dp = p >= s->P ? p - s->P : p;
    s->state = ZB_DECODE;
#ifndef ZB_NO_GENERIC
    s->chip = 0;
    s->sw = 0;
#endif
    s->k[s->sel].b[0] = 1;                      /* fast path: marker; the first chip boundary carries no chip */
#ifdef ZB_SOFT
    s->sv_k = 0;
#endif
    s->tk_n = s->tk_e = s->tk_l = s->tk_pend = s->bad = 0;
    s->tk_skip = 1;
    s->nsym = 0;
    s->chip_err = 0;
    s->total_sym = 2;
    s->rec = s->out_len;
    if (s->rec + 12 > s->out_cap)
        to_search(s);
}

#ifndef ZB_NO_GENERIC
/* any other P / use: the original loop, unchanged */
static void process_generic(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t idx, uint32_t n)
{
    int32_t pi = s->pi, pq = s->pq;
    uint32_t acc = s->acc, ph = s->ph;
    const uint32_t P = s->P, use = s->use, max_err = s->max_err;
    s->nsamp += n;                              /* nsamp = index after this call; sync_hit corrects for the rest */
    s->nproc += n;
    uint32_t left = n;
    while (left) {
        if (s->state == ZB_DECODE) {
            /* one timing phase only: cnt = half-samples up to the next chip boundary of phase dp (1 = the
             * half-sample in front of the next sample, 2 = that sample itself) */
            const uint32_t dp = s->dp;
            uint32_t cnt = (dp >= ph ? dp - ph : dp + P - ph) + 1;
            uint32_t last = s->last[0], c = s->chip, sw = s->sw;
            do {
                uint32_t wd = ring[idx++ & mask];
                int32_t i = (int32_t)wd >> 20;
                int32_t q = (int32_t)(wd << 16) >> 20;
                uint32_t na = acc + (uint32_t)(pi * q - pq * i);
                uint32_t a2 = acc + na;
                acc = na;
                pi = i;
                pq = q;
                left--;
                if (cnt > 2) {
                    cnt -= 2;
                    continue;
                }
                if (cnt == 2)
                    a2 = na + na;
                cnt += P - 2;
                int32_t step = (int32_t)(a2 - last);
                last = a2;
                if (c)
                    sw = (sw << 1) | (step > 0);
                if (++c == 32) {
                    c = 0;
                    s->tag = wd & 15;
                    symbol(s, sw);
                    sw = 0;
                    if (s->state != ZB_DECODE)
                        break;
                }
            } while (left);
            s->last[0] = last;
            s->chip = c;
            s->sw = sw;
            cnt--;                              /* half-samples from the next one to the boundary, 0..P-1 */
            ph = dp >= cnt ? dp - cnt : dp + P - cnt;
            continue;
        }
        uint32_t st = s->state;
        do {
            uint32_t wd = ring[idx++ & mask];
            int32_t i = (int32_t)wd >> 20;
            int32_t q = (int32_t)(wd << 16) >> 20;
            uint32_t na = acc + (uint32_t)(pi * q - pq * i);
            uint32_t a2 = acc + na;             /* half-sample between the previous sample and this one */
            left--;
            for (int hh = 0; hh < 2; hh++, a2 = na + na) {
                uint32_t p = ph;
                ph = (p + 1 == P) ? 0 : p + 1;
                if (st == ZB_DECODE) {          /* sync finished on the first half of this sample */
                    if (p == s->dp)
                        s->last[0] = a2, s->chip = 1;
                    continue;
                }
                if ((use >> p) & 1) {
                    uint32_t *w = s->w[p];
                    int32_t step = (int32_t)(a2 - s->last[p]);
                    s->last[p] = a2;
                    uint32_t w0 = w[0], w1 = w[1];
                    uint32_t n0 = (w0 << 1) | (step > 0);
                    uint32_t n1 = (w1 << 1) | (w0 >> 31);
                    uint32_t n2 = ((w[2] << 1) | (w1 >> 31)) & 0x7FFFFFFFu;
                    w[0] = n0;
                    w[1] = n1;
                    w[2] = n2;
                    uint32_t e = pc32(n0 ^ ZB_SYNC0);
                    if (e <= max_err) {
                        e += pc32(n1 ^ ZB_SYNC1) + pc32(n2 ^ ZB_SYNC2);
                        if (e <= max_err) {
                            s->tag = wd & 15;
                            s->nsamp -= left;
                            sync_hit(s, p, e);
                            s->nsamp += left;
                            st = s->state;
                        }
                    }
                }
                if (st == ZB_CAND && --s->cand_left == 0) {
                    sync_done(s);
                    st = s->state;
                }
            }
            acc = na;
            pi = i;
            pq = q;
        } while (left && st != ZB_DECODE);
    }
    s->pi = pi;
    s->pq = pq;
    s->acc = acc;
    s->ph = ph;
}

#endif

/* ---------------------------------------------------------------------------------------------------------------
 * The fast path: P = 4 with use = 0x5 (4 Msps, the main mode) and P = 5 with use = 0x15.
 *
 * Arithmetic. With d[k] = I[k-1] Q[k] - Q[k-1] I[k] and acc = sum of d, the original chip decision
 * (a2 - last[p] > 0, P half-samples apart) is the sign of a 3-tap sum of d, so neither acc nor last[] is needed:
 *     P = 4   half-sample between samples k-1 and k ("mid"):   d[k] + 2 d[k-1] + d[k-2]
 *             sample k itself ("full"):                        2 d[k] + 2 d[k-1]
 *     P = 5   mid:   d[k] + 2 d[k-1] + 2 d[k-2]                full:  2 d[k] + 2 d[k-1] + d[k-2]
 * The kernels keep n = -256 d (SMUSDX on the packed word with the two gain nibbles cleared; |n| < 2^31) and
 * form the sums with saturating adds. Saturation cannot change their sign:
 *     P = 5:  mid = n + 2 E, E = QADD(d1, d2); full = d2 + 2 E', E' = QADD(n, d1): if E saturates or 2 E does,
 *             |2 (d1 + d2)| >= 2^31 > |n|, so the sign is that of E either way.
 *     P = 4:  mid = QADD(e0, e1), e0 = QADD(n, d1), e1 = QADD(d1, d2): e0 and e1 cannot saturate with opposite
 *             signs (that needs d1 > 0 and d1 < 0), and if one does, the other is more than 2^31 - 512 away from
 *             the opposite rail.  full = sign of e0.
 *
 * Timing. Phase ph is the phase of the half-sample in front of the next sample; it advances by 2 per sample.
 *     P = 4:  ph is always 0 or 2. The sample with ph = 0 gives mid -> phase 0, full -> phase 1; the one with
 *             ph = 2 gives mid -> phase 2, full -> phase 3. Both searched phases are "mid": one chip per sample,
 *             alternating between the two.
 *     P = 5:  a cycle of 5 samples = 2 chips, position j = 3 ph mod 5:
 *             j = 0: mid -> phase 0     j = 1: mid -> phase 2     j = 2: mid -> phase 4, full -> phase 0
 *             j = 3: full -> phase 2    j = 4: full -> phase 4
 *             A decoder on phase dp sees the same shifted: r = j - 3 dp mod 5, mid at r = 0, full at r = 2.
 *
 * Search = two passes over a chunk (64 samples at P = 4, at most 75 at P = 5; at most 32 chips per phase):
 *   zb4_bits / zb5_bits   the chips of the searched phases into one register each, nothing else;
 *   zb_corr               per phase: shift the new chips into the 95-chip register and test every alignment with
 *                         ONE popcount, of (w0 ^ SYNC0) | (w1 ^ SYNC1). Its count is <= the number of chip
 *                         errors, so "count <= max_err" is a necessary condition of a sync hit (on noise it holds
 *                         ~1e-4 of the time; the first-word test of the original 28 %).
 * What passes gets the exact 95-chip compare (corr). If that is a hit, nothing is committed (the kernels read one
 * copy of the state and write the other) and the chunk is redone by slow(), the original loop in the same
 * arithmetic, which does sync_hit / sync_done and the hand-over to the decoder.
 *
 * Pre-filter (use bit 30, ZB_USE_FILT): the samples of a chunk are first copied through the FIR [1 2 1] / 4 on I and
 * Q (zb_filt: two SHADD16 per word on the packed halfwords, exact - the halfwords are multiples of 16 - then
 * rounded to the 12 bits the kernels keep) into zb_t.fbuf, and everything below runs on the copy. The gain index
 * of a sample is still read from the ring. The burst detector (probe) keeps looking at the raw samples.
 *
 * Spur canceller (zb_t.sp_rot[] != 0): see zb_spur. The tone estimates advance on the grid of the burst
 * detector's probes, in every block the detector looks at, idle or not; when a block is demodulated the tones are
 * interpolated to all its samples (zb_spint) and subtracted in the same pass that filters (zb_filtc / zb_canc).
 *
 * State of the kernels: zb5k_t.r[] is a raw image of the register pool. With L = P registers taking the roles
 * word -> d1 -> (d2 | e1) -> free in turn, one step per sample, the word is in r[at], d1 in r[at - 1] and
 * d2 (P = 5) / e1 (P = 4) in r[at - 2], indices mod L.
 * ------------------------------------------------------------------------------------------------------------- */
void zb4_bits(const zb5k_t *in, const uint32_t *p, uint32_t n, zb5k_t *out);
uint32_t zb4_dec(zb5k_t *k, const uint32_t *p, uint32_t n, uint32_t arg);
uint32_t zb_corr(const uint32_t *src, uint32_t *dst, uint32_t bits, const uint32_t *cst);
void zb5_bits(const zb5k_t *in, const uint32_t *p, uint32_t n, zb5k_t *out);
void zb_filt(uint32_t *st, const uint32_t *src, uint32_t n, uint32_t *dst);
uint32_t zb_spur(zbsp_t *sp, const uint32_t *ring, uint32_t mask, uint32_t idx);
void zb_wcor(zbsp_t *sp, const uint32_t *e8, uint32_t lag);
uint32_t zb_fd(zb5k_t *k, const uint32_t *p, uint32_t n, uint32_t track);
void zb_spur_lite(zbsp_t *sp, const uint32_t *ring, uint32_t mask, uint32_t idx);
void zb_spint(const uint32_t *ends, uint32_t *dst);
void zb_canc(const uint32_t *src, uint32_t n, uint32_t *buf);
void zb_filtc(uint32_t *st, const uint32_t *src, uint32_t n, uint32_t *buf);
uint32_t zb5_dec(zb5k_t *k, const uint32_t *p, uint32_t n, uint32_t r);

typedef struct {
    uint32_t x;             /* previous word, gain nibbles cleared */
    int32_t a, b;           /* d1; d2 (P = 5) or e1 (P = 4) */
} zbc_t;

static __attribute__((noinline)) int32_t qadd(int32_t a, int32_t b)
{
    int32_t r = (int32_t)((uint32_t)a + (uint32_t)b);
    if (((a ^ r) & (b ^ r)) < 0)
        r = a < 0 ? INT32_MIN : INT32_MAX;
    return r;
}

static inline int32_t qadd2(int32_t a)
{
    return qadd(a, a);
}

static inline int32_t smusdx(uint32_t x, uint32_t y)    /* x.lo * y.hi - x.hi * y.lo (wraps like the instruction) */
{
    return (int32_t)((uint32_t)((int32_t)(int16_t)x * (int16_t)(y >> 16)) - (uint32_t)((int32_t)(int16_t)(x >> 16) * (int16_t)y));
}

static inline uint32_t dn(uint32_t i, uint32_t L)       /* i - 1 mod L */
{
    return i ? i - 1 : L - 1;
}

static __attribute__((noinline)) void k_get(const zb5k_t *k, uint32_t L, uint32_t at, zbc_t *c)
{
    c->x = k->r[at];
    at = dn(at, L);
    c->a = (int32_t)k->r[at];
    c->b = (int32_t)k->r[dn(at, L)];
}

static __attribute__((noinline)) void k_put(zb5k_t *k, uint32_t L, uint32_t at, const zbc_t *c)
{
    k->r[at] = c->x;
    at = dn(at, L);
    k->r[at] = (uint32_t)c->a;
    k->r[dn(at, L)] = (uint32_t)c->b;
    k->e = qadd(c->a, c->b);
}

static void k_at(zb_t *s, uint32_t L, uint32_t at)      /* move the pool image to position at */
{
    if (s->at != at) {
        zbc_t c;
        k_get(&s->k[s->sel], L, s->at, &c);
        k_put(&s->k[s->sel], L, at, &c);
        s->at = at;
    }
}

/* The guard: a clock line (or any narrow-band interferer) correlates at every lag, the preamble only at whole
 * symbols. The second sum is taken at 0.8 symbol (P = 5: 8 probes) or 1.25 symbols (P = 4: 10 probes); the
 * detector fires only where it stays below half the first one. */
#ifndef ZB_WLAG2
#define ZB_WLAG2(lag) ((lag) == 10 ? 8u : 10u)
#endif
#ifndef ZB_WGUARD
#define ZB_WGUARD 2
#endif
#ifndef ZB_WGD
#define ZB_WGD 1
#endif

#ifndef __arm__
/* C models of the kernels in zbfast.S, operation for operation (host build) */
static inline int32_t qdadd(int32_t a, int32_t b)       /* a + 2 b */
{
    return qadd(a, qadd(b, b));
}
#define ZB_C_KERNELS

static inline uint32_t shadd16(uint32_t a, uint32_t b)  /* per halfword: (a + b) >> 1, signed */
{
    uint32_t lo = (uint32_t)(((int32_t)(int16_t)a + (int16_t)b) >> 1) & 0xFFFF;
    uint32_t hi = (uint32_t)(((int32_t)(int16_t)(a >> 16) + (int16_t)(b >> 16)) >> 1) & 0xFFFF;
    return hi << 16 | lo;
}

static inline uint32_t sat16(int32_t v)
{
    return (uint32_t)(v > 32767 ? 32767 : v < -32768 ? -32768 : v) & 0xFFFF;
}

static inline uint32_t qsub16(uint32_t a, uint32_t b)   /* per halfword: saturated a - b */
{
    return sat16((int16_t)(a >> 16) - (int16_t)(b >> 16)) << 16 | sat16((int16_t)a - (int16_t)b);
}

static inline uint32_t sadd16(uint32_t a, uint32_t b)   /* per halfword: a + b, wrapping */
{
    return ((a & 0xFFFF0000u) + (b & 0xFFFF0000u)) | ((a + b) & 0xFFFF);
}

/* Spur canceller, one block of 64 samples starting at ring index idx; also does the job of zb_probe8 on the
 * cancelled samples and leaves them (e[]) for the weak-signal detector. The tone estimates p[k] are stepped
 * every 16 samples, at the even probes:
 *     T = (p[0] + p[1]) / 2          the tones at this sample (p is kept at twice the sample scale)
 *     e = x - T                      the cancelled sample
 *     p[k] += e' / 8                 e' = mean of e and of the next sample less T: each estimate moves 1/16 of the
 *                                    error (complex LMS)
 *     p[k] *= rot[k]                 on by 16 samples
 * At the odd probes T is the mean of the two neighbours. With the gain index below 13 the tones are far below any
 * signal: T = 0, no update, the estimates just turn.
 * Returns sum(|eI| + |eQ|) | sum(gain index) << 16 | count(gain index <= gmax) << 24. */
#ifndef ZB_SP_SH
#define ZB_SP_SH 3                              /* (zbfast.S has the same shift) */
#endif
uint32_t zb_spur(zbsp_t *sp, const uint32_t *ring, uint32_t mask, uint32_t idx)
{
    uint32_t p[2] = {sp->p[0], sp->p[1]}, amp = 0, tags = 0, low = 0;
    uint32_t *t = (uint32_t *)((uint8_t *)sp + sp->boff), *e = t + 9;
    for (uint32_t j = 0; j < 8; j++, idx += 8) {
        uint32_t x = ring[idx & mask], g = x & 15, tt = 0, m;
        tags += g;
        low += g <= sp->gmax;
        x &= ~0x000F000Fu;
        m = x;
        if (!(j & 1)) {
            if (g >= 13) {
                tt = shadd16(p[0], p[1]);
                x = qsub16(x, tt);
                m = shadd16(x, qsub16(ring[(idx + 1) & mask] & ~0x000F000Fu, tt));
                uint32_t d = ((uint32_t)((int32_t)m >> ZB_SP_SH) & 0xFFFF0000u) |
                             ((uint32_t)((int32_t)(int16_t)m >> ZB_SP_SH) & 0xFFFF);
                p[0] = sadd16(p[0], d);
                p[1] = sadd16(p[1], d);
            }
            for (uint32_t k = 0; k < 2; k++) {
                int32_t re = (int16_t)(p[k] >> 16), im = (int16_t)p[k];
                int32_t co = (int16_t)(sp->rot[k][0] >> 16), si = (int16_t)sp->rot[k][0];
                int32_t nr = (int32_t)(((uint32_t)(re * co) - (uint32_t)(im * si)) << 1);   /* (wraps like SMUAD) */
                int32_t ni = (int32_t)((uint32_t)(re * si) + (uint32_t)(im * co)) >> 15;
                p[k] = ((uint32_t)nr & 0xFFFF0000u) | ((uint32_t)ni & 0xFFFF);
            }
        } else if (g >= 13) {
            tt = shadd16(t[j - 1], shadd16(p[0], p[1]));
            x = qsub16(x, tt);
            m = shadd16(x, qsub16(ring[(idx + 1) & mask] & ~0x000F000Fu, tt));
        }
        t[j] = tt;
        e[j] = m;                                   /* for the weak-signal detector: the mean of two samples
                                                       (halves the noise, takes out lines near fs / 2) */
        amp += (uint32_t)((int16_t)(x >> 16) < 0 ? -(int16_t)(x >> 16) : (int16_t)(x >> 16)) +
               (uint32_t)((int16_t)x < 0 ? -(int16_t)x : (int16_t)x);
    }
    t[8] = t[6] ? shadd16(p[0], p[1]) : 0;          /* nothing to subtract while the gain is low */
    sp->p[0] = p[0];
    sp->p[1] = p[1];
    return amp >> 4 | tags << 16 | low << 24;
}

/* zb_spur without the detector's part, for the blocks of a frame being decoded: only the tones (t[]) */
void zb_spur_lite(zbsp_t *sp, const uint32_t *ring, uint32_t mask, uint32_t idx)
{
    uint32_t p[2] = {sp->p[0], sp->p[1]};
    uint32_t *t = (uint32_t *)((uint8_t *)sp + sp->boff);
    for (uint32_t j = 0; j < 8; j += 2, idx += 16) {
        uint32_t x = ring[idx & mask], g = x & 15, tt = 0, t1 = 0;
        x &= ~0x000F000Fu;
        if (g >= 13) {
            tt = shadd16(p[0], p[1]);
            x = qsub16(x, tt);
            uint32_t m = shadd16(x, qsub16(ring[(idx + 1) & mask] & ~0x000F000Fu, tt));
            uint32_t d = ((uint32_t)((int32_t)m >> ZB_SP_SH) & 0xFFFF0000u) |
                         ((uint32_t)((int32_t)(int16_t)m >> ZB_SP_SH) & 0xFFFF);
            p[0] = sadd16(p[0], d);
            p[1] = sadd16(p[1], d);
        }
        for (uint32_t k = 0; k < 2; k++) {
            int32_t re = (int16_t)(p[k] >> 16), im = (int16_t)p[k];
            int32_t co = (int16_t)(sp->rot[k][0] >> 16), si = (int16_t)sp->rot[k][0];
            int32_t nr = (int32_t)(((uint32_t)(re * co) - (uint32_t)(im * si)) << 1);
            int32_t ni = (int32_t)((uint32_t)(re * si) + (uint32_t)(im * co)) >> 15;
            p[k] = ((uint32_t)nr & 0xFFFF0000u) | ((uint32_t)ni & 0xFFFF);
        }
        if (g >= 13)                                /* (the gain index of the even probe decides for both) */
            t1 = shadd16(tt, shadd16(p[0], p[1]));
        t[j] = tt;
        t[j + 1] = t1;
    }
    t[8] = t[6] ? shadd16(p[0], p[1]) : 0;
    sp->p[0] = p[0];
    sp->p[1] = p[1];
}

/* Weak-signal detector: the preamble repeats every symbol (16 us = 10 probes at 5 Msps, 8 at 4 Msps), so
 * e[j] conj(e[j - lag]) adds up coherently over a preamble whatever its carrier offset, and to nothing on noise,
 * Wi-Fi and BLE. Leaky sums over ~4 blocks of the 8 new probes e8[] against the ones lag probes earlier. */
void zb_wcor(zbsp_t *sp, const uint32_t *e8, uint32_t lag)
{
    int64_t sr = 0, si = 0, se = 0, gr = 0, gi = 0;
    const uint32_t *o = sp->old + 10 - (lag & 0xFF);    /* e[j - lag] for j = 0: the lag-th from the end */
    const uint32_t *o2 = sp->old + 10 - (lag >> 8);     /* lag = symbol | guard lag << 8, both 8..10 probes */
    for (uint32_t j = 0; j < 8; j++) {
        uint32_t a = e8[j], b = o[j], g = o2[j];
        int32_t ai = (int16_t)(a >> 16), aq = (int16_t)a, bi = (int16_t)(b >> 16), bq = (int16_t)b;
        int32_t gI = (int16_t)(g >> 16), gQ = (int16_t)g;
        sr += (int32_t)((uint32_t)(ai * bi) + (uint32_t)(aq * bq)) >> 6;
        si += (int32_t)((uint32_t)(aq * bi) - (uint32_t)(ai * bq)) >> 6;
        se += (int32_t)((uint32_t)(ai * ai) + (uint32_t)(aq * aq)) >> 6;
        gr += (int32_t)((uint32_t)(ai * gI) + (uint32_t)(aq * gQ)) >> 6;
        gi += (int32_t)((uint32_t)(aq * gI) - (uint32_t)(ai * gQ)) >> 6;
    }
    sp->qre = (int32_t)((uint32_t)(sp->qre - (sp->qre >> 2)) + (uint32_t)gr);
    sp->qim = (int32_t)((uint32_t)(sp->qim - (sp->qim >> 2)) + (uint32_t)gi);
    sp->pre = (int32_t)((uint32_t)(sp->pre - (sp->pre >> 2)) + (uint32_t)sr);
    sp->pim = (int32_t)((uint32_t)(sp->pim - (sp->pim >> 2)) + (uint32_t)si);
    sp->en = (int32_t)((uint32_t)(sp->en - (sp->en >> 2)) + (uint32_t)se);
    sp->old[0] = sp->old[8];
    sp->old[1] = sp->old[9];
    for (uint32_t j = 0; j < 8; j++)
        sp->old[2 + j] = e8[j];
}

/* the tones at all 64 samples of a block: straight lines between the 9 values on the probe grid */
void zb_spint(const uint32_t *ends, uint32_t *dst)
{
    for (uint32_t j = 0; j < 8; j++, dst += 8) {
        uint32_t a = ends[j], b = ends[j + 1];
        dst[0] = a;
        dst[4] = shadd16(a, b);
        dst[2] = shadd16(a, dst[4]);
        dst[6] = shadd16(dst[4], b);
        dst[1] = shadd16(a, dst[2]);
        dst[3] = shadd16(dst[2], dst[4]);
        dst[5] = shadd16(dst[4], dst[6]);
        dst[7] = shadd16(dst[6], b);
    }
}

/* buf[i] = src[i] - buf[i]: the samples with the tones in buf taken out (rounded for the BIC of the kernels) */
void zb_canc(const uint32_t *src, uint32_t n, uint32_t *buf)
{
    for (uint32_t i = 0; i < n; i++)
        buf[i] = qsub16(src[i] & ~0x000F000Fu, buf[i]) + 0x00080008u;
}

/* the same followed by the pre-filter (zb_filt) */
void zb_filtc(uint32_t *st, const uint32_t *src, uint32_t n, uint32_t *buf)
{
    uint32_t x = st[0], h = st[1];
    for (uint32_t i = 0; i < n; i++) {
        uint32_t cur = qsub16(src[i] & ~0x000F000Fu, buf[i]), hn = shadd16(cur, x);
        buf[i] = shadd16(hn, h) + 0x00080008u;
        x = cur;
        h = hn;
    }
    st[0] = x;
    st[1] = h;
}

void zb_fe(uint32_t *dst, const uint32_t *src, uint32_t n, uint32_t sum, uint32_t *h)
{
    const uint32_t st = sum & ZB_FE_PAIRS ? 2 : 1;      /* words per sample */
    uint32_t h0 = 0, h1 = 0, h2 = 0, h3 = 0;
    if (sum & ZB_FE_MF)
        h0 = h[0], h1 = h[1], h2 = h[2], h3 = h[3];
    for (; n; n--, src += 4 * st) {
        uint32_t w = src[0];
        if (sum & ZB_FE_MF) {
            /* (h0 + m) / 8 + (h1 + h2 + h3) / 4 = [1 2 2 2 1] / 8 in halving adds. The gain nibbles are masked only at
             * the end: they are below the last bit of the samples */
            const uint32_t m = shadd16(shadd16(w, src[st]), shadd16(src[2 * st], src[3 * st]));
            const uint32_t y = shadd16(shadd16(shadd16(h0, m), h2), shadd16(h1, h3));
            h0 = h1, h1 = h2, h2 = h3, h3 = m;
            w = (y & ~0x000F000Fu) | (w & 0x000F000Fu);
        } else if (sum & 1) {
            uint32_t e = shadd16(src[0], src[st]) & ~0x000F000Fu, l = shadd16(src[2 * st], src[3 * st]) & ~0x000F000Fu;
            w = ((shadd16(e, l) + 0x00080008u) & ~0x000F000Fu) | (w & 0x000F000Fu);
        }
        *dst++ = w;
    }
    if (sum & ZB_FE_MF)
        h[0] = h0, h[1] = h1, h[2] = h2, h[3] = h3;
}

/* Fast decoder kernel, 20 Msps: one chip = 10 words. p points at the first of the 4 words around a chip boundary
 * (2 in front, 2 behind). E = mean of the first two, L = of the last two, Z = of all four; the chip is the sign
 * of Im(Z conj(Z of the boundary before)) (SMUSDX), and the same with E and with L gives the chips one raw
 * sample early and late for the timing tracking (only if track != 0: it is done on every ZB_FD_TKN-th symbol).
 * k->r[0..2] = previous Z, E, L; b[0] = symbol register with the marker, b[1], b[2] = early / late chip
 * histories. Up to n chips; ends after the chip that pushes the marker out.
 * track bit 1: every sample is in the ring twice (the words 0, 2, 4, 6 at p, chips 20 words apart).
 * Returns chips done | symbol complete << 31. */
uint32_t zb_fd(zb5k_t *k, const uint32_t *p, uint32_t n, uint32_t track)
{
    uint32_t zp = k->r[0], ep = k->r[1], lp = k->r[2], sw = k->b[0], i = 0, done = 0;
    const uint32_t st = track & 2 ? 2 : 1;
    track &= 1;
    while (i < n && !done) {
        uint32_t e = shadd16(p[0], p[st]), l = shadd16(p[2 * st], p[3 * st]), z = shadd16(e, l);
        if (track) {
            k->b[1] = k->b[1] << 1 | (uint32_t)smusdx(ep, e) >> 31;
            k->b[2] = k->b[2] << 1 | (uint32_t)smusdx(lp, l) >> 31;
        }
        done = sw >> 31;
        sw = sw << 1 | (uint32_t)smusdx(zp, z) >> 31;
        zp = z;
        ep = e;
        lp = l;
        p += 10 * st;
        i++;
    }
    k->r[0] = zp;
    k->r[1] = ep;
    k->r[2] = lp;
    k->b[0] = sw;
    return i | done << 31;
}

void zb_filt(uint32_t *st, const uint32_t *src, uint32_t n, uint32_t *dst)
{
    uint32_t x = st[0], h = st[1];
    while (n--) {
        uint32_t cur = *src++ & ~0x000F000Fu, hn = shadd16(cur, x);
#ifdef ZB_FILT11                                     /* experiment (host only): [1 1] / 2 */
        *dst++ = hn + 0x00080008u;
#else
        *dst++ = shadd16(hn, h) + 0x00080008u;
#endif
        x = cur;
        h = hn;
    }
    st[0] = x;
    st[1] = h;
}

void zb4_bits(const zb5k_t *in, const uint32_t *p, uint32_t n, zb5k_t *out)
{
    zbc_t c;
    uint32_t b[2] = {0, 0};
    k_get(in, 4, 0, &c);
    for (uint32_t i = 0; i < n; i++) {
        uint32_t cur = p[i] & ~0x000F000Fu;
        int32_t nn = smusdx(c.x, cur), e0 = qadd(nn, c.a);
        b[i & 1] = b[i & 1] << 1 | (uint32_t)qadd(e0, c.b) >> 31;
        c.x = cur;
        c.a = nn;
        c.b = e0;
    }
    k_put(out, 4, 0, &c);
    out->b[0] = b[0];
    out->b[1] = b[1];
}

uint32_t zb4_dec(zb5k_t *k, const uint32_t *p, uint32_t n, uint32_t arg)
{
    zbc_t c;
    uint32_t sw = k->b[0], done = 0, i = 0, q = arg >> 8;
    k_get(k, 4, q, &c);
    while (i < n && !done) {
        uint32_t cur = p[i++] & ~0x000F000Fu;
        int32_t nn = smusdx(c.x, cur), e0 = qadd(nn, c.a);
        uint32_t other = (uint32_t)qadd(e0, arg & 1 ? c.b : 0) >> 31;
        k->b[1 + (q & 1)] = k->b[1 + (q & 1)] << 1 | other;
        if (q & 1) {
            done = sw >> 31;
            sw = sw << 1 | (uint32_t)qadd(e0, arg & 1 ? 0 : c.b) >> 31;
        }
        c.x = cur;
        c.a = nn;
        c.b = e0;
        q = (q + 1) & 3;
    }
    k_put(k, 4, q, &c);
    k->b[0] = sw;
    return i | done << 31;
}

uint32_t zb_corr(const uint32_t *src, uint32_t *dst, uint32_t bits, const uint32_t *cst)
{
    uint32_t w0 = src[0], w1 = src[1], m = cst[3];
    dst[2] = (m == 32 ? w1 : src[2] << m | w1 >> (32 - m)) & 0x7FFFFFFFu;
    for (; m; bits <<= 1) {
        w1 = w1 << 1 | w0 >> 31;
        w0 = w0 << 1 | bits >> 31;
        m--;
        if (pc32((w0 ^ cst[0]) | (w1 ^ cst[1])) << 24 < cst[2]) {
            dst[0] = w0;
            dst[1] = w1;
            return m + 1;
        }
    }
    dst[0] = w0;
    dst[1] = w1;
    return 0;
}

void zb5_bits(const zb5k_t *in, const uint32_t *p, uint32_t n, zb5k_t *out)
{
    zbc_t c;
    uint32_t j = out->b[0], b[3] = {1, 1, 1};
    k_get(in, 5, j, &c);
    while (n--) {
        uint32_t cur = *p++ & ~0x000F000Fu;
        int32_t nn = smusdx(c.x, cur);
        uint32_t mid = (uint32_t)qdadd(nn, qadd(c.a, c.b)) >> 31;
        uint32_t full = (uint32_t)qdadd(c.b, qadd(nn, c.a)) >> 31;
        if (j < 3)
            b[j] = b[j] << 1 | mid;
        if (j >= 2)
            b[j - 2] = b[j - 2] << 1 | full;
        c.x = cur;
        c.b = c.a;
        c.a = nn;
        j = j == 4 ? 0 : j + 1;
    }
    k_put(out, 5, j, &c);
    for (uint32_t i = 0; i < 3; i++)
        out->b[i] = b[i];
}

uint32_t zb5_dec(zb5k_t *k, const uint32_t *p, uint32_t n, uint32_t r)
{
    zbc_t c;
    uint32_t sw = k->b[0], done = 0, i = 0;
    k_get(k, 5, r, &c);
    while (i < n && !done) {
        uint32_t cur = p[i++] & ~0x000F000Fu;
        int32_t nn = smusdx(c.x, cur);
        uint32_t mid = (uint32_t)qdadd(nn, qadd(c.a, c.b)) >> 31, full = (uint32_t)qdadd(c.b, qadd(nn, c.a)) >> 31;
        if (r == 2 || r == 4)
            k->b[1] = k->b[1] << 1 | (r == 2 ? mid : full);         /* dp - 1 */
        if (r == 0 || r == 3)
            k->b[2] = k->b[2] << 1 | (r == 0 ? full : mid);         /* dp + 1 */
        if (r == 0 || r == 2) {
            done = sw >> 31;
            sw = sw << 1 | (r ? full : mid);
        }
        c.x = cur;
        c.b = c.a;
        c.a = nn;
        r = r == 4 ? 0 : r + 1;
    }
    k_put(k, 5, r, &c);
    k->b[0] = sw;
    return i | done << 31;
}
#endif

/* The original loops (search and decode) in the arithmetic of the fast path, one sample at a time: exact, any
 * state. left = samples of the whole zb_process call not yet consumed (for the sample index of a sync hit).
 * Runs until n samples are done or the state changes between ZB_DECODE and the rest. Returns samples consumed. */
static __attribute__((noinline)) uint32_t slow(zb_t *s, uint32_t P, const uint32_t *p, const uint32_t *raw, uint32_t n,
                                               uint32_t left)
{
    zb5k_t *k = &s->k[s->sel];
    zbc_t c;
    uint32_t ph = s->ph, st = s->state, done = 0;
    const uint32_t dec = st == ZB_DECODE;
    k_get(k, P, s->at, &c);
    do {
        uint32_t wd = *raw++, cur = *p++ & ~0x000F000Fu, bit[2], quit = 0;  /* wd: for the gain index only */
        int32_t nn = smusdx(c.x, cur), e0 = qadd(nn, c.a);
#ifdef ZB_SOFT
        int64_t soft[2];
        if (P == 4) {
            soft[0] = -((int64_t)e0 + c.b);
            soft[1] = -2 * (int64_t)e0;
        } else {
            soft[0] = -((int64_t)nn + 2 * ((int64_t)c.a + c.b));
            soft[1] = -(2 * ((int64_t)nn + c.a) + c.b);
        }
        if (ZB_SOFT == 3) {                         /* limiter: divide by the power of the two samples */
            int64_t pw = 1;
            for (int q = 0; q < 2; q++) {
                uint32_t wq = q ? cur : c.x;
                pw += (int64_t)(int16_t)(wq >> 16) * (int16_t)(wq >> 16) + (int64_t)(int16_t)wq * (int16_t)wq;
            }
            soft[0] = soft[0] * 4096 / pw;
            soft[1] = soft[1] * 4096 / pw;
        }
#endif
        if (P == 4) {
            bit[0] = qadd(e0, c.b) < 0;
            bit[1] = e0 < 0;
        } else {
            bit[0] = qadd(nn, qadd2(qadd(c.a, c.b))) < 0;
            bit[1] = qadd(c.b, qadd2(e0)) < 0;
        }
        left--;
        done++;
        for (int hh = 0; hh < 2; hh++) {
            uint32_t pp = ph;
            ph = pp + 1 == P ? 0 : pp + 1;
            if (quit)                               /* a frame ended on the first half of this sample */
                continue;
            if (st == ZB_DECODE) {
                if (pp == s->dp) {
                    uint32_t sw = k->b[0];
                    k->b[0] = sw << 1 | bit[hh];
#ifdef ZB_SOFT
                    s->sv[s->sv_k & 31] = soft[hh];
                    s->sv_k++;
                    if (sw >> 31) {
                        int64_t v[32], best = -1, cap = 0;
                        for (int q = 1; q < 32; q++)
                            cap += s->sv[q] < 0 ? -s->sv[q] : s->sv[q];
                        cap = cap * ZB_SOFT_CAP / 31;
                        for (int q = 1; q < 32; q++)
                            v[q] = ZB_SOFT == 2 ? (s->sv[q] > cap ? cap : s->sv[q] < -cap ? -cap : s->sv[q]) : s->sv[q];
                        for (uint32_t t = 0; t < 8; t++) {
                            int64_t m = 0;
                            for (int q = 1; q < 32; q++)
                                m += (zb_tmpl[t] >> (31 - q)) & 1 ? v[q] : -v[q];
                            if ((m < 0 ? -m : m) > best) {
                                best = m < 0 ? -m : m;
                                s->sv_force = 1 + (m < 0 ? t + 8 : t);
                            }
                        }
                        s->sv_k = 0;
                    }
#endif
                    if (sw >> 31) {                 /* 32nd chip boundary of the symbol */
                        sw = k->b[0] & 0x7FFFFFFFu;
                        k->b[0] = 1;
                        s->tag = wd & 15;
                        symbol(s, sw);
                        s->tk_skip = 1;             /* (no neighbour chips here; the fast decoders never get here) */
                        st = s->state;
                        quit = st != ZB_DECODE;
                    }
                }
                continue;
            }
            if (!(pp & 1)) {
                uint32_t *w = k->w[pp >> 1];
                uint32_t w0 = w[0], w1 = w[1];
                uint32_t n0 = (w0 << 1) | bit[hh];
                uint32_t n1 = (w1 << 1) | (w0 >> 31);
                uint32_t n2 = ((w[2] << 1) | (w1 >> 31)) & 0x7FFFFFFFu;
                w[0] = n0;
                w[1] = n1;
                w[2] = n2;
                uint32_t e = pc32(n0 ^ ZB_SYNC0) + pc32(n1 ^ ZB_SYNC1) + pc32(n2 ^ ZB_SYNC2);
                if (e <= s->max_err) {
                    s->tag = wd & 15;
                    s->nsamp -= left;
                    sync_hit(s, pp, e);
                    s->nsamp += left;
                    st = s->state;
                }
            }
            if (st == ZB_CAND && --s->cand_left == 0) {
                sync_done(s);
                st = s->state;
                if (st == ZB_DECODE && (s->use & ZB_USE_RAWDEC)) {
                    /* hand over to zb_fdec: the next chip boundary of phase dp, in raw samples. Half-sample h
                     * (2 k = sample k, 2 k - 1 = between k - 1 and k) is raw offset 2 h for a plain pick. */
                    uint32_t hn = 2 * (s->nsamp - left) - 2 + (uint32_t)hh;     /* the next half-sample */
                    uint32_t pos = 2 * (hn + (s->dp >= ph ? s->dp - ph : s->dp + P - ph)) - 2;
                    if (s->use & ZB_USE_FESUM)
                        pos += 2;
                    if (s->use & ZB_USE_FEMF)
                        pos -= 8;                       /* the matched filter delays by two decimated samples */
                    if (s->fmode && (s->use & ZB_USE_FILT))
                        pos -= 4;                       /* the pre-filter delays by one decimated sample */
                    zb_fd_pos(s) = pos;
                    s->k[0].r[0] = s->k[0].r[1] = s->k[0].r[2] = 0;
                    s->k[0].b[0] = 1;
                    quit = 1;
                }
            }
        }
        c.x = cur;
        c.b = P == 4 ? e0 : c.a;
        c.a = nn;
    } while (done < n && (st == ZB_DECODE) == dec);
    k_put(k, P, s->at, &c);
    s->ph = ph;
    if (s->nz < 0x10000)
        s->nz += done;
    return done;
}

static void shift_in(const uint32_t *src, uint32_t *dst, uint32_t bits, uint32_t m)    /* m = 0..32 chips */
{
    uint32_t w0 = src[0], w1 = src[1], w2 = src[2];
    if (m == 32) {
        w2 = w1 & 0x7FFFFFFFu;
        w1 = w0;
        w0 = bits;
    } else if (m) {
        w2 = (w2 << m | w1 >> (32 - m)) & 0x7FFFFFFFu;
        w1 = w1 << m | w0 >> (32 - m);
        w0 = w0 << m | bits >> (32 - m);
    }
    dst[0] = w0;
    dst[1] = w1;
    dst[2] = w2;
}

/* zb_corr with the exact compare on what its filter lets through. 1: a sync hit is in these chips (dst is
 * garbage), 0: none, dst = the register after all chips. cst[3] = m is used up. */
static uint32_t corr(const uint32_t *src, uint32_t *dst, uint32_t bits, uint32_t *cst, uint32_t max_err)
{
    uint32_t tmp[3], ret;
    while ((ret = zb_corr(src, dst, bits, cst)) != 0) {
        uint32_t k = cst[3] - (ret - 1);            /* chips taken, 1..32 */
        shift_in(src, tmp, 0, k);
        tmp[0] = dst[0];
        tmp[1] = dst[1];
        if (pc32(tmp[0] ^ ZB_SYNC0) + pc32(tmp[1] ^ ZB_SYNC1) + pc32(tmp[2] ^ ZB_SYNC2) <= max_err)
            return 1;
        if (ret == 1)                               /* that was the last chip; dst[2] is right already */
            return 0;
        src = tmp;
        bits <<= k;
        cst[3] = ret - 1;
    }
    return 0;
}

/* a hit needs 70 chips in a register after a clear (the zeros still in it cost more than 14 errors: the sync
 * pattern has 15 ones in its chips 69..94): none while 2 nz <= 69 P samples have been searched. max_err <= 14. */
#define ZB_NZ_CHIPS 69

/* second half of a search chunk: the new chips (bits[i], m[i] of them, oldest in bit 31) of every searched phase
 * go into the sync registers of the other state copy, with the correlator unless a hit is impossible (or not
 * wanted yet: lazy). 1 = done, the other copy is now the state; 0 = sync hit somewhere, nothing changed. */
static uint32_t pass2(zb_t *s, const uint32_t *bits, const uint32_t *m, uint32_t nreg, uint32_t n)
{
    const zb5k_t *k = &s->k[s->sel];
    zb5k_t *kn = &s->k[s->sel ^ 1];
    const uint32_t nz = s->nz < 0x10000 ? s->nz + n : s->nz;
#ifdef ZB_LAZY
    const uint32_t lazy = (s->use & ZB_USE_LAZY) && s->gate && s->qmax && s->g_on && !s->g_qual && !s->lock;
#else
    const uint32_t lazy = 0;                        /* (lazy search is compiled in with -DZB_LAZY only) */
#endif
    if ((2 * nz <= ZB_NZ_CHIPS * s->P && s->max_err <= 14) || lazy) {
        for (uint32_t i = 0; i < nreg; i++) {
            shift_in(k->w[i], kn->w[i], bits[i], m[i]);
            /* lazy: the correlator starts with the chunk after the one that ends in something periodic */
            if (lazy && pc32(kn->w[i][0] ^ kn->w[i][1]) <= s->qerr)
                s->lock = 1;
        }
    } else {
        uint32_t cst[4] = {ZB_SYNC0, ZB_SYNC1, s->max_err > 31 ? 0xFFFFFFFFu : (s->max_err + 1) << 24, 0};
        for (uint32_t i = 0; i < nreg; i++) {
            cst[3] = m[i];
            if (!m[i])
                shift_in(k->w[i], kn->w[i], 0, 0);
            else if (corr(k->w[i], kn->w[i], bits[i], cst, s->max_err))
                return 0;
        }
    }
    s->sel ^= 1;
    s->nz = nz;
    return 1;
}

/* Symbol timing tracking. The decode kernels also collect the chips of the two neighbouring timing phases
 * (dp - 1 = half a sample early, dp + 1 = late). After every symbol the three chip sets are compared with the
 * template that was decided: over ZB_TK_WIN symbols with a credible decision (fewer than ZB_SYM_BAD chip errors),
 * if a neighbour has at least ZB_TK_MIN fewer chip errors than dp (and not more than the other neighbour), dp
 * moves there. A clock offset of 100 ppm is one half-sample per 1 ms (62 symbols) at 5 Msps, so one step per
 * window is far more than needed; symbols without a credible decision (collision, noise) do not vote at all.
 */
#ifndef ZB_TK_WIN
#define ZB_TK_WIN 8
#endif
#ifndef ZB_TK_MIN
#define ZB_TK_MIN 4
#endif
#define ZB_SYM_BAD 10
/* Decode abort. Random chips are at least 8 errors away from every template 97 % of the time; a frame that still
 * passes FCS at the sensitivity limit has such symbols rarely and never many in a row. A counter goes up by 2 on
 * every symbol with >= ZB_AB_E errors and down by 1 otherwise; at ZB_AB_LIM (about 13 garbage symbols, 0.2 ms)
 * the decode is given up and the sync search resumes. On frames that passed FCS in the noise tests the counter
 * peaked at 8. */
#define ZB_AB_E 8
#ifndef ZB_AB_LIM
#define ZB_AB_LIM 24
#endif

#ifndef ZB_FD_TKN
#define ZB_FD_TKN 4
#define ZB_FD_WIN 2
#define ZB_FD_MIN 2
#endif

static void frame_symbol(zb_t *s, zb5k_t *k, uint32_t wd, uint32_t early, uint32_t late, uint32_t lag)
{
    uint32_t sw = k->b[0] & 0x7FFFFFFFu;            /* 32 chip boundaries seen: 31 chips of a symbol */
    k->b[0] = 1;
    s->tag = wd & 15;
    symbol(s, sw);
    if (s->state != ZB_DECODE)
        return;
    if (s->sym_e >= ZB_AB_E) {
        s->bad += 2;
        if (s->bad >= ZB_AB_LIM && s->nsym > 2) {
            s->nabort++;
            to_search(s);
            return;
        }
    } else if (s->bad)
        s->bad--;
    if (s->sym_e >= ZB_SYM_BAD)
        return;
    if (lag == 2)                                   /* 20 Msps decoder, a symbol without the neighbours */
        return;
    if (s->tk_skip) {                               /* the neighbours have not seen a whole symbol yet */
        s->tk_skip = 0;
        return;
    }
    /* compared: the 30 chips in front of the last one. If the chip of the last boundary on dp + 1 is still to come
     * (lag) its register is one chip behind the other two. */
    const uint32_t t = zb_tmpl[s->sym_i] >> 1;
    uint32_t eo = pc32((sw >> 1) ^ t);
    uint32_t ee = pc32(((early >> 1) ^ t) & 0x3FFFFFFFu);
    uint32_t el = pc32(((late >> (lag ^ 1)) ^ t) & 0x3FFFFFFFu);
    s->tk_e += (int32_t)(ee - eo);
    s->tk_l += (int32_t)(el - eo);
    const uint32_t rawd = s->use & ZB_USE_RAWDEC;
    if (++s->tk_n < (rawd ? ZB_FD_WIN : ZB_TK_WIN))
        return;
    int32_t de = s->tk_e, dl = s->tk_l;
    s->tk_n = 0;
    s->tk_e = s->tk_l = 0;
    const int32_t tmin = rawd ? ZB_FD_MIN : ZB_TK_MIN;
    if (de <= -tmin && de <= dl) {
        if (s->use & ZB_USE_RAWDEC)
            zb_fd_pos(s)--;                         /* 20 Msps decoder: one raw sample earlier */
        else
            s->dp = s->dp ? s->dp - 1 : s->P - 1;   /* its next boundary is the first one of the next symbol */
        s->tk_skip = 1;
        s->nstep++;
    } else if (dl <= -tmin) {
        if (s->use & ZB_USE_RAWDEC)
            zb_fd_pos(s)++;
        else if (lag)
            s->tk_pend = 1;                         /* after the next sample, which holds its last boundary */
        else
            s->dp = s->dp + 1 == s->P ? 0 : s->dp + 1;
        s->tk_skip = 1;
        s->nstep++;
    }
}

static uint32_t search4(zb_t *s, const uint32_t *p, const uint32_t *raw, uint32_t n, uint32_t left)
{
    if (n > 64)
        n = 64;
    if (s->state != ZB_SEARCH || n < 4)
        return slow(s, 4, p, raw, n, left);
    n &= ~3u;
    k_at(s, 4, 0);
    zb5k_t *kn = &s->k[s->sel ^ 1];
    zb4_bits(&s->k[s->sel], p, n, kn);
    const uint32_t i0 = s->ph >> 1, h = n >> 1, m[2] = {h, h};
    uint32_t bits[2];
    bits[i0] = kn->b[0] << (32 - h);                /* the first sample belongs to phase ph */
    bits[i0 ^ 1] = kn->b[1] << (32 - h);
    return pass2(s, bits, m, 2, n) ? n : slow(s, 4, p, raw, n, left);
}

static uint32_t decode4(zb_t *s, const uint32_t *p, const uint32_t *raw, uint32_t n)
{
    if (n > 4096)
        n = 4096;
    if (s->tk_pend)
        n = 1;                                      /* one sample on the old phase, then one half-sample later */
    /* the chip boundaries of phase dp are on the samples that start with ph = dp & 2; the kernel has them at
     * the odd pool positions */
    uint32_t q = s->at;
    const uint32_t odd = s->dp & 1;
    if ((q & 1) != (s->ph == (s->dp & 2)))
        k_at(s, 4, q = (q + 1) & 3);
    zb5k_t *k = &s->k[s->sel];
    uint32_t ret = zb4_dec(k, p, n, odd | q << 8), c = ret & 0x7FFFFFFFu;
    s->at = (q + c) & 3;
    s->ph = (s->ph + 2 * c) & 3;
    if (s->tk_pend) {
        s->tk_pend = 0;
        s->dp = (s->dp + 1) & 3;
    } else if (ret >> 31)                           /* dp even: b[1] is dp - 1, b[2] dp + 1; dp odd: the reverse */
        frame_symbol(s, k, raw[c - 1], k->b[1 + odd], k->b[2 - odd], odd);
    return c;
}

#ifdef ZB_FAST5
static inline uint32_t mod5(uint32_t t)                 /* t < 81000 */
{
    return t - 5 * ((t * 52429u) >> 18);
}

static const uint8_t zb_pos[5] = {0, 3, 1, 4, 2};       /* 3 ph mod 5 */

static uint32_t search5(zb_t *s, const uint32_t *p, const uint32_t *raw, uint32_t n, uint32_t left)
{
    if (n > 75)
        n = 75;
    if (s->state != ZB_SEARCH)
        return slow(s, 5, p, raw, n, left);
    const uint32_t j = zb_pos[s->ph];
    k_at(s, 5, j);
    zb5k_t *kn = &s->k[s->sel ^ 1];
    kn->b[0] = j;
    zb5_bits(&s->k[s->sel], p, n, kn);
    uint32_t bits[3], m[3];
    for (uint32_t i = 0; i < 3; i++) {
        uint32_t b = kn->b[i];
        m[i] = 31 - (uint32_t)__builtin_clz(b);
        bits[i] = m[i] ? (b ^ 1u << m[i]) << (32 - m[i]) : 0;
    }
    if (!pass2(s, bits, m, 3, n))
        return slow(s, 5, p, raw, n, left);
    s->ph = mod5(s->ph + 2 * n);
    s->at = zb_pos[s->ph];
    return n;
}

static uint32_t decode5(zb_t *s, const uint32_t *p, const uint32_t *raw, uint32_t n)
{
    if (n > 4096)
        n = 4096;
    if (s->tk_pend)
        n = 1;                                      /* one sample on the old phase, then one half-sample later */
    uint32_t r = zb_pos[s->ph] + 5 - zb_pos[s->dp];
    if (r >= 5)
        r -= 5;
    k_at(s, 5, r);
    zb5k_t *k = &s->k[s->sel];
    uint32_t ret = zb5_dec(k, p, n, r), c = ret & 0x7FFFFFFFu;
    s->at = mod5(r + c);
    s->ph = mod5(s->ph + 2 * c);
    if (s->tk_pend) {
        s->tk_pend = 0;
        s->dp = s->dp == 4 ? 0 : s->dp + 1;
    } else if (ret >> 31)                           /* ended on the "full" boundary (r = 2): dp + 1 lags */
        frame_symbol(s, k, raw[c - 1], k->b[1], k->b[2], s->at == 3);
    return c;
}
#endif

/* spur canceller / weak-signal detector: look at the block of 64 samples at ring index idx (burst detector, or
 * the demodulator when the detector is off). The two banks hold this block and the one in front of it. */
static __attribute__((noinline)) uint32_t spur_block(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t idx, uint32_t lite)
{
    zbsp_t *sp = &s->sp;
    for (uint32_t k = 0; k < 2; k++)
        if (sp->cfg[k] != s->sp_rot[k]) {           /* new tone: the rotation over 16 samples = the square */
            int32_t co = (int16_t)(s->sp_rot[k] >> 16), si = (int16_t)s->sp_rot[k];
            uint32_t c2 = (uint32_t)((co * co - si * si) >> 15) << 16, s2 = (uint32_t)((2 * co * si) >> 15);
            sp->cfg[k] = s->sp_rot[k];
            sp->rot[k][0] = c2 | (s2 & 0xFFFF);
            sp->rot[k][1] = c2 | (-s2 & 0xFFFF);
            sp->p[k] = 0;
        }
    sp->gmax = s->gmax;
    sp->boff = sp->boff == offsetof(zbsp_t, bank[0]) ? offsetof(zbsp_t, bank[1]) : offsetof(zbsp_t, bank[0]);
    s->sp_ok = s->sp_ok && ((idx - s->sp_idx) & mask) == ZB_BLK ? 2 : 1;
    s->sp_idx = idx;
    if (lite) {
        zb_spur_lite(sp, ring, mask, idx);
        return 0;
    }
    return zb_spur(sp, ring, mask, idx);
}

/* the tones of the samples from ring index idx on into s->fbuf; returns how many (up to the end of the block) */
static uint32_t spur_tones(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t idx)
{
    uint32_t o = (idx - s->sp_idx) & mask, bo = s->sp.boff;
    if (s->sp_ok == 2 && ((o + ZB_BLK) & mask) < ZB_BLK) {      /* the block in front of the last one */
        o = (o + ZB_BLK) & mask;
        bo = bo == offsetof(zbsp_t, bank[0]) ? offsetof(zbsp_t, bank[1]) : offsetof(zbsp_t, bank[0]);
    } else if (!s->sp_ok || o >= ZB_BLK) {                      /* not looked at yet (detector off) */
        spur_block(s, ring, mask, idx, 1);
        o = 0;
        bo = s->sp.boff;
    }
    zb_spint((const uint32_t *)((const uint8_t *)&s->sp + bo), s->fbuf);
    if (o)                                                      /* (a call that does not start on a block) */
        for (uint32_t i = o; i < ZB_BLK; i++)
            s->fbuf[i - o] = s->fbuf[i];
    return ZB_BLK - o;
}

static void process_fast(zb_t *s, uint32_t P, const uint32_t *ring, uint32_t mask, uint32_t idx, uint32_t n)
{
    s->nsamp += n;
    s->nproc += n;
    while (n) {
        if (s->state == ZB_DECODE && (s->use & ZB_USE_RAWDEC))      /* the frame is zb_fdec's */
            break;
        uint32_t i0 = idx & mask, run = mask + 1 - i0, done = 0;    /* up to the wrap of the ring */
        const uint32_t *raw = ring + i0, *p = raw;
        if (run > n)
            run = n;
#ifndef ZB_NO_FILT
        const uint32_t fl = s->use & ZB_USE_FILT, spn = s->sp_rot[0] | s->sp_rot[1];
        if (fl | spn) {
            /* The filtered / cancelled copy is for weak signals only: at a gain index below 13 the raw samples go
             * to the kernels at no extra cost. The filter delays by one sample, so a change of mode moves the
             * timing phase by one sample (two half-samples) the other way and the chip grid stays where it is. */
            if (run > ZB_FBUF)
                run = ZB_FBUF;
            uint32_t hi = ((raw[0] & 15) >= 13) + ((raw[run - 1] & 15) >= 13);
            uint32_t want = s->fmode ? hi != 0 : hi == 2;
            if (want != s->fmode) {
                s->fmode = want;
                if (fl)
                    s->ph = want ? (s->ph >= 2 ? s->ph - 2 : s->ph + P - 2) : (s->ph + 2 >= P ? s->ph + 2 - P : s->ph + 2);
            }
            if (want) {
                if (spn) {                          /* a copy without the spurs, filtered or not */
                    uint32_t m = spur_tones(s, ring, mask, idx);
                    if (run > m)
                        run = m;
                    if (fl)
                        zb_filtc(s->fst, raw, run, s->fbuf);
                    else
                        zb_canc(raw, run, s->fbuf);
                } else
                    zb_filt(s->fst, raw, run, s->fbuf);
                p = s->fbuf;
            }
        }
#endif
        do {
            uint32_t c, m = run - done;
            if (P == 4)
#ifdef ZB_SLOWDEC
                c = s->state == ZB_DECODE ? slow(s, 4, p + done, raw + done, m, n - done)
#else
                c = s->state == ZB_DECODE ? decode4(s, p + done, raw + done, m)
#endif
                                          : search4(s, p + done, raw + done, m, n - done);
            else
#ifdef ZB_FAST5
#ifdef ZB_SLOWDEC
                c = s->state == ZB_DECODE ? slow(s, 5, p + done, raw + done, m, n - done)
#else
                c = s->state == ZB_DECODE ? decode5(s, p + done, raw + done, m)
#endif
                                          : search5(s, p + done, raw + done, m, n - done);
#else
                c = slow(s, 5, p + done, raw + done, m > 64 ? 64 : m, n - done);
#endif
            done += c;
        } while (done < run && p != raw);           /* (unfiltered: go round the outer loop, as before) */
        idx += done;
        n -= done;
    }
}

/* the fast decoder measures its timing on every ZB_FD_TKN-th symbol (a power of 2) and may step one raw sample
 * (0.1 chip) per ZB_FD_WIN measured symbols when a neighbour has ZB_FD_MIN fewer chip errors */

#ifdef ZB_SOFTDEC
#define zb_fdec zb_fdec_hard
static __attribute__((unused))
#endif
uint32_t zb_fdec(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t raw0, uint32_t limit)
{
    zb5k_t *k = &s->k[0];
    const uint32_t st = s->use & ZB_USE_PAIRS ? 2 : 1;      /* ring words per sample */
    while (s->state == ZB_DECODE) {
        uint32_t pos = zb_fd_pos(s), tmp[8];
        if ((int32_t)(limit - pos) < 4)
            break;
        uint32_t n = (limit - pos - 4) / 10 + 1, i0 = (raw0 + st * pos) & mask, room = mask + 1 - i0;
        const uint32_t *p = ring + i0, span = 3 * st + 1;   /* words from the first to the last one of a chip */
        if (room < span) {                          /* they wrap: one chip from a copy */
            for (uint32_t i = 0; i < span; i++)
                tmp[i] = ring[(i0 + i) & mask];
            p = tmp;
            n = 1;
        } else if (n > (room - span) / (10 * st) + 1)
            n = (room - span) / (10 * st) + 1;
        const uint32_t track = (s->nsym & (ZB_FD_TKN - 1)) == 0;
        uint32_t r = zb_fd(k, p, n, track | (st & 2)), c = r & 0x7FFFFFFFu;
        zb_fd_pos(s) = pos + 10 * c;
        if (r >> 31) {
            frame_symbol(s, k, ring[(raw0 + st * (zb_fd_pos(s) - 10)) & mask], k->b[1], k->b[2], track ? 0 : 2);
            if (s->state == ZB_DECODE && s->nsym == 2)     /* PHR: the last chip boundary of the frame */
                zb_fd_end(s) = zb_fd_pos(s) - 8 + (s->total_sym - 2) * 320;
        }
    }
    return s->state;
}

#ifdef ZB_SOFTDEC
#undef zb_fdec
#include "zbsoft.c"
#endif

void zb_process(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t idx, uint32_t n)
{
    uint32_t P = fastp(s);
    if (P)
        process_fast(s, P, ring, mask, idx, n);
#ifndef ZB_NO_GENERIC
    else
        process_generic(s, ring, mask, idx, n);
#else
    else
        s->nsamp += n;                              /* this build knows the fast configurations only */
#endif
}

/* 1 if some searched timing phase currently sees a pattern that repeats every 32 chips over its last 64 chips,
 * as the 802.15.4 preamble does (and BLE / Wi-Fi / noise do not) */
static uint32_t periodic(const zb_t *s)
{
    uint32_t P = fastp(s);
    if (P) {
        const zb5k_t *k = &s->k[s->sel];
        for (uint32_t i = 0; i < P - 2; i++)
            if (pc32(k->w[i][0] ^ k->w[i][1]) <= s->qerr)
                return 1;
        return 0;
    }
#ifndef ZB_NO_GENERIC
    for (uint32_t p = 0; p < s->P; p++)
        if (((s->use >> p) & 1) && pc32(s->w[p][0] ^ s->w[p][1]) <= s->qerr)
            return 1;
#endif
    return 0;
}

/* burst detector on one block: 8 probes, stride 8. Returns 1 if the block looks like a burst. */
/* the 8 probes of a block starting at p (no wrap): sum |I| + |Q| in bits 15..0 (the largest sum, 0x8000, fits),
 * sum of the gain indices in 23..16, number of indices <= gmax in 31..24 */
uint32_t zb_probe8(const uint32_t *p, uint32_t gmax);

static inline __attribute__((always_inline)) uint32_t probe(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t idx, uint32_t *amp_out,
                             uint32_t *tag_out)
{
    uint32_t amp = 0, low = 0, tags = 0;
#ifndef ZB_NO_FILT
    /* the detector sees the samples without the spurs - where the gain index is high. A block that starts at a low
     * one is a strong signal: the plain probe, and the canceller rests (it re-acquires in two or three blocks) */
    if ((s->sp_rot[0] | s->sp_rot[1] | s->wthr) && (ring[idx & mask] & 15) >= 13 && fastp(s)) {
        uint32_t r = spur_block(s, ring, mask, idx, 0);
        if (s->wthr && s->state != ZB_DECODE)
            zb_wcor(&s->sp, (const uint32_t *)((const uint8_t *)&s->sp + s->sp.boff) + 9, 2 * s->P | ZB_WLAG2(2 * s->P) << 8);
        amp = r & 0xFFFF;
        tags = (r >> 16) & 0xFF;
        low = r >> 24;
    } else
#endif
#ifdef __arm__
    if ((idx & mask) + ZB_BLK - 8 <= mask) {        /* no ring wrap inside the block: the kernel */
        uint32_t r = zb_probe8(ring + (idx & mask), s->gmax);
        amp = r & 0xFFFF;
        tags = (r >> 16) & 0xFF;
        low = r >> 24;
    } else
#endif
    for (uint32_t k = 0; k < ZB_BLK; k += 8) {
        uint32_t wd = ring[(idx + k) & mask];
        int32_t i = (int32_t)wd >> 20;
        int32_t q = (int32_t)(wd << 16) >> 20;
        amp += (uint32_t)(i < 0 ? -i : i) + (uint32_t)(q < 0 ? -q : q);
        low += (wd & 15) <= s->gmax;
        tags += wd & 15;
    }
    *amp_out = amp;
    *tag_out = tags;
    return low >= 4 || amp * 4 > s->floor * (4 + s->kthr);
}

#define ZB_WHOLD 4

void zb_run(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t idx, uint32_t n)
{
    if (!s->gate) {
        zb_process(s, ring, mask, idx, n);
        return;
    }
    while (n >= ZB_BLK) {
        uint32_t amp, tags;
        if (s->state == ZB_DECODE && (s->use & ZB_USE_RAWDEC)) {    /* the frame is zb_fdec's: the rest is skipped */
            s->nsamp += n;
            return;
        }
#ifndef ZB_NO_FILT
        /* a weak frame is being decoded with the canceller: the detector has nothing to decide until it ends.
         * Only the tones of the block are made (when it is demodulated, spur_tones) - no probe, no statistics. */
        if (s->g_on && s->state == ZB_DECODE && s->fmode && (s->sp_rot[0] | s->sp_rot[1])) {
            zb_process(s, ring, mask, idx, ZB_BLK);
            if (s->state == ZB_DECODE) {
                s->g_to = (int32_t)(s->tmo * s->P >> 1);
                s->g_qual = 1;
            }
            idx += ZB_BLK;
            n -= ZB_BLK;
            continue;
        }
#endif
        uint32_t act = probe(s, ring, mask, idx, &amp, &tags);
        if (!s->floor)
            s->floor = amp, act = 0;
#ifndef ZB_NO_FILT
        if (s->wthr) {
            /* weak-signal detector, gain index 13..15 only: |P| (max + min / 2) against the energy. Once it has
             * fired it keeps the gate open for ZB_WHOLD blocks: the SFD is not periodic. */
            uint32_t a = (uint32_t)(s->sp.pre < 0 ? -s->sp.pre : s->sp.pre), b = (uint32_t)(s->sp.pim < 0 ? -s->sp.pim : s->sp.pim);
            uint32_t qa = (uint32_t)(s->sp.qre < 0 ? -s->sp.qre : s->sp.qre), qb = (uint32_t)(s->sp.qim < 0 ? -s->sp.qim : s->sp.qim);
            a = a > b ? a + (b >> 1) : b + (a >> 1);
            qa = qa > qb ? qa + (qb >> 1) : qb + (qa >> 1);
            if (tags >= 13 * 8 && a > ((uint32_t)s->sp.en >> 8) * s->wthr && ZB_WGUARD * qa < ZB_WGD * a)
                s->g_whold = ZB_WHOLD;
            else if (s->g_whold)
                s->g_whold--;
            if (s->g_whold)
                act = 1;
        }
#endif
        if (act) {
            if (++s->g_run > 400)               /* longer than any frame: the idle level has moved */
                s->floor = amp;
        } else {
            s->g_run = 0;
            s->floor += ((int32_t)(amp - s->floor)) >> 4;
            s->g_skip = 0;
        }
        /* a step of the AGC gain index or of the amplitude while a burst lasts means that something new has
         * started on top of it or right after it: search (again) with a fresh timeout */
        if (act) {
            int32_t dt = (int32_t)(tags - s->g_rtag);
            /* amplitude: only a rise above 1.5 x the largest block of this burst counts. A noise-like burst
             * (Wi-Fi) crosses any +-50 % window around its previous block by itself every few blocks. */
            if (dt >= 16 || dt <= -16 || amp * 2 > s->g_ramp * 3) {
                s->g_ramp = amp;
                s->g_rtag = tags;
                s->g_skip = 0;
                if (s->g_on && s->state == ZB_SEARCH) {
                    s->g_to = (int32_t)(s->tmo * s->P >> 1);
                    s->g_age = 0;
                    s->g_qual = s->g_whold != 0;
                }
            } else if (amp > s->g_ramp)
                s->g_ramp = amp;
        } else
            s->g_ramp = 0;
        uint32_t prev = s->g_prev;
        s->g_prev = act;
        /* burst start = two active blocks in a row (single blocks are noise peaks): demodulate from the first */
        if (!s->g_on && act && prev && !s->g_skip) {
            s->g_on = 1;
            s->g_quiet = 0;
            s->g_to = (int32_t)(s->tmo * s->P >> 1);
            s->g_age = 0;
            s->g_qual = s->g_whold != 0;        /* a weak-signal trigger is its own periodicity test */
            s->nwdet += s->g_whold != 0;
            s->nburst++;
            to_search(s);
            ZB_PIQ0 s->k[s->sel].r[s->at] = 0, s->fst[0] = s->fst[1] = 0;
            if (!s->g_nopre) {
                s->nsamp -= ZB_BLK;
                zb_process(s, ring, mask, idx - ZB_BLK, ZB_BLK);
            }
        }
        if (s->g_on) {
            zb_process(s, ring, mask, idx, ZB_BLK);
            if (s->state == ZB_SEARCH) {
                s->g_to -= ZB_BLK;
                if (!act) {
                    if (++s->g_quiet >= 2)
                        s->g_on = 0;
                } else {
                    s->g_quiet = 0;
                    /* no preamble-like periodicity 60..115 us after the burst start: not ours, do not spend
                     * the whole sync timeout on it */
                    uint32_t age = (s->g_age += ZB_BLK);
                    if (s->qmax && age * 2 >= s->qmin * s->P && !s->g_qual) {
                        if (periodic(s))
                            s->g_qual = 1;
                        else if (age * 2 >= s->qmax * s->P)
                            s->g_to = 0, s->nquick++;
                    }
                    if (s->g_to <= 0) {         /* not ours: skip to the end of this burst */
                        s->g_on = 0;
                        s->g_skip = 1;
                        s->ntmo++;
                    }
                }
            } else {
                s->g_to = (int32_t)(s->tmo * s->P >> 1);
                s->g_qual = 1;
            }
        } else {
            s->nsamp += ZB_BLK;
        }
        idx += ZB_BLK;
        n -= ZB_BLK;
    }
    if (n)
        zb_process(s, ring, mask, idx, n);
}

#ifndef ZB_NO_SCAN
/* detector only: consumes up to nblk blocks, stops in front of the first block that looks like a burst.
 * Returns the number of quiet blocks consumed (== nblk if no burst was found). */
uint32_t zb_scan(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t idx, uint32_t nblk)
{
    for (uint32_t b = 0; b < nblk; b++, idx += ZB_BLK) {
        uint32_t amp, tags;
        uint32_t act = probe(s, ring, mask, idx, &amp, &tags);
        if (!s->floor)
            s->floor = amp, act = 0;
        if (act)
            return b;
        s->floor += ((int32_t)(amp - s->floor)) >> 4;
    }
    return nblk;
}
#endif

/* n samples were not seen: restart sync search and the gate, keep the sample count right */
void zb_gap(zb_t *s, uint32_t n)
{
    to_search(s);
    ZB_PIQ0 s->k[s->sel].r[s->at] = 0, s->fst[0] = s->fst[1] = 0;
    s->g_on = s->g_skip = s->g_quiet = s->g_prev = 0;
    s->sp.p[0] = s->sp.p[1] = s->sp_ok = s->g_whold = 0;    /* the phase of the spurs is lost */
    s->sp.pre = s->sp.pim = s->sp.qre = s->sp.qim = 0;
    s->nsamp += n;
}

/* fresh demodulator and gate state for a new capture; keeps configuration, output and the idle level */
void zb_arm(zb_t *s)
{
    to_search(s);
    ZB_PIQ0 s->k[s->sel].r[s->at] = 0, s->fst[0] = s->fst[1] = 0;
#ifndef ZB_NO_GENERIC
    s->acc = 0;
#endif
    s->ph = 0;
    for (uint32_t i = 0; i < 5; i++)                /* (the original leaves last[] stale here: its first chip per
                                                       phase after zb_arm is arbitrary) */
        s->k[s->sel].r[i] = 0;
    s->k[s->sel].e = 0;
    s->at = 0;
    s->nsamp = 0;
    s->g_on = s->g_skip = s->g_quiet = s->g_run = s->g_prev = 0;
    s->g_nopre = 0;
    s->sp.p[0] = s->sp.p[1] = s->sp_ok = s->g_whold = 0;
    s->sp.pre = s->sp.pim = s->sp.qre = s->sp.qim = 0;
}
