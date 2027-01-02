/* IEEE 802.15.4 O-QPSK (2.4 GHz) streaming demodulator for AIC8800D80 debug-dump words.
 * Integer only, no division, no library calls, resumable: feed any number of ring words per call.
 * Word: I = bits[31:20], Q = bits[15:4] (12-bit two's complement), bits[3:0] = AGC gain index.
 * Method = tools/zbrx_dec.py without atan2: discriminator I[n-1]*Q[n] - Q[n-1]*I[n], integrate-and-dump per chip
 * on a half-sample grid (P half-samples per chip, P = sample rate in Msps: 5 / 10 / 20), one timing phase per
 * half-sample, 95-chip sync search (last preamble symbol + SFD) on every phase, then 31-chip symbol decisions. */
#ifndef ZBDEMOD_H
#define ZBDEMOD_H
#include <stdint.h>

#define ZB_MAXP 20

enum { ZB_SEARCH = 0, ZB_CAND = 1, ZB_DECODE = 2 };

/* `use` bit 31, fast path only, builds with -DZB_LAZY only (the host build has it): lazy sync search. Inside a burst of the gate the 95-chip correlator runs only
 * after the last 64 chips of a searched phase have looked periodic (as the preamble does) at the end of a chunk,
 * or after the gate has set g_qual. NOT equivalent to the full search: a frame whose first ~190 chips were not
 * seen (late burst detection, weak signal) is lost. */
#define ZB_USE_LAZY 0x80000000u
/* `use` bit 30, fast path only: pre-filter y[n] = (x[n] + 2 x[n-1] + x[n-2]) / 4 on I and Q in front of the
 * discriminator (weak signals; also removes the spur near +1.96 MHz). Off: nothing changes. */
#define ZB_USE_FILT 0x40000000u
#define ZB_FBUF 64          /* samples filtered at a time */
/* 20 Msps reception (RCP): the search runs on a 5 Msps copy made by zb_fe(), the frame is decoded from the raw
 * 20 Msps words by zb_fdec().
 * `use` bit 29: after a sync zb_run / zb_process do NOT decode; they leave state = ZB_DECODE for zb_fdec.
 * `use` bit 28: the 5 Msps copy is the 4-sample mean (its samples sit 1.5 raw samples later than a plain pick). */
#define ZB_USE_RAWDEC 0x20000000u
#define ZB_USE_FESUM 0x10000000u
/* `use` bit 27: the ring holds every 20 Msps sample twice (engine at 40 Mwords/s): zb_fdec reads the word of raw
 * offset o at ring[(raw0 + 2 o) & mask]. Offsets, zb_fd_pos, zb_fd_end and `limit` stay in 20 Msps samples.
 * zb_fe has no zb_t: it takes the same switch as bit 1 of its `sum` argument (ZB_FE_PAIRS) and then consumes 8 n
 * contiguous ring words. */
#define ZB_USE_PAIRS 0x08000000u
#define ZB_FE_PAIRS 2
/* `use` bit 26: the 5 Msps copy is the 4-sample mean put through [1 2 2 2 1] / 8 (zb_fe, `sum` bit 2, ZB_FE_MF):
 * about the half-sine matched to the chip pulse, +3 dB for the sync search over the plain mean on recorded air.
 * Its output m is centred on mean m - 2, i.e. 8 raw samples earlier than the mean alone. */
#define ZB_USE_FEMF 0x04000000u
#define ZB_FE_MF 4

/* state of the fast-path kernels (zbfast.S; offsets are fixed) */
typedef struct {
    uint32_t r[5];          /* +0  raw image of the register pool: previous word, discriminator history */
    uint32_t b[3];          /* +20 search: new chips per phase; decode: b[0] = symbol shift register with a marker,
                               b[1], b[2] = chips of the neighbouring timing phases */
    int32_t e;              /* +32 P = 5: QADD(d1, d2) */
    uint32_t w[3][3];       /* +36 95-chip sync shift registers of the searched phases (0, 2[, 4]) */
} zb5k_t;

/* state of the spur canceller and of the weak-signal detector (zb_spur, zb_wcor in zbfast.S; offsets are fixed) */
typedef struct {
    uint32_t p[2];          /* +0  the tone estimates, twice the sample scale, I in the high halfword */
    uint32_t rot[2][2];     /* +8  per tone, rotation over 16 samples: (cos, sin) and (cos, -sin) packed */
    uint32_t gmax;          /* +24 copy of zb_t.gmax (for the count the burst detector wants) */
    uint32_t boff;          /* +28 offset of the bank zb_spur writes from the start of this structure */
    int32_t pre, pim, en;   /* +32 weak-signal detector: leaky sums of e[j] conj(e[j - lag]) and of |e[j]|^2 */
    uint32_t old[10];       /* +44 the last 10 cancelled probes of the blocks before */
    struct {                /* +84, +152: the block looked at last and the one in front of it */
        uint32_t t[9];      /* the sum of the tones at the samples 0, 8, .., 64 of the block */
        uint32_t e[8];      /* the 8 probes with the tones taken out */
    } bank[2];
    uint32_t cfg[2];        /* +220 the sp_rot[] the rotations were made from */
    int32_t qre, qim;       /* +228 weak-signal detector, guard: the same sum at a lag that is NOT a symbol */
} zbsp_t;

#ifdef ZB_SOFTDEC
/* state of the soft-decision decoder (zbsoft.c). It lives in zb_t.fbuf, which only the search uses: zb_t must not grow,
 * the output buffer begins right behind it. zb_t.tk_pend = 1 while it is valid. */
typedef struct {
    uint32_t lo;            /* raw offset of the oldest readable word, set by the caller through zb_fd_lo */
    uint32_t pos;           /* raw offset of the first sample of the next symbol (start of its first pulse) */
    uint32_t back, cn;      /* carrier offset: symbols used from before the PHR, symbols done */
    int32_t w;              /* carrier offset as a turn per symbol, 65536 = one turn */
    uint32_t ref;           /* the carrier phase is known */
    uint32_t nc;            /* carrier offset: symbols wanted */
    union {
        struct {            /* while the carrier offset is measured: per trial offset */
            uint32_t sum[13], last[13];
            int32_t cr[13], ci[13];
        } o;
        struct {            /* after that */
            uint32_t ph;    /* carrier phase at the first chip of the next symbol, 2^32 = one turn */
            uint32_t q;     /* the last quality */
            int32_t tau;    /* timing error left after the last step, 1/256 sample */
            uint32_t have;  /* samples of the next symbol already copied out of the ring */
        } r;
    } u;
} zbs_t;
#endif

typedef struct {
    /* configuration, written by the host before a reset */
    uint32_t P;             /* half-samples per chip = sample rate in Msps (5, 10, 20) */
    uint32_t max_err;       /* sync threshold, chip errors out of 95 (reference: 14) */
    uint32_t out;           /* address of the output buffer */
    uint32_t out_cap;       /* its size, bytes */
    uint32_t gate;          /* 0: demodulate every sample; 1: only where the burst detector fires (zb_run) */
    uint32_t gmax;          /* burst if the AGC gain index is <= gmax in at least half of the probes (12) */
    uint32_t kthr;          /* burst if the block amplitude > floor * (4 + kthr) / 4  (4 -> 2 x floor) */
    uint32_t use;           /* bit mask of the timing phases searched for sync (bit p = phase p); 0x15 for P = 5 */
    uint32_t qmin, qmax;    /* preamble periodicity test from / until this many chips after a burst start (120, 230;
                               qmax = 0: no test) */
    uint32_t qerr;          /* ... passes with at most this many differences between the last 32 chips and the 32
                               before them (9) */
    uint32_t tmo;           /* chips (0.5 us) of sync search after a burst start before giving up (640) */
    uint32_t sp_rot[2];     /* spur canceller, fast path only: one word per tone, 0 = no tone. The rotation of the tone
                               over 8 samples, Q15: (cos << 16) | (sin & 0xFFFF) of 2 pi * 8 * f / fs, f = tone
                               frequency relative to the tuned one (cos = 32767 * cos(..), rounded) */
    uint32_t wthr;          /* weak-signal (preamble periodicity) detector, fast path only: fires when
                               |sum e[j] conj(e[j - T])| * 256 > wthr * sum |e[j]|^2 over the cancelled probes of
                               the last ~4 blocks, T = one symbol; 0 = off, 115 = 0.45 */
    /* results */
    uint32_t out_len;       /* bytes used in the output buffer */
    uint32_t nframes;       /* records written */
    uint32_t nsync;         /* sync hits (incl. frames dropped for lack of space / bad PHR) */
    uint32_t nsamp;         /* samples consumed since reset */
    uint32_t nproc;         /* of them demodulated (the rest was skipped by the burst gate) */
    uint32_t nburst;        /* burst starts seen by the gate */
    uint32_t ntmo;          /* bursts given up without a sync */
    uint32_t floor;         /* tracked idle amplitude: sum of |I|+|Q| over the 8 probes of a block */
    /* gate state */
    uint32_t g_on, g_skip, g_quiet, g_run, g_prev;
    uint32_t g_ramp, g_rtag, g_age, g_qual;
    uint32_t nquick;        /* bursts dropped early by the preamble periodicity test (also counted in ntmo) */
    uint32_t g_nopre;       /* set by the caller: the block in front of this call must not be read */
    uint32_t cap_pos;       /* set by the caller: ring index of the first word of this capture (goes to records) */
    int32_t g_to;
    /* demodulator state */
    uint32_t state, ph, cand_left;
#ifndef ZB_NO_GENERIC
    uint32_t acc;
    int32_t pi, pq;
    uint32_t chip, sw;
#endif
    uint32_t best_err, best_p, hit_first, hit_last, best_samp;
    uint32_t dp, nsym, total_sym, chip_err, rec, tag, lownib;
#ifndef ZB_NO_GENERIC
    uint32_t last[ZB_MAXP];
    uint32_t w[ZB_MAXP][3];
#endif
    /* fast path (P = 4 / use = 0x5 and P = 5 / use = 0x15); pi, pq, acc, chip, sw, last[], w[] are not used then */
    zb5k_t k[2];            /* the kernels read one copy and write the other: an uncommitted chunk costs nothing */
    uint32_t sel;           /* the current copy */
    uint32_t at;            /* pool position of k[sel].r[] */
    uint32_t nz;            /* samples searched since the sync registers were cleared */
    uint32_t lock;          /* lazy search: preamble periodicity seen since then, the correlator runs */
    uint32_t fst[2];        /* pre-filter: previous word and previous half-sum */
#ifndef ZB_NO_FILT
    uint32_t fbuf[ZB_FBUF]; /* filtered copy of the samples being demodulated */
#endif
    zbsp_t sp;              /* spur canceller, weak-signal detector */
    uint32_t sp_idx;        /* ring index of that last block */
    uint32_t sp_ok;         /* 0: no block yet, 1: one bank valid, 2: both */
    uint32_t fmode;         /* 1: the demodulator is on the filtered / cancelled copy (gain index >= 13) */
    uint32_t g_whold;       /* blocks for which the weak-signal detector still holds the gate open */
    uint32_t nwdet;         /* bursts started by the weak-signal detector (since reset) */
    /* symbol timing tracking and decode abort (fast path) */
    uint32_t sym_e, sym_i;  /* chip errors and index of the last symbol decision */
    uint32_t tk_n;          /* symbols in the current comparison window */
    int32_t tk_e, tk_l;     /* chip errors of the early / late neighbour minus those of dp, summed over the window */
    uint32_t tk_skip, tk_pend;
    uint32_t bad;           /* decode abort counter: +2 per symbol far from every template, -1 otherwise */
    uint32_t nstep;         /* timing steps made (since reset) */
    uint32_t nabort;        /* decodes given up (see ZB_AB_LIM) */
#ifdef ZB_SOFT              /* experiment, host only: soft-decision symbol decode through the slow path */
    int64_t sv[40];
    uint32_t sv_k, sv_force;
#endif
} zb_t;

/* output record, 4-byte aligned: */
typedef struct {
    uint8_t len;            /* PHR length (PSDU octets incl. FCS) */
    uint8_t flags;          /* bit0 FCS ok, bit1 complete */
    uint8_t sfd_err;        /* chip errors in the 95-chip sync */
    uint8_t phase;          /* timing phase 0..P-1 | gain index << 5 ... see below */
    uint16_t chip_err;      /* chip errors summed over all symbols */
    uint8_t gain;           /* AGC gain index at sync */
    uint8_t cap;            /* ring index of the first word of the capture / 128 (listen mode) */
    uint32_t samp;          /* sample index (since reset / since the capture start) of the end of the sync pattern */
    uint8_t psdu[];         /* len octets, padded to 4 */
} zb_rec_t;

void zb_reset(zb_t *s);
void zb_process(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t idx, uint32_t n);
/* burst-gated variant, n is consumed in blocks of ZB_BLK words (a tail shorter than a block is demodulated) */
#define ZB_BLK 64
void zb_run(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t idx, uint32_t n);
uint32_t zb_scan(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t idx, uint32_t nblk);
void zb_arm(zb_t *s);
void zb_gap(zb_t *s, uint32_t n);

/* ---- 20 Msps path. Raw offsets count 20 Msps samples from the one that became decimated sample 0 after the
 * last zb_arm() (decimated sample m = raw 4 m .. 4 m + 3); the caller keeps them consistent with nsamp. ----
 * zb_fe:   n decimated words from 4 n contiguous raw words; sum bit 0 = 0: every 4th word, 1: mean of 4 (gain
 *          index of the first kept in both cases); sum bit 1 (ZB_FE_PAIRS): 8 n words, every sample twice;
 *          sum bit 2 (ZB_FE_MF, with bits 0 and 1; n a multiple of 4): the means through [1 2 2 2 1] / 8, `h` = the last 4 means (kept by
 *          the caller between calls; stale after a gap, which only spoils the first 4 outputs).
 * NOTE: zb_gap(s, n) must be given the number of DECIMATED samples skipped - zb_fd_pos is computed from nsamp.
 * zb_fdec: after zb_run left state == ZB_DECODE: decode from the raw ring (word of raw offset o is
 *          ring[(raw0 + o) & mask]) as far as the words below raw offset `limit` allow; returns the state -
 *          ZB_DECODE: call again with more words; anything else: the frame is over (record written if it was
 *          complete; call zb_gap() / zb_arm() before the next zb_run).
 * zb_fd_pos(s): raw offset of the first word the decoder needs next.
 * zb_fd_end(s): raw offset at which the frame ends (last chip boundary); valid once s->nsym >= 2 (PHR decoded). */
void zb_fe(uint32_t *dst, const uint32_t *src, uint32_t n, uint32_t sum, uint32_t *h);
uint32_t zb_fdec(zb_t *s, const uint32_t *ring, uint32_t mask, uint32_t raw0, uint32_t limit);
#define zb_fd_pos(s) ((s)->cand_left)       /* (fields of the sync search, free while a frame is decoded) */
#define zb_fd_end(s) ((s)->hit_first)
#ifdef ZB_SOFTDEC
void zb_fdec_start(zb_t *s, uint32_t pos, int32_t w, uint32_t ref, uint32_t gain);   /* instead of a sync from zb_run */
/* samples as sums of 5 in a ring of their own (zbsoft.c). Sum n = the raw samples 5 n .. 5 n + 4 of the recorder run, at
 * buf[n & mask]; the first ZB_SUMS_TAIL words are repeated behind the end, so that a symbol never wraps */
#define ZB_SUMS_TAIL 66
typedef struct {
    uint32_t *buf, mask, next, acc;     /* mask + 1 + ZB_SUMS_TAIL words; next raw sample; the sum under way */
} zb_sums_t;
uint32_t zb_sums_fill(zb_sums_t *f, const uint32_t *ring, uint32_t mask, uint32_t st, uint32_t lo, uint32_t lim, uint32_t room);
#define zb_sums_at(s) ((zb_fd_pos(s) + 2) / 5)
uint32_t zb_fdec_sums(zb_t *s, const uint32_t *buf, uint32_t mask);
#define zb_fd_lo(s) (((zbs_t *)(void *)(s)->fbuf)->lo)  /* set it before zb_fdec, while state == ZB_DECODE */
#endif
#endif
