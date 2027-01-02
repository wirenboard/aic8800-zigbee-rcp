/* 802.15.4 on the Wi-Fi radio of the AIC8800D80: transmitter and MAC loop. See docs/how-it-works.md. */
#include <stdint.h>
#include "rcp.h"
#ifdef DET2
#include "det.c"                /* the preamble detector of the big layout (one translation unit) */
#endif

#define REG(a) (*(volatile uint32_t *)(a))
#define TICKS REG(0x4032011Cu)
#define NCO 0x4034206Cu
#define RFCTL REG(0x40344088u)
#define R2C REG(0x4034202Cu)

/* chips of the 16 symbols, chip k in bit k */
static const uint32_t chips[16] = {
    0x744ac39bu, 0x44ac39b7u, 0x4ac39b74u, 0xac39b744u, 0xc39b744au, 0x39b744acu, 0x9b744ac3u, 0xb744ac39u,
    0xdee06931u, 0xee06931du, 0xe06931deu, 0x06931deeu, 0x6931dee0u, 0x931dee06u, 0x31dee069u, 0x1dee0693u,
};

static uint32_t crc16(const uint8_t *d, uint32_t n)
{
    uint32_t crc = 0;
    while (n--) {
        crc ^= *d++;
        for (int i = 0; i < 8; i++)
            crc = (crc >> 1) ^ ((crc & 1) ? 0x8408u : 0);
    }
    return crc;
}

/* frequency sign per chip interval: bit k = c[k] ^ c[k-1] ^ (k & 1)  (tools/zbmsk.py, msk_bits) */
static uint32_t *sym(uint32_t *w, uint32_t *prev, uint32_t s)
{
    uint32_t c = chips[s & 15];
    *w++ = (c ^ (c << 1 | *prev)) ^ 0xAAAAAAAAu;
    *prev = c >> 31;
    return w;
}

static uint32_t *octet(uint32_t *w, uint32_t *prev, uint32_t b)
{
    w = sym(w, prev, b);
    return sym(w, prev, b >> 4);
}

/* PPDU of a PSDU without FCS (the FCS is appended) as symbol words; returns the number of symbols */
uint32_t zb_txbuild(uint32_t *w, const uint8_t *psdu, uint32_t n)
{
    uint32_t *w0 = w, prev = 0, crc = crc16(psdu, n);
    for (int i = 0; i < 4; i++)
        w = octet(w, &prev, 0);
    w = octet(w, &prev, 0xA7);
    w = octet(w, &prev, n + 2);
    for (uint32_t i = 0; i < n; i++)
        w = octet(w, &prev, psdu[i]);
    w = octet(w, &prev, crc);
    w = octet(w, &prev, crc >> 8);
    *w = 0;                                             /* the kernel reads one word past the end */
    return (uint32_t)(w - w0);
}

uint32_t zb_tx_agc_hold;                    /* set from rcp_t.flags bit 26 */
uint32_t zb_tx_amp = 0xFFF;                 /* NCO amplitude (12 bits, DAC output linear in it up to 0xFFF): rcp_t.tx_flags
                                             * bits 1..4 = a != 0 -> (a << 8) | 0xFF (3 = 0x3FF, 15 = 0xFFF default; rcpd --txamp). EFR32 next to the
                                             * stick: 3 -> 15 = +13..14 dB at 0x81 / 0x85; the PA tops out near 0x8b..0x8d with 0xFFF */
uint32_t zb_tx_rf8 = 0xCD;                  /* low byte of 0x40344088 while transmitting, as the RF test tone sets it: bits 0..5
                                             * TX gain table index, 6 on, 7 gain override (without it the index does nothing).
                                             * EFR32 next to the stick: 0x41 (old) -23 dBm, 0x80..0x8d -22..+7 in ~2 dB steps,
                                             * 0x8b +2 dBm, 0x8e and 0x8f broken (nothing received even at NCO amplitude 0x1FF). These are
                                             * --txrf values: the register byte is index | 0x40 | 0x80, so --txrf 0x8d = 0xCD here.
                                             * Without bit 6 (0x8d as such) the level is ~19 dB lower. rcp_t.tx_flags bit 31: bits 24..29 index,
                                             * bit 30 override (rcpd.py --txrf) */

/* switch the radio from receive to transmit, send, switch back. settle = ticks to wait after the TX chain bits
 * are set (the stock firmware waits 3 x 200 ms; the real need is measured with this parameter).
 * Returns timer ticks: [0] TX chain on, [1] first chip, [2] last chip, [3] back in receive state */
void zb_txframe(const uint32_t *w, uint32_t nsym, uint32_t delay, uint32_t settle, uint32_t dev, uint32_t *t)
{
    const uint32_t ramp = dev >> 16;                    /* ticks per ramp step, 0 = no ramp */
    dev &= 0xFFFF;
    const uint32_t rf0 = RFCTL, r2c0 = R2C, nco0 = REG(NCO), clk0 = REG(0x40500010u);
    /* hold the receiver's AGC state machine while we transmit (RWNXAGCCNTL, agcfsmreset): it reacts to our own
     * signal and to whatever else is on air, and steps the front end under the transmission */
    const uint32_t agc0 = REG(0x4033B390u);
    if (zb_tx_agc_hold)
        REG(0x4033B390u) = agc0 | 0x1000u;
    REG(0x40500010u) = clk0 | 4;                        /* core at 160 MHz while transmitting */
    uint32_t par[4];
    par[0] = NCO;
    par[1] = 1u << 28 | (dev & 0x3FFF) << 12 | zb_tx_amp;
    par[2] = 1u << 28 | ((0u - dev) & 0x3FFF) << 12 | zb_tx_amp;
    par[3] = 1u << 28;                                  /* carrier off (amplitude 0) while the chain goes down */
    REG(NCO) = par[3];
    R2C = r2c0 | 0x10000;
    RFCTL = (rf0 & ~0xFFu) | 0x700000 | zb_tx_rf8;
    t[0] = TICKS;
    while (TICKS - t[0] < settle)
        ;
    for (uint32_t i = 1; i <= 8; i++) {                 /* 4 us amplitude ramp on the unmodulated carrier */
        uint32_t s0 = TICKS;
        REG(NCO) = 1u << 28 | (zb_tx_amp * i / 8);
        while (TICKS - s0 < ramp)
            ;
    }
    t[1] = TICKS;
    zb_txchips(w, nsym * 32, delay, par);
    t[2] = TICKS;
    for (uint32_t i = 8; i-- > 0;) {
        uint32_t s0 = TICKS;
        REG(NCO) = 1u << 28 | (zb_tx_amp * i / 8);
        while (TICKS - s0 < ramp)
            ;
    }
    REG(NCO) = nco0 & ~(1u << 28);
    RFCTL = rf0;
    R2C = r2c0;
    REG(0x40500010u) = clk0;
    if (zb_tx_agc_hold)
        REG(0x4033B390u) = agc0;
    t[3] = TICKS;
}

/* ================================= MAC loop =================================
 * The dump engine writes 20 Msps (control 0x21 | ownership): a bank lasts 0.82 ms, so the reader is never more than
 * about a millisecond behind the air. The burst detector and the sync search run on a 5 Msps copy (zb_fe); once a
 * sync is found the frame is decoded from the raw words (zb_fdec, about 3 x real time). When the timer says the
 * frame has ended the engine is stopped, which makes the rest of the ring readable at once; the tail is decoded,
 * the frame is filtered by address, and the ACK goes out 192 us after the end of the frame.
 * Transmission of host frames: optional CSMA-CA, then the frame; with the ACK-request bit the loop waits for the
 * ACK and retries. Everything the host needs is left in the output buffer (records) and in rcp_t. */
#include "stub.h"
#ifdef ZB_ACQ
#include "zbacq.h"
#include "core2.h"
#endif

#define DCTL REG(0x40342004u)
#define DPTR REG(0x40342228u)
#define RING ((const uint32_t *)0x100000u)
#define NW 32768u
#define BANK 16384u
#define TPW 3u                              /* timer ticks per raw word (60 MHz timer, 20 Msps) */
#define POFF 643u                           /* dump pointer = ticks / TPW + POFF (measured, +-0.5) */
#define GUARD 2000u                         /* raw words around a bank boundary with both banks owned (100 us) */
#define US(x) ((x) * 60u)                   /* microseconds to ticks */
#define ST_DONE 0x80000000u
/* unslotted CSMA-CA (IEEE 802.15.4-2006 7.5.1.4): random 0 .. 2^BE - 1 unit backoff periods of 320 us; BE starts at
 * macMinBE = 3 and grows by one per busy channel up to macMaxBE = 5. nb = busy assessments so far */
#define BACKOFF(nb) (US(320) * ((TICKS >> 3) & ((1u << ((nb) < 2 ? 3 + (nb) : 5)) - 1)))
/* event log for debugging (rcp_t.flags bit 7): 1536 entries {timer, code << 24 | data} at 0x19B000, index in
 * 0x19AFFC. Codes: 1 aligned capture starts, 3 no sync in it, 4 burst-end stop, 5 frame decoded (sequence |
 * aligned << 8 | length << 16), 6 ACK sent, 7 transmission (sequence | status << 8 after it), 9 call enters
 * (1 = resumed), 10 call returns (1 = engine left running), 11 engine started unaligned, 16 sync found by zb_acq (quality |
 * carrier offset << 12), 17 the spare core has stopped */
#define EVN 1536u
#define EVFRZ (*(volatile uint32_t *)0x19AFF4u)     /* debug (flags bit 28): 0xFFFFFFFF = the log is frozen */
static __attribute__((noinline)) void ev_put(uint32_t w)
{
    uint32_t *ei_ = (uint32_t *)0x19AFFCu, *ep_ = (uint32_t *)0x19B000u + 2 * (*ei_ % EVN);
    if (EVFRZ == 0xFFFFFFFFu)
        return;
    ep_[0] = TICKS; ep_[1] = w; (*ei_)++;
}
#define EV(code, data) do { if (r->flags & 128) ev_put((uint32_t)(code) << 24 | ((data) & 0xFFFFFF)); } while (0)
/* rcp_t.flags bits 8..15: margin added to the 192 us ACK turnaround, units of 4 us */
/* the matched filter of zb_fe exists only where the code has room for it. ZB_USE_FEMF moves the hand-over to the decoder
 * by the delay of that filter: set without it, no frame could be decoded (0.8 chip off) */
#ifdef ZB_HAS_MF
#define FE_MF ZB_FE_MF
#else
#define FE_MF 0
#endif
#define PTHR ((r->flags >> 29) * 8 + 32)      /* flags bits 29..31: detector threshold, 32 + 8 n of 128 */          /* flags bits 29..31: periodicity threshold / 16 (0 = no test) */
#define LIVE REG(0x40342238u)                /* the receive path output right now; low 4 bits = AGC gain index */

/* a burst is on air right now: the gain index is pulled down and the samples have some size (after a strong burst
 * the index stays at 11 for up to 0.3 ms with samples of a few LSB: that is not a burst) */
static uint32_t live_on(void)
{
    const uint32_t lv = LIVE;
    const int32_t li = (int32_t)lv >> 20, lq = (int32_t)(lv << 16) >> 20;
    return (lv & 15) <= 12 && (li < 0 ? -li : li) + (lq < 0 ? -lq : lq) >= 24;
}

/* nothing on air right now. In a quiet band the idle gain is 13..15; next to busy Wi-Fi channels it sits at 10..13
 * (a call then never found a moment to end: 32 forced exits a second, each with the engine stopped for the 1.4 ms
 * of reading the ring). So: the gain is not below the level the onset detector holds (armed = level + 1) */
static uint32_t idle_now(uint32_t armed)
{
    const uint32_t g = LIVE & 15;
    return armed ? g + 3 >= armed : g >= 13;
}

static uint32_t eng_stop(uint32_t ctl)
{
    uint32_t v, tries = 0;
    DCTL = ctl | 8;
    do {
        v = DPTR;
    } while ((v & 0x80000000u) && ++tries < 200000);
    DCTL = 0;
    return v;
}

/* address filter (third level, IEEE 802.15.4-2006 7.5.6.2). Returns bit0 accept, bit1 send ACK, bit2 frame pending
 * in that ACK, bit3 the frame is an ACK */
static uint32_t mac_filter(const rcp_t *r, const uint8_t *p, uint32_t n)
{
    if (n < 5)
        return 0;
    uint32_t fcf = p[0] | p[1] << 8, type = fcf & 7, dam = fcf >> 10 & 3, sam = fcf >> 14 & 3, o = 3, ok = 0, bc = 0;
    if (type == 2)
        return 8;
    if (type > 3)
        return 0;
    if (dam == 1 || sam == 1)
        return 0;
    if (dam) {
        uint32_t dpan = p[3] | p[4] << 8;
        if (dpan != r->pan && dpan != 0xFFFF)
            return 0;
        if (dam == 2) {
            uint32_t a = p[5] | p[6] << 8;
            bc = a == 0xFFFF;
            ok = bc || a == r->saddr;
            o = 7;
        } else {
            ok = 1;
            for (int i = 0; i < 8; i++)
                ok &= p[5 + i] == r->laddr[i];
            o = 13;
        }
    } else if (type == 0) {
        ok = 1;                                         /* beacon */
        bc = 1;
    } else if (sam && r->saddr == 0) {
        ok = (uint32_t)(p[3] | p[4] << 8) == r->pan;    /* source addressing only: for the PAN coordinator */
    }
    if (!ok)
        return 0;
    uint32_t res = 1;
    if ((fcf & 0x20) && !bc) {
        res |= 2;
        if (sam) {
            if (!(dam && (fcf & 0x40)))
                o += 2;                                 /* source PAN ID present */
            o += sam == 2 ? 2 : 8;
        }
        if (type == 3 && o < n && p[o] == 0x04) {
            /* Data Request: frame pending 1 unless the host keeps a source match table and the short source is not
             * in it (with pending = 1 for nothing, a sleepy child keeps its receiver on and waits after every poll:
             * at 50 ms polls an EmberZNet child got 8-15 of 150 messages out) */
            uint32_t fp = 1, m = r->sm_n;
            if (m && sam == 2) {
                const uint32_t a = p[o - 2] | p[o - 1] << 8;
                fp = 0;
                while (--m && m <= 16)
                    fp |= r->sm[m - 1] == a;
            }
            res |= fp << 2;
        }
    }
    return res;
}

static void rcp_hdr(cb_t *c, const rcp_t *r)
{
    uint32_t *h = (uint32_t *)(c->zb.out - 64);
    for (int i = 0; i < 8; i++)
        h[i] = c->res[i];
    h[8] = c->zb.out_len;
    h[9] = c->zb.nframes;
    h[10] = c->rsvd;
    h[11] = r->tx_status;
    h[12] = r->dbg[6];
    h[13] = r->stat[0];
    h[14] = r->stat[4];
}

/* idle pre-gate of rcp_loop: |sum I| + |sum Q| over n ring words, st apart (n = 4: n times a probe of the summed copy) */
static uint32_t pg_amp(const uint32_t *p, uint32_t st, uint32_t n)
{
    int32_t i = 0, q = 0;
    do {
        i += (int32_t)*p >> 20;
        q += (int32_t)(*p << 16) >> 20;
        p += st;
    } while (--n);
    return (uint32_t)(i < 0 ? -i : i) + (uint32_t)(q < 0 ? -q : q);
}

void rcp_loop(void *cbp)
{
    cb_t *c = cbp;
    zb_t *z = &c->zb;
    rcp_t *r = (rcp_t *)c->arg[2];
    /* flags bit3: the engine writes 40 Mwords/s, every sample twice (control 0x01): a bank holds 8192 samples = 0.41 ms */
    /* per engine run: pr = paired words (flags bit 3, or a run aligned to a burst onset) */
    uint32_t pr = r->flags >> 3 & 1, BANKR = pr ? BANK / 2 : BANK, GUARDR = (c->arg[3] >> 8 & 0xFFFF) ? (c->arg[3] >> 8 & 0xFFFF) : (pr ? 1200 : GUARD);
    static uint32_t mfh[4];        /* zb_fe's matched filter: the last 4 means */
#ifdef ZB_ACQ
    static zb_acq_t aq;            /* the preamble search (zbacq.c). It outlives a call, as the recorder does */
    static uint32_t ffon;          /* the samples of the frame being decoded come from: 0 the recorder's ring, 1 ff1, 2 the other core's copy */
    static zb_sums_t ff1;
    uint32_t sbusy = 0;            /* it has samples to work on: no time for the detector now */
    /* flags bit 1, here: every bank is searched, not only what the detector of live samples points at. That one looks at
     * 6 to 8 single samples in a symbol and is blind below about 0 dB (in 20 MHz) */
    const uint32_t scan = r->flags >> 1 & 1;
    /* flags bit 6, with bit 1: the spare core does the searching (core2.c). c2st: 0 not started, 1 runs, 2 failed: this core
     * searches, until the bit is taken back. In .data: 0 after every installation of the stub */
    static uint32_t c2st __attribute__((section(".data"))) = 0;
    static uint32_t crun, chit, cbeat, cmin;    /* recorder runs, hits seen, the other core's count, end of the last frame */
    const uint32_t want2 = scan && (r->flags & 64) && (r->flags >> 28 & 1);
    if (want2 && !c2st)
        c2st = c2_start() ? 1 : 2, crun = chit = cbeat = 0;
    else if (!want2 && c2st) {
        c2_kill();
        c2st = 0;
    }
#define RING_OFF() do { if (c2st == 1) c2_post(crun, c2.lim, c2.lim); } while (0)    /* the other core leaves the ring alone */
#else
#define RING_OFF()
    enum { sbusy = 0 };
#endif
    uint32_t base = c->arg[1], sum = (r->flags >> 2 & 1) | pr << 1, aligned = 0, armed = 0, gcand = 15, tcand = 0;
    const uint32_t tstart = TICKS, use0 = z->use;
    uint32_t maxt = c->arg[0], ling = 0;
    const volatile uint32_t *pp = (const volatile uint32_t *)r->pend;
    uint32_t *res = c->res, ctl = 0;
    const uint32_t det = r->flags >> 28 & 1;
#ifdef DET2
    /* the detector's settings come in the byte that is the preamble skip of the other mode (arg3 bits 24..31):
     * bits 0..2 readings summed - 1 (1..8), bits 3..4: one sample in 2.67 / 3.2 / 4 us (6 / 5 / 4 in a period -
     * whatever an iteration of this loop has time for; on the bench every one of them beats the old detector),
     * bit 5: no narrow-band test. Threshold: flags bits 29..31 */
    const uint32_t dnr = (c->arg[3] >> 24 & 7) + 1, dlag = 6 - ((c->arg[3] >> 27 & 3) > 2 ? 2 : (c->arg[3] >> 27 & 3)), dT = 960 / dlag;
    static uint32_t dts, dmax, dcnt, dl1, dstr;                    /* (the detector's window outlives a call) */
    uint32_t aweak = 0;
#else
    /* the detector's settings come in the byte that is the preamble skip of the other mode (arg3 bits 24..31):
     * bits 0..1 readings summed - 1, bit 2: the ratio must hold for 24 samples (64 us), not 6 (16 us) - with a
     * lower threshold: a false hit lives as long as the few large products that made it stay in the window */
    const uint32_t dnr = (c->arg[3] >> 24 & 3) + 1, dw = 24, dhold = (c->arg[3] >> 26 & 1) ? 24 : 6;
    const uint32_t dlag = (c->arg[3] >> 27 & 1) ? 6 : 8, dT = 960 / dlag;      /* bit 3: a sample in 2.67 us, not 2 */
    static uint32_t dn, dj, du, dts;                    /* (the detector's window outlives a call) */
    static int32_t sre, sim, sen;
    uint32_t dhit = 0, tfirst = 0, aweak = 0;
#endif
    uint32_t txstate = 0, txtry = 0, txbo = 0, txwhen = 0, txnsym = 0, ackdl = 0;   /* 0 idle, 1 backoff, 2 waiting for the ACK */
    for (int i = 0; i < 8; i++)
        res[i] = 0;
    /* arg3 bit 2: the host keeps one trigger queued in the firmware, so the next call starts 0.2 ms after this
     * one returns, long before the host has read anything. Records are therefore appended; the buffer is
     * emptied only when a trigger says that the host has read all of it. With this bit a call returns when two
     * or more host messages wait (one is the queued trigger), and at once if they wait already at entry. */
    zb_tx_agc_hold = r->flags >> 26 & 1;
    if (r->tx_flags >> 31)
        zb_tx_rf8 = (r->tx_flags >> 24 & 0x3F) | 0x40 | (r->tx_flags >> 23 & 0x80);
    if (r->tx_flags >> 1 & 0xF)
        zb_tx_amp = (r->tx_flags >> 1 & 0xF) << 8 | 0xFF;
    const uint32_t app = c->arg[3] & 4;
    const volatile uint32_t *pq = (const volatile uint32_t *)r->pend;
    if (app && pq && pq[0] && pq[0] != pq[1])
        return;
    if (r->dbg[5] == 0xFEEDFACEu)                       /* a capture is being kept for the host (arg3 bit 3) */
        return;
    if (c->arg[3] & 1)
        z->out_len = z->nframes = 0;
    if (app && (r->dbg[7] >> 16) == (r->dbg[6] & 0xFFFF) && (r->dbg[7] & 0xFFFF) && (r->dbg[7] & 0xFFFF) <= z->out_len) {
        /* the host has read the first n bytes of this generation: drop them, keep what came after its read.
         * (Waiting until everything was read never happened under steady traffic - the buffer filled up and
         * frames were dropped.) */
        uint32_t n = r->dbg[7] & 0xFFFF, o = 0, nf = 0;
        uint8_t *ob = (uint8_t *)z->out;
        while (o < n) {
            o += (12 + ob[o] + 3) & ~3u;
            nf++;
        }
        for (uint32_t i = n; i < z->out_len; i++)
            ob[i - n] = ob[i];
        z->out_len -= n;
        z->nframes -= nf;
        /* new generation; the upper half tells the host how many bytes went (it may have read further than
         * the offset this trigger carried - without this it would take those records twice) */
        r->dbg[6] = ((r->dbg[6] + 1) & 0xFFFF) | n << 16;
    }
    const uint32_t nf0 = z->nframes, txd0 = app && (r->tx_status & ST_DONE) && r->tx_len;
    z->gate = 1;
    if (r->tx_len && !(r->tx_status & ST_DONE)) {
        txnsym = zb_txbuild(r->txw, r->tx_psdu, r->tx_len);
        txstate = 1;
        txwhen = tstart + US(c->arg[3] & 2 ? 400 : 0);     /* pipelined host: let its USB traffic end first */
        if (r->tx_flags & 1)
            txwhen += BACKOFF(0);
    }
    uint32_t resume = c->rsvd;
    c->rsvd = 0;
    /* the idle level of the AGC gain, kept from call to call (13 in a quiet band, 10..13 next to busy Wi-Fi);
     * olate: ticks a capture started after its burst began, so less of the preamble is skipped */
    static uint32_t s_gidle = 13;
    uint32_t gidle = s_gidle;
    z->gmax = gidle - 1;
    uint32_t olate = 0;
    if (r->flags & 0x8000000) EV(9, resume | (r->tx_len && !(r->tx_status & ST_DONE)) << 8);
    for (;;) {
        uint32_t ts, k, both, rpos, bidx, fresh, nskip = 0;
        uint32_t bq = 0, slim = 0, tstop = 0, path = 0;
        uint32_t al = aligned, alw = aweak, cst = 0, rst = 0;   /* cst, rst: where a capture began in an engine run that was under way (ticks, raw words) */
          /* alw: the burst did not move the gain - its end cannot be seen there */
        aligned = 0, aweak = 0;
        /* the demodulator's own gate opens on a gain drop or on a rise above the level of the first block - in a
         * capture of a weak frame there is neither (its first block is the frame): every block is processed */
        z->gate = !alw;
        if (r->flags & 32) {
            /* flags bit 5. The receive path output can be watched live (LIVE), but the samples of a bank can be
             * read only when the engine has left it. So: when the AGC gain drops (a burst begins) the engine is
             * restarted in the paired mode - the frame then starts at the beginning of the ring, and the first
             * 0.41 ms of it are decoded while the rest is still on air. When the burst ends the engine is stopped
             * and only the tail is left to decode: the ACK is ready in time even for the shortest frames.
             * Between bursts the loop reads 20 Msps as before (that path also catches signals too weak to move
             * the AGC; their ACK is late for short frames). */
            /* flags bit 24 (0x1000000): the aligned capture stays at 20 Msps. On the bench it loses fewer frames than
             * the paired mode (fewer captures end without a sync; why is not understood - the engine does take
             * the new rate on a restart, stub command 0x802). Its price: the tail left to decode at the end
             * of a frame is up to a bank (0.82 ms), so some ACKs start up to 100 us after the planned time.
             * flags bit 3: paired words all the time */
            pr = (al && !(r->flags & 0x1000000)) || (r->flags >> 3 & 1) || det;
            BANKR = pr ? BANK / 2 : BANK;
            GUARDR = pr ? 800 : GUARD;                  /* more than the engine's pipeline (643 samples) */
            base = pr ? 0x01 : 0x21;
            /* flags bit 25 (0x2000000): with bit 2, the aligned capture keeps the plain pick. Its signal is strong
             * (the AGC moved), the sum only costs time there: 4.4 us per block of the search in the first bank */
            sum = ((r->flags >> 2 & 1) & ~(al & r->flags >> 25)) | pr << 1;
            if (al && alw && (r->flags & 2))
                sum |= 1 | FE_MF;                    /* a weak capture that goes on from the call before keeps its front end */
            z->use = pr ? use0 | 0x08000000u : use0 & ~0x08000000u;
        }   /* live burst state; slim: engine stopped, data ends there */
        z->use = (z->use & ~(ZB_USE_FESUM | ZB_USE_FEMF)) | (sum & 1) << 28 | (sum >> 2 & 1) << 26;    /* the hand-over to zb_fdec follows the copy of this run */
        if (resume) {
            /* the previous call left the engine running (both banks) with everything before bank k read. If the
             * host is back about when the engine leaves bank k (the reader then has its usual time for that
             * bank): go on as if nothing happened */
            ts = c->left, k = c->mask, rpos = c->idx, bidx = rpos / 4, both = 1, fresh = (resume >> 1 | resume >> 3) & 1;
            ctl = base | 0x300;
            if ((resume & 4) || (int32_t)((TICKS - ts) - ((k + 1) * BANKR - POFF + GUARDR + BANKR / 8) * TPW) >= 0) {
                /* Later than that (or the call left in the middle of a bank, rsvd bit 2): the ring still holds
                 * the last 1.6 ms of the air. Stop the engine and read them (slim, as after a burst-end stop);
                 * the engine is restarted when that is done. A burst that is on air right now is recorded to
                 * its end first, for at most 1.2 ms: a frame of up to 40 octets is then whole in the ring.
                 * (An earlier version: a host back within 1.2..1.4 ms was let in even with no time left to read
                 * bank k - the sync search is not faster than real time, a frame in that bank was overwritten
                 * under the reader; for a host later than that the ring was thrown away. Either way every
                 * frame on air around a slow call boundary was lost, most of them without a sync. Emulator:
                 * tests/emu_rcp.py away=1.5 maxt=2.5 - 40..48 % of the frames lost before, 0..1 % now.) */
                for (uint32_t w0 = TICKS; live_on() && TICKS - w0 < US(1200);)
                    ;
                const uint32_t t0 = TICKS;
                eng_stop(ctl);
                tstop = TICKS, path = 4;
                EV(12, (((t0 - ts) / 60) & 0xFFFFF) | (resume & 4) << 21 | (TICKS - c->chunk > US(150)) << 22);
                ctl = 0;
                slim = (t0 - ts) / TPW + POFF - 16;     /* pointer = ticks at the stop write / TPW + POFF */
            }
        } else {
            RING_OFF();
            DCTL = 0;
            DCTL = ctl = base | 0x100;
            ts = TICKS, k = 0, both = 0, rpos = 0, bidx = 0, fresh = 1;
            zb_arm(z);
#ifdef ZB_ACQ
            zb_acq_reset(&aq, 0);
            cmin = 0;
            if (c2st == 1)
                c2_post(++crun, 0, 0);
#endif
            r->stat[6]++;
            armed = 0;
            gcand = 99;                                 /* (the time base has just changed) */
            if (al) {                                   /* the start of the preamble is not needed (arg3 bits 24..31) */
                rpos = (c->arg[3] >> 24) * 64;
                rpos = (rpos > olate / 3 ? rpos - olate / 3 : 0) & ~255u;   /* 3 ticks per sample */
                olate = 0;
                bidx = rpos / 4;
                zb_gap(z, bidx);
            }
        }
        resume = 0;
        for (;;) {
            uint32_t t = TICKS, now = t - ts;
            if (z->state == ZB_SEARCH && !z->g_on) {
                if (txstate == 1 && (int32_t)(t - txwhen) >= 0) {
                    /* channel idle as far as the reader has seen it (it is up to a bank behind). CCA proper: the
                     * AGC gain right now, watched for 8 symbols (128 us); a signal pulls it down from 13..15 */
                    /* busy = three steps or more below the idle level the detector holds (11 or less in a quiet
                     * band, as before). With the fixed 10 a crowded band, idling at 10..13, was "busy" most of the
                     * time: a third of our frames were given up with a channel access failure */
                    const uint32_t ccal = armed ? armed : 15;
                    uint32_t busy = 0;
                    if (r->tx_flags & 1)
                        for (uint32_t c0 = TICKS; TICKS - c0 < US(128);)
                            busy |= (LIVE & 15) + 4 <= ccal;
                    if (busy) {
                        r->stat[3]++;
                        if (++txbo > (r->tx_flags >> 16 & 0xFF)) {
                            /* no clear channel in macMaxCSMABackoffs tries. As OpenThread's sub-MAC does: that
                             * counts as one of the frame's retries and the CSMA-CA starts over - zigbee-on-host
                             * does not repeat such a frame, and next to a busy Wi-Fi a third of ours were lost */
                            if (txtry++ < (r->tx_flags >> 8 & 0xFF))
                                txbo = 0, txwhen = TICKS + BACKOFF(0);
                            else {
                                txstate = 0;
                                r->tx_status = ST_DONE | 18;
                            }
                        } else
                            txwhen = TICKS + BACKOFF(txbo);
                        continue;
                    }
                    eng_stop(ctl);
                    ctl = 0;
                    res[1] = k | both << 8 | (slim != 0) << 9;
                    EV(7, r->tx_psdu[2] | 0xFF00);
                    RING_OFF();
                    zb_txframe(r->txw, txnsym, 18, 0, 408, res + 4);
                    EV(7, r->tx_psdu[2]);
                    r->stat[2]++;
                    if (r->tx_psdu[0] & 0x20) {
                        txstate = 2;
                        ackdl = TICKS + US(1500);       /* macAckWaitDuration 864 us + the time to decode the ACK (0.25 ms) + margin */
                    } else {
                        txstate = 0;
                        r->tx_status = ST_DONE;
                    }
                    break;                              /* restart the engine */
                }
                if (pp && pp[0] && (!app || pp[0] != pp[1]) && t - tstart < maxt)
                    maxt = t - tstart;                  /* the host has sent something: finish this call */
                /* after our transmission the peer often sends its next frame within a millisecond or two (the
                 * APS acknowledgement after the MAC one): keep listening for a while before the host gets the
                 * status, a frame that starts while the host is being served is acknowledged late */
                uint32_t txd = (r->tx_status & ST_DONE) && r->tx_len && !txd0;
                if (txd && !ling)
                    ling = t | 1;
                if (txstate == 0 && (z->nframes != nf0 || (txd && t - ling >= US((r->flags >> 16 & 0xFF) * 100)) || t - tstart >= maxt)) {
                    /* leave with the engine running if the reader has caught up and the engine is in the first
                     * third of its bank: the host then has the rest of this bank and the next one to come back */
                    /* When that moment has not come 1.5 ms after the deadline (busy channel, false onsets): leave
                     * all the same, bit 2 of rsvd tells the next call to stop the engine and to read the ring.
                     * (It used to stop here and to drop what was unread, a frame on air included.) Never out
                     * of an aligned capture: it is short, and its burst is on air */
                    const uint32_t late = !al && t - tstart >= maxt + US(1500);
                    /* and not while something is on air (live AGC gain): the frame that begins now would have its
                     * start read after the call gap, behind time (seen as frames with a bad FCS) */
                    if ((c->arg[3] & 2) && !slim && !al && (late || (idle_now(armed) && !both && rpos == k * BANKR &&
                        ((app && pq && pq[0]) || now - (k * BANKR - POFF) * TPW < (BANKR / 3) * TPW)))) {
                        /* (with host messages queued the next call starts 18-56 us after this one returns: any
                         * moment will do. The limit of a third - later two thirds - of the bank made most calls
                         * miss it: the reader is done with a bank later than that, and after 1.5 ms the call left
                         * the hard way, with the engine stopped for the 1.4 ms of reading the ring - a frame
                         * that began then was acknowledged 0.5 ms late) */
                        RING_OFF();
                        DCTL = base | 0x300;
                        c->left = ts;
                        c->mask = k;
                        c->idx = rpos;
                        z->use = use0;
                        c->rsvd = 1 | (nskip ? 2 : 0) | late << 2 | fresh << 3;    /* bit3: the engine has just started (k = 0) */      /* bit1: left while skipping silence */
                        if (nskip)
                            zb_gap(z, nskip);
                        c->chunk = TICKS;
                        if (r->flags & 0x8000000) EV(10, 1 | (r->tx_status >> 31) << 8 | z->nframes << 16);
                        rcp_hdr(c, r);
                        return;
                    }
                    if (!(c->arg[3] & 2) || late)
                        goto out;
                }
            } else if (txstate == 1 && (int32_t)(t - txwhen) >= 0 && (r->tx_flags & 1)) {
                /* CSMA-CA: busy (the reader is inside a burst). Back off and look again */
                r->stat[3]++;
                if (++txbo > (r->tx_flags >> 16 & 0xFF)) {
                    if (txtry++ < (r->tx_flags >> 8 & 0xFF))
                        txbo = 0, txwhen = t + BACKOFF(0);
                    else {
                        txstate = 0;
                        r->tx_status = ST_DONE | 18;
                    }
                } else
                    txwhen = t + BACKOFF(txbo);
            }
            if (txstate == 2 && (int32_t)(t - ackdl) >= 0 && z->state == ZB_SEARCH) {
                if (txtry++ < (r->tx_flags >> 8 & 0xFF)) {
                    txstate = 1;                        /* no ACK: again, the CSMA-CA starts over */
                    txbo = 0;
                    txwhen = t + ((r->tx_flags & 1) ? BACKOFF(0) : 0);
                } else {
                    txstate = 0;
                    r->tx_status = ST_DONE | 17;
                }
            }
            if (!slim && !sbusy && (r->flags & 32)) {
                uint32_t lv = LIVE, g = lv & 15;
#ifdef DET2
                if (!al && det) {
                    /* flags bit 28: the preamble detector (det.c: one live sample - the sum of up to 8 readings -
                     * every 2.67 or 3.2 us, periodicity over one and two periods of 16 us across the whole
                     * preamble, narrow-band test). It does not look at the AGC gain, so it finds the frames that
                     * are too weak to move it or that start while it is down already; while it runs the 20 Msps
                     * reader is idle and the engine runs in the paired mode - a hit turns this run into the capture */
                    static det_t dd;
                    const uint32_t tn = TICKS;
                    if (dd.lag != dlag || tn - dts >= dT * 64) {        /* first use or a long break: start over */
                        dd.lag = dlag, dd.win = dlag == 6 ? 40 : dlag == 5 ? 32 : 26, dd.hold = dlag, dd.nrd = dnr;
                        dd.thr = 20 + 3 * (r->flags >> 29);             /* flags bits 29..31: 20, 23, 26 ... 41 of 64 */
                        dd.nb = (c->arg[3] >> 29 & 1) ? 0 : 14;
                dl1 = (c->arg[3] >> 30 & 1) ? 0 : 38;                 /* dcfg bit 6: no one-sample test */
                        det_reset(&dd);
                        dts = tn;
                    } else if (tn - dts >= dT + 150) {
                        /* a short break (a call ended and the next began, a capture came to nothing): the samples
                         * missed are skipped in whole periods of 16 us, so what is left of a preamble that began
                         * before the break still adds up */
                        dts += ((tn - dts) / dT + dlag) / dlag * dlag * dT;
                        while ((int32_t)(TICKS - dts) < 0)
                            ;
                    } else {
                        /* (here tn - dts is what the iteration before took, readings and detector included: it
                         * must stay below dT. The largest of every 8192 goes to the event log) */
                        if (tn - dts > dmax)
                            dmax = tn - dts;
                        if (!(++dcnt & 0x1FFF)) {
                            EV(15, dmax | dT << 12);
                            dmax = 0;
                        }
                        while (TICKS - dts < dT)
                            ;
                        dts += dT;
                    }
                    int32_t ci = 0, cq = 0;
                    uint32_t ei = 0;
                    for (uint32_t i = 0; i < dnr; i++) {                /* (a reading takes 0.125 us) */
                        lv = LIVE;
                        const int32_t ri = (int32_t)lv >> 20, rq = (int32_t)(lv << 16) >> 20;
                        ci += ri, cq += rq;
                        ei += ri * ri + rq * rq;
                    }
                    g = lv & 15;
                    /* a strong burst begins (the gain 4 steps below the idle level): start the window over on it and
                     * decide on a part of it - a full window (134 us at 3.2 us) holding the AGC step is longer
                     * than the preamble; on the chip no frame at 0 dBm was found without this */
                    if (armed && g + 4 <= armed) {
                        if (!dstr)
                            det_reset(&dd), dd.part = 1, dstr = 1;
                    } else if (armed && g + 2 >= armed)
                        dstr = 0;
                    /* the one-sample test only near the idle gain: when the AGC steps at a strong frame the step
                     * itself is correlated at 3.2 us (on the chip: 0 of 200 frames at 0 dBm with it always on) */
                    dd.l1 = armed && (lv & 15) + 2 <= armed ? 0 : dl1;
                    if (det_push(&dd, ci, cq, ei) && z->state == ZB_SEARCH) {
                        /* strong = the gain has moved too: the end of such a burst can be seen there */
                        const uint32_t strong = armed && g + 4 <= armed;
                        EV(1, g | 0x1E0 | strong << 12 | (dd.ratio > 255 ? 255 : dd.ratio) << 13);
                        /* The detector fires 35..135 us after the preamble has begun (bench, any level). The engine
                         * is not restarted: this run becomes the capture from the place in the ring 150 us back,
                         * the reader has nothing behind it there */
                        rst = (tn - ts) / TPW + POFF;
                        rst = rst > 3000u ? (rst - 3000u) & ~255u : 0;
                        if (rst + BANKR < k * BANKR)                    /* (cannot be: older than the bank before) */
                            rst = k * BANKR - BANKR;
                        cst = tn - ts > US(100) ? tn - ts - US(100) : 1;        /* about when the burst began */
                        al = 1, alw = !strong;
                        z->gate = !alw;
                        if (alw && (r->flags & 2))                      /* flags bit 1: see the note at zb_fe */
                            sum |= 1 | FE_MF, z->use |= ZB_USE_FESUM | (FE_MF ? ZB_USE_FEMF : 0);
                        zb_arm(z);
                        rpos = rst;
                        bidx = rpos / 4;
                        zb_gap(z, bidx);
                        fresh = 1;
                        bq = 0;
                        armed = 0;
                        r->dbg[0]++;
                        continue;
                    }
                    /* (the gain level is still followed: the end of a call and the CCA go by it) */
                    if (g + 1 >= gcand && g <= gcand + 1) {
                        if (now - tcand >= US(30) && g >= 9)
                            armed = (g > gcand ? g : gcand) + 1;
                    } else
                        gcand = g, tcand = now;
#else
                if (!al && det) {
                    /* flags bit 28: the preamble detector. One live sample every 2 us, the sum of
                     * x[n] conj(x[n-16 us]) over the last 48 us against their energy: a preamble (one 16 us
                     * symbol, eight times) gives a ratio near 1 whatever its level and carrier offset are, noise,
                     * Wi-Fi and BLE give 0.15. It does not look at the AGC gain, so it finds the frames that are
                     * too weak to move the gain, or that start while the gain is down already - and it is not
                     * set off by the 60-100 foreign bursts a second of a busy band. While it runs the 20 Msps
                     * reader is idle: an aligned capture follows every hit. (The buffers live in r->fe, which
                     * only the reader uses.) */
                    int16_t *xb = (int16_t *)r->fe;
                    int32_t *pb = (int32_t *)(r->fe + 32);
                    const uint32_t tn = TICKS;
                    if (tn - dts >= dT + 150) {
                        /* the loop was busy elsewhere (a call ended and the next began, a capture came to
                         * nothing). After a short break the window is kept: the samples missed are skipped with
                         * the phase of the 16 us period kept, so what is left of a preamble that began before the
                         * break still adds up (starting over cost 100 us of blindness at every break, some 4 % of
                         * the frames of a quiet band). After a long one: start over */
                        const uint32_t nm = (tn - dts) / dT;
                        dhit = 0;
                        if (nm < 48) {
                            dts += (nm + dlag) / dlag * dlag * dT;      /* the next slot a whole number of 16 us on */
                            while ((int32_t)(TICKS - dts) < 0)
                                ;
                        } else {
                            dn = 0, dj = 0, du = 0, sre = 0, sim = 0, sen = 0;
                            dts = tn;
                        }
                    } else {
                        /* an iteration of this loop takes 1.6 us with one reading, 0.125 us more with every other:
                         * one sample in 2 us with up to two readings, in 2.67 us with more (with three in 2 us the
                         * loop fell behind a little every time and started over before its window was full) */
                        while (TICKS - dts < dT)
                            ;
                        dts += dT;
                    }
                    /* 1..3 readings in a row are summed (0.125 us each: a low-pass - the signal is 2 MHz wide, the
                     * path 20). On recorded captures of weak frames (off line): 1 reading, 48 us, threshold
                     * 0.6 finds 54 % of the preambles; 3 readings, 0.5: 77 %; 3 readings, 80 us, 0.4: over 80 % */
                    int32_t ci = 0, cq = 0;
                    for (uint32_t i = 0; i < dnr; i++) {
                        lv = LIVE;
                        ci += (int32_t)lv >> 20, cq += (int32_t)(lv << 16) >> 20;
                    }
                    g = lv & 15;
                    const uint32_t u = du & 15;
                    du++;
                    if (dn >= dlag) {
                        const int32_t oi = xb[(u - dlag) & 15], oq = xb[16 + ((u - dlag) & 15)];
                        const int32_t pr_ = ci * oi + cq * oq, pi_ = cq * oi - ci * oq;
                        const int32_t e_ = (ci * ci + cq * cq + oi * oi + oq * oq) >> 1;
                        int32_t *pj = pb + 3 * dj;
                        if (dn >= dlag + dw)
                            sre -= pj[0], sim -= pj[1], sen -= pj[2];
                        pj[0] = pr_, pj[1] = pi_, pj[2] = e_;
                        sre += pr_, sim += pi_, sen += e_;
                        if (++dj == dw)
                            dj = 0;
                        uint32_t a = sre < 0 ? -sre : sre, b = sim < 0 ? -sim : sim;
                        a = a > b ? a + (b >> 1) : b + (a >> 1);
                        /* the first few products of any strong burst also pass (one product is always "periodic"):
                         * the ratio must hold for 12 us */
                        /* one sample apart (2 or 2.67 us) over the last 8: a narrow emitter off the channel centre is as
                         * correlated there as 16 us apart, a preamble is not (second bench place: hundreds of false
                         * hits a second from a ~40 kHz wide signal 0.5 MHz off centre). |sum| > 0.4 of the energy: no hit */
                        uint32_t pass = dn >= dlag + dw && (a >> 5) * 128 > ((uint32_t)sen >> 5) * PTHR + 64;
#ifdef LAG1
                        /* flags bit 4: one sample apart over the last 8 (a narrow emitter off the channel centre is as
                         * correlated there as 16 us apart, a preamble is not). A running sum: one product per sample -
                         * the 8 products at the decision took 2.2 us on the chip and the loop missed its slots */
                        static int32_t l1r[8], l1i[8], l1e[8], slr, sli, sle;
                        static uint32_t l1k;
                        {
                            const int32_t x1 = xb[(u - 1) & 15], y1 = xb[16 + ((u - 1) & 15)];
                            const int32_t pr1 = (ci * x1 + cq * y1) >> 4, pi1 = (cq * x1 - ci * y1) >> 4, pe1 = (ci * ci + cq * cq) >> 4;
                            const uint32_t kk = l1k++ & 7;
                            slr += pr1 - l1r[kk], sli += pi1 - l1i[kk], sle += pe1 - l1e[kk];
                            l1r[kk] = pr1, l1i[kk] = pi1, l1e[kk] = pe1;
                        }
                        if (pass && (r->flags & 0x10)) {
                            uint32_t la = slr < 0 ? -slr : slr, lb = sli < 0 ? -sli : sli;
                            la = la > lb ? la + (lb >> 1) : lb + (la >> 1);
                            pass = la * 5 <= (uint32_t)sle * 3;  /* 0.6: preamble samples 98 % kept on the bench */
                        }
#endif
                        if (pass) {
                            if (!dhit)
                                tfirst = tn;
                            if (++dhit >= dhold && z->state == ZB_SEARCH) {
                                /* where the preamble began: a strong one passes the test 18 us into it (the old
                                 * noise in the window weighs nothing), a weak one when half the window is filled */
                                const uint32_t strong = armed && g + 4 <= armed;
                                EV(1, g | 0x1E0 | strong << 12 | (a / (((uint32_t)sen >> 7) + 1) > 255 ? 255 : a / (((uint32_t)sen >> 7) + 1)) << 13);
                                /* The engine is not restarted (that costs 32 us of the preamble - too much when
                                 * a weak one is found 70 us into it): it runs in the paired mode all the time, and
                                 * this run becomes the capture, from the place in the ring where the preamble
                                 * began. The reader has nothing behind it there: it starts on the preamble */
                                rst = (tfirst - ts) / TPW + POFF;
                                const uint32_t back = strong ? 560u : 440u + dw * dT / 3;    /* (a weak one is found when most of the window is preamble) */
                                rst = rst > back ? (rst - back) & ~255u : 0;
                                if (rst + BANKR < k * BANKR)        /* (cannot be: older than the bank before) */
                                    rst = k * BANKR - BANKR;
                                cst = tfirst - ts;
                                al = 1, alw = !strong;
                                z->gate = !alw;
                                /* flags bit 1 (bit 6 is "no pre-gate"): a weak capture is searched on the sums of 4 samples. Nothing in the
                                 * path filters (measured: a signal 5 or 10 MHz off comes through at full level
                                 * at every tap), and taking every 4th sample folds exactly those onto the
                                 * channel; the sum has its zeros there (no silence skipping inside a weak capture: its
                                 * floor is that of single words, the means are 2 x quieter - every block of the
                                 * frame looked idle and was skipped: 7 of 200 frames). The means go through [1 2 2 2 1] / 8
                                 * (ZB_FE_MF, about the matched half-sine): +3 dB for the sync on recorded air
                                 * Strong captures keep the plain pick: with the sum their sync
                                 * was not found on the chip (bench does not reproduce it; flags bit 2 then) */
                                if (alw && (r->flags & 2))
                                    sum |= 1 | FE_MF, z->use |= ZB_USE_FESUM | (FE_MF ? ZB_USE_FEMF : 0);
                                zb_arm(z);
                                rpos = rst;
                                bidx = rpos / 4;
                                zb_gap(z, bidx);
                                fresh = 1;
                                bq = 0;
                                armed = 0;
                                r->dbg[0]++;
                                continue;
                            }
                        } else
                            dhit = 0;
                    }
                    xb[u] = ci, xb[16 + u] = cq;
                    dn++;
                    /* (the gain level is still followed: the end of a call and the CCA go by it) */
                    if (g + 1 >= gcand && g <= gcand + 1) {
                        if (now - tcand >= US(30) && g >= 9)
                            armed = (g > gcand ? g : gcand) + 1;
                    } else
                        gcand = g, tcand = now;
#endif
                } else if (!al) {
                    /* a burst begins when the gain drops by three steps or more below the level it has held for at
                     * least 30 us (armed = that level + 1; 0 = none yet). The level need not be the idle one: a
                     * frame that starts while a weaker Wi-Fi burst is still on air, or before the AGC has let go
                     * after it, is taken up too (it used to go the unaligned way, with a late ACK) */
                    if (g + 1 >= gcand && g <= gcand + 1) {
                        if (now - tcand >= US(30) && g >= 9) {
                            armed = (g > gcand ? g : gcand) + 1;
                            /* idle = within 2 steps of that level (a burst is a drop of 3 or more); the
                             * demodulator's own "active block" test (gain <= gmax) follows - with its fixed 12
                             * every block was a burst here, and nothing was ever skipped */
                            gidle = s_gidle = armed > 15 ? 13 : armed - 3;
                            z->gmax = gidle - 1;
                        }
                    } else
                        gcand = g, tcand = now;
                    if (armed && g + 4 <= armed && (LIVE & 15) + 4 <= armed && (LIVE & 15) + 4 <= armed) {
                        /* the AGC also pulls the gain down by itself, 15 -> 11 for 11 us, some 240 times a second
                         * (every one of them restarted the engine: no bank for the reader for the next 0.8 ms,
                         * calls that could not end in time): it must still be down 14 us later. The capture
                         * starts that much later into the preamble, so less of it is skipped (olate) */
                        const uint32_t c0 = TICKS;
                        while (TICKS - c0 < US(14))
                            ;
                        if ((LIVE & 15) + 4 > armed)
                            goto no_onset;
                        /* a burst begins now. Whatever the reader of the 20 Msps stream is busy with is up to a
                         * bank old; only a frame it is decoding is worth more than this burst - and then the
                         * burst must not be taken up later, in its middle (it would be captured without its
                         * preamble and lost): wait for the next idle moment */
                        EV(1, g | armed << 4 | (z->state != ZB_SEARCH) << 12);
                        olate = TICKS - c0;
                        armed = 0;
                        if (z->state != ZB_SEARCH)
                            goto no_onset;
                        /* no orderly stop here: it takes 32 us (the engine drains its pipeline), a quarter of
                         * the preamble. The restart at the top of the loop clears the control word anyway */
                        ctl = 0;
                        aligned = 1;
                        r->dbg[0]++;
                        break;
                    }
                no_onset:;
                } else {
                    /* the end of the burst: the gain is back up, or (strong signal, low gain: the noise is far
                     * below one LSB) the samples have dropped - the gain itself lags by about 100 us */
                    int32_t li = (int32_t)lv >> 20, lq = (int32_t)(lv << 16) >> 20;
                    uint32_t amp = (li < 0 ? -li : li) + (lq < 0 ? -lq : lq);
                    if (alw || (g <= 12 && !(g <= 9 && amp < 24)))
                        bq = 0;
                    else if (!bq)
                        bq = now | 1;
                    else if (now - bq >= US(5) && !(z->state == ZB_DECODE && z->nsym >= 2)) {
                        /* too short for a frame: an ACK takes 352 us, the shortest frame of any other kind (9
                         * octets) 480 us. An ACK is of interest only while we wait for one - anything else
                         * that short (BLE advertisements, other networks' ACKs) is dropped at once, without the
                         * 0.2 ms of reading it: a frame often follows such a burst closely */
                        /* (a capture of the detector is a preamble already, and its time runs from the
                         * hit, 20-60 us into the frame: with 480 us there the 512 us of a Beacon Request were
                         * "too short" - a quarter of them dropped, joins failed) */
                        if (
#ifdef ZB_ACQ
                            !scan &&                    /* (the search may be in the middle of this very frame) */
#endif
                            bq - cst < ((cst || txstate == 2 || (r->flags & 1)) ? US(240) : US(480))) {
                            r->dbg[1]++;
                            EV(2, (bq - cst) / 60);
                            ctl = 0;
                            break;
                        }
                        eng_stop(ctl);
                        tstop = TICKS, path = 1;
                        slim = (TICKS - ts) / TPW + POFF - 16;
                        ctl = 0;
                        r->dbg[3]++;
                        EV(4, (TICKS - ts - cst) / 60);
                        r->stat[7]++;
                    }
                }
            }
            if (!slim && z->state == ZB_DECODE && z->nsym >= 2 &&
                (int32_t)(now - (zb_fd_end(z) + 60 - POFF) * TPW) >= 0) {
                /* the frame being decoded is over on air: stop the engine now, whatever the bank ownership is
                 * (a frame that ends near a bank boundary used to wait out the guard time: ACK 100-300 us late) */
                eng_stop(ctl);
                tstop = TICKS, path = 2;
                ctl = 0;
                slim = (TICKS - ts) / TPW + POFF - 16;
                r->stat[7]++;
            }
            /* bank ownership: the pointer crosses (k + 1) * BANK at now = ((k + 1) * BANKR - POFF) * TPW */
            uint32_t bnd = ((k + 1) * BANKR - POFF) * TPW;
            if (slim)
                ;
            else if (!both) {
                if ((int32_t)(now - (bnd - GUARDR * TPW)) >= 0) {
                    RING_OFF();
                    DCTL = ctl = base | 0x300;
                    both = 1;
                }
            } else if ((int32_t)(now - (bnd + GUARDR * TPW)) >= 0) {
                k++;
                DCTL = ctl = base | ((k & 1) ? 0x200 : 0x100);
                both = 0;
#ifdef ZB_ACQ
                if (c2st == 1) {
                    if (c2.beat == cbeat) {             /* not a step in a whole bank: it has died */
                        c2_kill();
                        c2st = 2;
                        ffon = 0;
                        zb_acq_reset(&aq, k * BANKR - BANKR);
                        r->dbg[2] += 0x10000;
                        EV(17, k);
                    }
                    cbeat = c2.beat;
                }
#endif
            }
#ifdef ZB_ACQ
            sbusy = 0;
#endif
#ifdef ZB_ACQ
            /* a frame that began with zb_acq, recorder running: its samples go through a buffer, which is decoded in the time
             * in which no bank is readable, too. (It takes the place of the event log.) */
            if (c2st == 1 && !both && k && !slim)
                c2_post(crun, k * BANKR - BANKR, k * BANKR);
            const uint32_t ff = !slim && z->state == ZB_DECODE ? ffon : 0;
            uint32_t fready = 0, fgone = 0;
            if (ff) {
                const uint32_t i = zb_sums_at(z), n = ff == 2 ? c2.sn : ff1.next / 5;
                fready = (int32_t)(n - i) >= ZB_SUMS_TAIL;
                if (ff == 2)
                    fgone = (int32_t)(i - c2.slo) < 0 || (int32_t)(n - i) + 200 > (int32_t)C2_NSUMS;
            }
            if (ff && (both || !k) && !fready)
                continue;
            if (!ff)
#endif
            if (!slim && (both || !k))
                continue;
#ifdef ZB_ACQ
            if (!scan)
#endif
            if (det && !al && !slim) {                  /* the preamble detector is at work: nothing to read */
                rpos = k * BANKR;
                bidx = rpos / 4;
                fresh = 1;
                continue;
            }
            /* readable raw words: [lo, lim) */
            const uint32_t lim = slim ? slim : k * BANKR, lo = slim ? (slim > (NW >> pr) - 512 ? slim - ((NW >> pr) - 512) : 0) : k * BANKR - BANKR;   /* (pairs: the ring holds NW / 2 samples) */
            if (z->state == ZB_DECODE) {
                uint32_t st = ZB_DECODE, stopped = slim != 0, fend = 0;
#ifdef ZB_ACQ
                if (ff == 1 && !both && k) {
                    const uint32_t a = zb_sums_fill(&ff1, RING, NW - 1, 2, lo, lim, ff1.mask + 1 - ZB_SUMS_TAIL - (ff1.next / 5 - zb_sums_at(z)));
                    if (a == 1)
                        continue;
                    fgone = a == 2;
                }
                if (ff && !fgone && !fready)
                    continue;
                if (ff ? fgone : zb_fd_pos(z) + 8 < lo) {
#else
                if (zb_fd_pos(z) + 8 < lo) {
#endif
                    res[7]++;
                    zb_gap(z, lo / 4 - bidx);           /* the decoder fell a whole bank behind: the frame is lost */
                    st = ZB_SEARCH;
                    rpos = lo & ~255u;
                    bidx = rpos / 4;
                    fresh = 1;
                    continue;
                }
                const uint32_t ol = z->out_len;
                /* a bounded step: the bank ownership must be switched within the guard time */
                uint32_t step = zb_fd_pos(z) + 400;
#ifdef ZB_SOFTDEC
                zb_fd_lo(z) = lo;
#endif
#ifdef ZB_ACQ
                if (ff)
                    st = ff == 2 ? zb_fdec_sums(z, C2_SUMS, C2_NSUMS - 1) : zb_fdec_sums(z, ff1.buf, ff1.mask);
                else
#endif
                st = zb_fdec(z, RING, NW - 1, 0, step < lim ? step : lim);
                if (st == ZB_DECODE && z->nsym >= 2) {
                    fend = zb_fd_end(z);
                    if ((int32_t)((TICKS - ts) - (fend + 60 - POFF) * TPW) >= 0) {
                        /* the frame is over on air: stop, the whole ring becomes readable, finish it */
                        if (!stopped) {
                            eng_stop(ctl);
                            tstop = TICKS, path = 2;
                            ctl = 0;
                            stopped = 1;
                            r->stat[7]++;
                        }
                        st = zb_fdec(z, RING, NW - 1, 0, fend + 40);
                    }
                } else if (st != ZB_DECODE)
                    fend = zb_fd_end(z);
                if (st == ZB_DECODE) {
                    if (slim && zb_fd_pos(z) + 8 >= lim)
                        break;                          /* stopped on a burst end, but the frame goes on: lost */
                    continue;
                }
                /* the frame is finished (or given up) */
                if (z->out_len != ol) {
                    zb_rec_t *rec = (zb_rec_t *)(z->out + ol);
                    uint32_t f = 0;
                    r->stat[5]++;
                    r->dbg[al ? 4 : 5]++;
                    EV(5, rec->psdu[2] | al << 8 | rec->len << 16 | (rec->flags & 1) << 12);
                    if (rec->flags & 1) {
                        f = (r->flags & 1) ? 1 : mac_filter(r, rec->psdu, rec->len);
                        if (f & 8) {                    /* an ACK: ours if we are waiting for this sequence number */
                            if (txstate == 2 && rec->len >= 5 && rec->psdu[2] == r->tx_psdu[2]) {
                                txstate = 0;
                                r->tx_status = ST_DONE | ((rec->psdu[0] & 0x10) ? 0x100 : 0);   /* bit 8: frame pending */
                            }
                            f = 0;
                        } else if (f & 2) {
                            uint8_t ack[3];
                            ack[0] = 0x02 | ((f & 4) ? 0x10 : 0);
                            ack[1] = 0;
                            ack[2] = rec->psdu[2];
                            uint32_t n = zb_txbuild(r->ackw, ack, 3), tack = ts + (fend - POFF) * TPW + US(192 + (r->flags >> 8 & 0xFF) * 4);
                            if (!stopped) {
                                eng_stop(ctl);
                                tstop = TICKS, path = 3;
                                ctl = 0;
                                stopped = 1;
                            }
                            /* debug: how this ACK came about. path 1 burst-end stop, 2 frame-end stop, 3 frame was
                             * complete in the readable bank; ticks from the stop to here; frame end to the stop */
                            ((uint32_t *)(c->zb.out - 64))[15] = path << 28 | ((TICKS - tstop) & 0x3FFF) << 14 | ((tstop - (tack - US(192 + (r->flags >> 8 & 0xFF) * 4))) & 0x3FFF);
                            r->stat[4] = TICKS - tack;
                            const int32_t lat = (int32_t)(TICKS - tack) / 60;
                            while ((int32_t)(TICKS - tack) < 0)
                                ;
                            /* a frame read from the ring after a late return may be milliseconds old: the sender
                             * has stopped waiting 864 us after its frame and may be retransmitting. No ACK then */
                            if ((int32_t)(TICKS - tack) < (int32_t)US(700)) {
                                RING_OFF();
                                zb_txframe(r->ackw, n, 18, 0, 408, res);
                                EV(6, rec->psdu[2] | (lat > 0 ? lat : 0) << 8);
                                r->stat[0]++;
                            }
                        }
                    }
                    if (!(f & 1)) {                     /* not for the host: drop the record */
                        z->out_len = ol;
                        z->nframes--;
                        r->stat[1]++;
                    }
                } else {
                    res[6]++;                           /* the decoder gave the frame up */
                    res[4] = z->nsym;
                    res[3] = fend - zb_fd_pos(z);
                }
                if (stopped)
                    break;                              /* restart the engine */
#ifdef ZB_ACQ
                cmin = fend;
#endif
                rpos = (fend + 255) & ~255u;            /* go on searching after the frame */
                if (rpos < lo)
                    rpos = (lo + 255) & ~255u;
                zb_gap(z, rpos / 4 - bidx);             /* the sample count must follow the jump (raw = 4 x decimated) */
                bidx = rpos / 4;
                fresh = 1;
                continue;
            }
#ifdef ZB_ACQ
            const uint32_t acq = pr && det;
            if (acq) {
                /* whole symbols are added up (zbacq.c) instead of looking for the chips of the sync pattern one by one. In
                 * pieces short enough for the bank ownership above */
                if (fresh) {
                    if (!scan || (int32_t)(rpos - aq.at) > 0)
                        zb_acq_reset(&aq, rpos);
                    fresh = 0;
                }
                uint32_t a;
                if (c2st == 1) {
                    if (slim)
                        c2_post(crun, lo, lim);
                    const uint32_t dn2 = c2.done == c2.seq, h = c2.hit;     /* (in this order) */
                    a = dn2 ? AQ_MORE : AQ_BUSY;
                    aq.at = lim, aq.mode = c2.mode;
                    if (h != chit) {
                        chit = h;
                        a = AQ_BUSY;
                        if (c2.hrun == crun && (int32_t)(c2.pos - cmin) >= 0)
                            a = AQ_FOUND, aq.pos = c2.pos, aq.w = c2.w, aq.ref = c2.ref, aq.quality = c2.quality;
                    }
                } else
                    a = zb_acq(&aq, RING, NW - 1, 0, 2, lo, lim, AQ_FLUSH | AQ_STEP);
                z->g_on = aq.mode;                      /* a preamble with the right template: no transmission now */
                if (a == AQ_FOUND) {
                    z->g_on = 0;
                    zb_fdec_start(z, aq.pos, aq.w, aq.ref, c2st == 1 ? c2.gain : RING[(aq.pos << 1) & (NW - 1)] & 15);
                    /* (ff1 takes the place of the event log) */
                    ffon = c2st == 1 ? 2 : !(r->flags & 128);
                    if (ffon == 1)
                        ff1.buf = (uint32_t *)0x19B000u, ff1.mask = 2047, ff1.next = 5 * zb_sums_at(z);
                    EV(16, aq.quality | (aq.w >> 4 & 0xFFF) << 12);
                    zb_acq_reset(&aq, aq.pos);
                    if (!al)
                        al = alw = 1, rst = aq.pos, cst = aq.pos * TPW | 1, r->dbg[0]++;
                    continue;
                }
                if (a == AQ_MORE && slim)
                    break;                              /* the backlog is done: restart the engine */
                if (!al) {
                    sbusy = a == AQ_BUSY && c2st != 1;
                    rpos = a == AQ_BUSY ? lo : k * BANKR;      /* (a call ends when the bank is done) */
                    continue;
                }
                if (a == AQ_BUSY || aq.mode || (int32_t)(aq.at - rst) < 10240)
                    continue;
                if (scan) {                             /* nothing there: on with the next bank, the recorder is still running */
                    al = alw = 0;
                    continue;
                }
                rpos = rst + 10240u;                    /* nothing in 0.5 ms: give up, below */
            } else
#endif
            if (rpos < lo) {                             /* behind by more than a bank: that part is gone */
                EV(14, (lo - rpos) / 256);
                res[5] += (lo - rpos) / 256;
                rpos = (lo + 255) & ~255u;
                zb_gap(z, rpos / 4 - bidx + nskip);
                nskip = 0;
                bidx = rpos / 4;
                fresh = 1;
            }
            if (
#ifdef ZB_ACQ
                !acq &&
#endif
                rpos + 256 > lim) {
                if (slim)
                    break;                              /* the backlog is done: restart the engine */
                continue;
            }
            /* (0.5 ms for a capture of the detector too: a sender whose carrier comes up 0.1 ms before its preamble - an
             * EFR32 - sets the detector off on that carrier, and with 0.36 ms the search ended just short of the SFD:
             * clean frames lost; see rcpd.py --snap) */
            if (al && rpos - rst >= 10240u) {                 /* 0.5 ms into the burst and no sync: not a frame for us (a sender may ramp up for 0.1 ms before its preamble) */
                r->dbg[2]++;
                EV(3, (TICKS - ts - cst) / 60);
                if (c->arg[3] & 8) {                    /* debug: keep this capture in the ring for the host */
                    eng_stop(ctl);
                    DCTL = 0;
                    r->dbg[5] = 0xFEEDFACEu;
                    ((uint32_t *)(c->zb.out - 64))[15] = 0xFEEDFACEu;
                    return;
                }
                eng_stop(ctl);
                ctl = 0;
                break;
            }
            if (!(r->flags & 64) && !(al && alw) && !z->g_on && !z->g_prev && (bidx & 0x3C0) && z->floor) {   /* flags bit 6: debug, no pre-gate */
                /* nothing going on: look at two raw words of the block before paying for the copy and the detector
                 * (one block in 16 always goes through, it keeps the idle level up to date) */
                const uint32_t *p = RING + ((rpos << pr) & (NW - 1));
                uint32_t w1 = p[96 << pr], w2 = p[224 << pr];
                /* (idle = the gain at the level the onset detector holds, 13 in a quiet band. Next to busy Wi-Fi
                 * channels the gain idles at 10..13: with a fixed 13 nothing was skipped there, the reader ran
                 * at 0.9 of real time and lost the first 50-90 us of every bank - no frame longer than a
                 * bank got through whole) */
                if ((w1 & 15) >= gidle && (w2 & 15) >= gidle) {
                    /* flags bit 2: z->floor is that of the 4-sample means, so the same two probes are summed over the
                     * 4 words the copy would take (a single raw word is 2 x larger in noise: half the idle blocks
                     * passed, the reader fell behind; and it would see a weak frame 6 dB later than the detector) */
                    const uint32_t ns = (sum & 1) ? 4 : 1;
                    uint32_t amp = pg_amp(p + (96 << pr), 1u << pr, ns) + pg_amp(p + (224 << pr), 1u << pr, ns);
                    if (amp * 16 <= z->floor * (4 + z->kthr) * ns) {
                        nskip += 64;
                        bidx += 64;
                        rpos += 256;
                        continue;
                    }
                }
            }
            if (nskip) {
                /* back from skipping: the detector needs the block before this one */
                if (rpos - 256 >= lo && nskip >= 64) {
                    zb_gap(z, nskip - 64);
                    zb_fe(r->fe + ((bidx - 64) & 511), RING + (((rpos - 256) << pr) & (NW - 1)), 64, sum, mfh);
                    z->g_nopre = 1;
                    zb_run(z, r->fe, 511, (bidx - 64) & 511, 64);
                } else {
                    zb_gap(z, nskip);
                    fresh = 1;
                }
                nskip = 0;
            }
            zb_fe(r->fe + (bidx & 511), RING + ((rpos << pr) & (NW - 1)), 64, sum, mfh);
            z->g_nopre = fresh;
            fresh = 0;
            zb_run(z, r->fe, 511, bidx & 511, 64);
            bidx += 64;
            rpos += 256;
        }
    }
out:
    RING_OFF();
    if (r->flags & 0x8000000) EV(10, (r->tx_status >> 31) << 8 | z->nframes << 16);
    z->use = use0;
    if (ctl)
        eng_stop(ctl);
    DCTL = 0;
    rcp_hdr(c, r);
}
