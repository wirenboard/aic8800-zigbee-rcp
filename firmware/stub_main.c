#include "stub.h"
#include "rcp.h"
extern cb_t cb;                                 /* placed by link.ld */
#define CYCCNT (*(volatile uint32_t *)0xE0001004u)
#define TICKS (*(volatile uint32_t *)0x4032011Cu)      /* free-running counter, 240 MHz (measured) */
enum { CMD_SPIN = 0x10, CMD_CAL = 0x20, CMD_LISTEN = 0x40, CMD_FILL = 0x80 };
#define DCTL (*(volatile uint32_t *)0x40342004u)       /* dump control: bit0 run, bit3 stop, bit8/9 engine owns lower/upper bank */
#define DPTR (*(volatile uint32_t *)0x40342228u)       /* last written word, valid after stop */
#define RING ((const uint32_t *)0x100000u)
#define NW 32768u
#define BANK 16384u
#define TPS 12u                                         /* timer ticks per dump word (measured at 20 and 5 MHz bandwidth) */

/* Continuous listening. The dump engine runs all the time; while its pointer is in one bank the CPU reads the
 * other one (burst detector, and the demodulator where it fires). Ownership is swapped around every bank boundary,
 * with both banks given to the engine for +-guard around it. If the reader has not finished a bank when the engine
 * is about to overwrite it: with no frame in progress the unread rest is skipped; with a frame in progress the
 * engine runs on until the frame (and its ACK slot) is recorded, is stopped ("freeze"), the rest of the ring is
 * processed and everything restarts - only that processing time is dead.
 *   arg0 = ticks to listen, arg1 = control word without ownership bits (0x61), arg2 = guard, samples,
 *   arg3 = flags: 1 clear the output first, 2 return as soon as a frame is there, 4 no reading at all (test),
 *          8 when behind with no frame in progress: skip the unread rest instead of freezing, 16 the same but only
 *          while no burst is being examined, 32 leave with the engine running (both banks) and pick the ring up
 *          at the next call: c->idx = next unread sample, c->left = engine start tick, c->mask = bank number,
 *          c->chunk = tick of leaving, c->rsvd = 1;  64 results header in front of the output, see hdr()
 *   res0 = freezes, res1 = ticks spent frozen (dead time), res2 = longest freeze, ticks, res3 = freezes delayed
 *   until a frame in progress was recorded, res4 = last pointer register, res5 = blocks skipped because the reader was behind, res6 = bank periods,
 *   res7 = engine starts
 * Without flag 32 always leaves the engine stopped and released (control word 0). */
static uint32_t stop_engine(uint32_t ctl)
{
    uint32_t v, tries = 0;
    DCTL = ctl | 8;
    do {
        v = DPTR;
    } while ((v & 0x80000000u) && ++tries < 200000);
    DCTL = 0;
    return v;
}

/* flag 64: a copy of the results in the 64 bytes in front of the frame records, so that the host gets everything
 * with one read: res[0..7], out_len, nframes, engine left running */
static void hdr(cb_t *c)
{
    if (!(c->arg[3] & 64))
        return;
    uint32_t *h = (uint32_t *)(c->zb.out - 64);
    for (int i = 0; i < 8; i++)
        h[i] = c->res[i];
    h[8] = c->zb.out_len;
    h[9] = c->zb.nframes;
    h[10] = c->rsvd;
    h[11] = c->rsvd ? 0 : c->idx;                     /* flag 128: 1 + reader position at a bad-FCS snapshot */
    h[12] = c->left;                                  /* ... and the dump pointer */
}

static void listen(cb_t *c)
{
    zb_t *z = &c->zb;
    const uint32_t tstart = TICKS, maxt = c->arg[0], base = c->arg[1], guard = c->arg[2] * TPS, flags = c->arg[3];
    uint32_t *res = c->res;
    uint32_t ctl = 0;
    for (int i = 0; i < 8; i++)
        res[i] = 0;
    if (flags & 1)
        z->out_len = z->nframes = 0;
    z->gate = 1;
    uint32_t snap = 0;
    uint32_t resume = (flags & 32) && c->rsvd;
    c->rsvd = 0;
    for (;;) {
        uint32_t ts, k, both, pos;
        if (resume) {
            /* the previous call left the engine running with both banks, in the first half of bank k, with
             * everything before bank k read. If the host is back before the engine gets near the end of bank
             * k + 1, nothing is lost and nothing has to be stopped: the loop below gives bank k to the reader. */
            ts = c->left, k = c->mask, pos = c->idx, both = 1;
            ctl = base | 0x300;
            resume = 0;
            res[4] = TICKS - c->chunk;                  /* how long the host was away, ticks */
            if ((int32_t)((TICKS - ts) - ((k + 2) * (BANK * TPS) - guard - 400 * TPS)) >= 0) {
                /* too late for that. What is still in the ring can be read after a stop */
                uint32_t el = (TICKS - ts) / TPS;
                uint32_t v = stop_engine(ctl), t1 = TICKS, n = 0;
                ctl = 0;
                if (!(v & 0x80000000u)) {
                    /* older than one ring period: only that part is lost, the last ring period is all there */
                    if (el - pos >= NW - 1000) {
                        uint32_t lost = (el - pos - (NW - 1024) + ZB_BLK - 1) & ~(ZB_BLK - 1);
                        res[5] += lost / ZB_BLK;
                        zb_gap(z, lost);
                        pos += lost;
                    }
                    n = (((v - pos) & (NW - 1)) + 1) & ~(ZB_BLK - 1);
                } else {
                    res[5] += (el - pos) / ZB_BLK;
                    zb_gap(z, el - pos);
                }
                z->g_nopre = 0;
                zb_run(z, RING, NW - 1, pos & (NW - 1), n);
                res[0]++;
                res[1] += TICKS - t1;
                continue;
            }
        } else {
            DCTL = 0;
            DCTL = ctl = base | 0x100;
            ts = TICKS, k = 0, both = 0, pos = 0;
            zb_arm(z);
            z->cap_pos = 0;
            res[7]++;
        }
        for (;;) {
            uint32_t t = TICKS;
            /* the deadline waits for a frame in progress, but not longer than two ring periods */
            uint32_t now = t - ts, bnd = (k + 1) * (BANK * TPS);
            if (t - tstart >= maxt) {
                if (t - tstart >= maxt + ((flags & 32) ? 64 : 2) * NW * TPS || (!(flags & 32) && z->state == ZB_SEARCH))
                    goto out;
                /* flag 32: leave with the engine running. Only when the reader has caught up and the engine is
                 * in the first half of its bank, so that the unread part plus the host's turnaround fits the ring */
                if ((flags & 32) && z->state == ZB_SEARCH && !both && k && pos + ZB_BLK > k * BANK &&
                    now - k * (BANK * TPS) < (3 * BANK / 4) * TPS) {
                    DCTL = base | 0x300;
                    uint32_t kk = k & ~1u;              /* whole ring periods out of the counters: no wrap, ever */
                    c->idx = pos - kk * BANK;
                    c->left = ts + kk * (BANK * TPS);
                    c->mask = k - kk;
                    c->rsvd = 1;
                    c->chunk = TICKS;
                    hdr(c);
                    return;
                }
            }
            if (!both) {
                if ((int32_t)(now - (bnd - guard)) >= 0) {
                    if (k && !(flags & 4) && pos + ZB_BLK <= k * BANK && z->state == ZB_SEARCH &&
                        (((flags & 8) && !(z->g_on && z->g_qual)) || ((flags & 16) && !z->g_on))) {
                        /* behind while looking at something that is not a frame (a burst that has shown the preamble
                         * periodicity counts as a frame: it goes the other way): give up the unread rest of
                         * the old bank instead of stopping the engine (a stop would cut any frame on air) */
                        res[5] += (k * BANK - pos) / ZB_BLK;
                        zb_gap(z, k * BANK - pos);
                        pos = k * BANK;
                    } else if (k && !(flags & 4) && pos + ZB_BLK <= k * BANK) {
                        /* behind: the bank still being read would be overwritten after this boundary.
                         * A frame in progress must first be recorded to its end: the data at pos survives
                         * until the engine comes round to it, one ring period after it was written. */
                        {
                            uint32_t need = NW;                     /* length not known yet */
                            if (z->state == ZB_DECODE && z->nsym >= 2)  /* rest of the frame + room for its ACK */
                                need = (z->total_sym - z->nsym + 1) * 16 * z->P + 640 * z->P;
                            if (pos + need > (k + 1) * BANK - c->arg[2]) {
                                uint32_t target = pos + need, last = pos + NW - c->arg[2] - 400;
                                if ((int32_t)(target - last) > 0)
                                    target = last;
                                DCTL = ctl = base | 0x300;
                                while ((int32_t)((TICKS - ts) - target * TPS) < 0)
                                    ;
                                res[3]++;
                            }
                        }
                        uint32_t v = stop_engine(ctl);
                        uint32_t t1 = TICKS;
                        ctl = 0;
                        uint32_t n = 0;
                        if (!(v & 0x80000000u))
                            n = (((v - pos) & (NW - 1)) + 1) & ~(ZB_BLK - 1);
                        z->g_nopre = 0;
                        zb_run(z, RING, NW - 1, pos & (NW - 1), n);
                        uint32_t dt = TICKS - t1;
                        res[0]++;
                        res[1] += dt;
                        if (dt > res[2])
                            res[2] = dt;
                        res[4] = v;
                        if ((flags & 2) && z->nframes)
                            goto out;
                        break;                                      /* restart the engine */
                    }
                    DCTL = ctl = base | 0x300;
                    both = 1;
                }
            } else if ((int32_t)(now - (bnd + guard)) >= 0) {
                k++;
                DCTL = ctl = base | ((k & 1) ? 0x200 : 0x100);
                both = 0;
                res[6]++;
            }
            if (both || !k || (flags & 4))
                continue;
            uint32_t lim = k * BANK;                    /* readable: [lim - BANK, lim) */
            if (pos + ZB_BLK > lim)
                continue;                               /* caught up with the engine */
            z->g_nopre = pos == lim - BANK;             /* the block in front of it is not readable */
            const uint32_t ol = z->out_len;
            zb_run(z, RING, NW - 1, pos & (NW - 1), ZB_BLK);
            pos += ZB_BLK;
            if ((flags & 2) && z->nframes)
                goto out;
            if ((flags & 128) && z->out_len != ol && !(((const zb_rec_t *)(z->out + ol))->flags & 1)) {
                /* debug: a frame with a bad FCS has just ended and is still in the ring - freeze it for the host */
                snap = 1 + pos;
                goto out;
            }
        }
    }
out:
    if (ctl)
        c->left = stop_engine(ctl);
    DCTL = 0;
    c->idx = snap;
    hdr(c);
}

/* called from entry.S in place of the DBG_MEM_MASK_WRITE handler; returns the handler to continue with */
/* called with the arguments of the firmware handler: message id, parameters (DBG_MEM_MASK_WRITE: address, mask, value) */
uint32_t stub_main(uint32_t msgid, const uint32_t *param)
{
    (void)msgid;
    cb_t *c = &cb;
    uint32_t cmd = c->cmd;
    if (!cmd)
        return c->next;
    uint32_t t0 = CYCCNT;
    if (cmd == CMD_SPIN) {
        /* arg0 = ticks to spin. res0 = timer reads done, res1 = longest gap between two reads (interrupts) */
        uint32_t s0 = TICKS, prev = s0, n = 0, worst = 0, now;
        do {
            now = TICKS;
            if (now - prev > worst)
                worst = now - prev;
            prev = now;
            n++;
        } while (now - s0 < c->arg[0]);
        c->res[0] = n;
        c->res[1] = worst;
        cmd = 0;
    } else if (cmd == CMD_CAL) {
        /* arg0 = ticks to run, arg1 = dump control word (0x361...). res0/res1 = timer before / after the start
         * write, res2/res3 = before / after the stop write, res4 = pointer register, res5 = reads until valid */
        volatile uint32_t *ctl = (volatile uint32_t *)0x40342004u, *ptr = (volatile uint32_t *)0x40342228u;
        uint32_t v, n = 0;
        *ctl = 0;
        c->res[0] = TICKS;
        *ctl = c->arg[1];
        uint32_t s0 = c->res[1] = TICKS;
        while (TICKS - s0 < c->arg[0])
            ;
        c->res[2] = TICKS;
        *ctl = c->arg[1] | 8;
        c->res[3] = TICKS;
        do {
            v = *ptr;
        } while ((v & 0x80000000u) && ++n < 100000);
        c->res[4] = v;
        c->res[5] = n;
        *ctl = 0;
        cmd = 0;
    } else if ((cmd == CMD_LISTEN || cmd == 0x400) && c->rsvd && TICKS - c->chunk > 6000000u) {
        /* armed with the engine running, but the host has been away for more than 100 ms (it died, or this
         * DBG_MEM_MASK_WRITE is somebody else's, e.g. the TX player's trigger): stand down and pass the call on */
        stop_engine(c->arg[1] | 0x300);
        c->rsvd = 0;
        c->cmd = 0;
        if (c->arg[3] & 64) {
            uint32_t *h = (uint32_t *)(c->zb.out - 64);
            h[8] = 0;                                   /* no records, not running: the host arms again */
            h[10] = 0;
        }
        return c->next;
    } else if (cmd == 0x400) {                          /* RCP MAC loop: arg0 ticks, arg1 dump control (0x21), arg2 rcp_t, arg3 bit0 clear output */
        ((rcp_t *)c->arg[2])->dbg[7] = param[1];        /* the mask field of the trigger: what the host has read */
        rcp_loop(c);
        if (!(c->arg[3] & 2))                           /* bit1: stay armed, the next trigger continues */
            cmd = 0;
    } else if (cmd == CMD_LISTEN) {
        listen(c);
        if (!c->rsvd)                                   /* engine left running: stay armed, the next trigger continues */
            cmd = 0;
    } else if (cmd == 0x200) {
        /* transmit one frame: arg2 = address of the PSDU without FCS, arg1 = its length; symbol words are built
         * 256 bytes behind it. arg0 = padding loop count of the chip period (18 with TX_PAD=3 at 160 MHz),
         * arg3 = deviation in NCO units (102 = 498 kHz) | ramp step ticks << 16. The core runs at 160 MHz for the
         * frame (at 240 MHz the signal on air is bad). res0..3 = timer at TX on / first chip / last chip /
         * back to receive, res4 = symbols */
        uint32_t *w = (uint32_t *)(c->arg[2] + 256);
        c->res[4] = zb_txbuild(w, (const uint8_t *)c->arg[2], c->arg[1]);
        zb_txframe(w, c->res[4], c->arg[0], 0, c->arg[3], c->res);
        cmd = 0;
    }
#ifdef STUB_DEBUG_CMDS   /* memory scans and the engine restart test: left out, the code area is full */
    else if (cmd == 0x802) {
        /* does the engine take a new rate when it is restarted without the orderly stop? arg0 trials, arg1 ticks
         * between clearing the control word and the new one, arg2: 0 = just clear, 1 = stop bit first (no wait),
         * arg3 = ticks to wait after the stop bit. res0 = restarts that gave pairs at even indices, res1 = at
         * odd indices (the rest: no pairs = the old rate) */
        volatile uint32_t *ctl = (volatile uint32_t *)0x40342004u;
        uint32_t *ring = (uint32_t *)0x100000u, okp = 0, okw = 0;
        for (uint32_t n = 0; n < c->arg[0]; n++) {
            *ctl = 0;
            *ctl = 0x321;                               /* 20 Msps, both banks */
            for (uint32_t t0 = TICKS; TICKS - t0 < 60u * (300 + (n * 37) % 500);)
                ;
            if (c->arg[2]) {
                *ctl = 0x329;
                for (uint32_t t0 = TICKS; TICKS - t0 < c->arg[3];)
                    ;
            }
            *ctl = 0;
            for (uint32_t t0 = TICKS; TICKS - t0 < c->arg[1];)
                ;
            for (uint32_t i = 2000; i < 2400; i++)
                ring[i] = 0xDEAD0000u | i;
            *ctl = 0x101;                               /* paired words, bank 0 */
            for (uint32_t t0 = TICKS; TICKS - t0 < 60u * 300;)
                ;
            stop_engine(0x101);
            *ctl = 0;
            uint32_t pairs = 0, odd = 0;
            for (uint32_t i = 2000; i < 2400; i += 2) {
                pairs += ring[i] == ring[i + 1];
                odd += ring[i + 1] == ring[i + 2];
            }
            okp += pairs >= 190;                        /* pairs on even indices */
            okw += odd >= 190;                          /* pairs on odd indices */
        }
        c->res[0] = okp;
        c->res[1] = okw;
        cmd = 0;
    } else if (cmd == 0x801) {
        /* what changes in [arg1, arg2) while we sit here for arg0 ticks (the host sends a message meanwhile)?
         * mask = 0: sums of 64-word blocks before and after, addresses of the changed blocks to the output buffer;
         * mask = 1: at most 240 words are copied, changed words go out as (address, old, new). res0 = count */
        uint32_t *o = (uint32_t *)c->zb.out, n = 0, t0;
        const uint32_t *lo = (const uint32_t *)c->arg[1], *hi = (const uint32_t *)c->arg[2];
        uint32_t nb = (uint32_t)(hi - lo) / 64;
        if (c->mask) {
            uint32_t nw = (uint32_t)(hi - lo);
            if (nw > 240)
                nw = 240;
            uint32_t *old = o + 16;
            for (uint32_t i = 0; i < nw; i++)
                old[i] = lo[i];
            for (t0 = TICKS; TICKS - t0 < c->arg[0];)
                ;
            for (uint32_t i = 0; i < nw && n < 5; i++)
                if (lo[i] != old[i]) {
                    o[3 * n] = (uint32_t)(lo + i);
                    o[3 * n + 1] = old[i];
                    o[3 * n + 2] = lo[i];
                    n++;
                }
        } else {
            uint32_t *sum = (uint32_t *)0x100000u;          /* the (stopped) dump ring as scratch */
            for (uint32_t b = 0; b < nb; b++) {
                uint32_t s = 0;
                for (uint32_t i = 0; i < 64; i++)
                    s = s * 31 + lo[b * 64 + i];
                sum[b] = s;
            }
            for (t0 = TICKS; TICKS - t0 < c->arg[0];)
                ;
            for (uint32_t b = 0; b < nb; b++) {
                uint32_t s = 0;
                for (uint32_t i = 0; i < 64; i++)
                    s = s * 31 + lo[b * 64 + i];
                if (s != sum[b] && n < 60)
                    o[n++] = (uint32_t)(lo + b * 64);
            }
        }
        c->res[0] = n;
        cmd = 0;
    } else if (cmd == 0x800) {
        /* memory scan (looking for where the firmware keeps a host message that arrives while we run): wait arg0
         * ticks, then list the addresses in [arg1, arg2) of words v with arg3 <= v < arg3 + chunk.
         * res0 = number found, res1..7 = the first seven addresses */
        uint32_t t0 = TICKS, n = 0;
        while (TICKS - t0 < c->arg[0])
            ;
        for (const uint32_t *p = (const uint32_t *)c->arg[1]; p < (const uint32_t *)c->arg[2]; p++)
            if (*p - c->arg[3] < c->chunk) {
                if (n < 7)
                    c->res[1 + n] = (uint32_t)p;
                n++;
            }
        c->res[0] = n;
        if (c->mask) {
            /* second pass: words that point just below one of the hits (within mask bytes): (address, value)
             * pairs go to the output buffer, their number to res0 >> 16 */
            uint32_t *o = (uint32_t *)c->zb.out, m = 0, nh = n < 7 ? n : 7;
            for (const uint32_t *p = (const uint32_t *)c->arg[1]; p < (const uint32_t *)c->arg[2]; p++)
                for (uint32_t i = 0; i < nh; i++)
                    if (c->res[1 + i] - *p < c->mask && m < 100) {
                        o[2 * m] = (uint32_t)p;
                        o[2 * m + 1] = *p;
                        m++;
                        break;
                    }
            c->res[0] |= m << 16;
        }
        cmd = 0;
    }
#endif
    else if (cmd == 0x100) {                          /* core clock: arg0 iterations of a 2-instruction loop; res0 = ticks */
        uint32_t n = c->arg[0], t0 = TICKS;
        __asm__ volatile("1: subs %0, #1\n bne 1b" : "+r"(n) : : "cc");
        c->res[0] = TICKS - t0;
        cmd = 0;
#ifdef LAG1
    } else if (cmd == 0x104) {                          /* live samples: arg0 consecutive reads of 0x40342238 into the
                                                         * (released) ring; res0 = ticks taken */
        volatile uint32_t *lv = (volatile uint32_t *)0x40342238u;
        uint32_t *p = (uint32_t *)0x100000u, n = c->arg[0] > NW ? NW : c->arg[0], t0 = TICKS;
        for (uint32_t i = 0; i < n; i++)
            p[i] = *lv;
        c->res[0] = TICKS - t0;
        cmd = 0;
#endif
    } else if (cmd == CMD_FILL) {                       /* arg0 = word to fill the (released) ring with */
        uint32_t *p = (uint32_t *)0x100000u;
        for (uint32_t i = 0; i < NW; i++)
            p[i] = c->arg[0];
        cmd = 0;
    }
    if (cmd & 1) {
        zb_reset(&c->zb);
        cmd &= ~1u;
    }
    if (cmd & 2) {
        uint32_t n = c->left < c->chunk ? c->left : c->chunk;
        zb_run(&c->zb, (const uint32_t *)c->ring, c->mask, c->idx, n);
        c->idx += n;
        c->left -= n;
        if (!c->left)
            cmd &= ~2u;
    }
    c->cmd = cmd;
    c->cyc = CYCCNT - t0;
    c->runs++;
    return c->orig;
}
