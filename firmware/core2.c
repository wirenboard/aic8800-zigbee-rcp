/* Two cores. The chip has a third Cortex-M4 that the vendor's firmware leaves in reset (CPU_S0): the same core as the Wi-Fi
 * one, same clock, same bus. Here it does two things, without a break: it takes the samples out of the recorder's ring as
 * soon as a bank is readable, as sums of 5, into a ring of its own; and it searches those for preambles (zb_acq). The bank
 * is there for 0.33 of every 0.41 ms, the copy for 1 ms: a few candidates in a row, which cost time, lose nothing. The
 * Wi-Fi core decodes from the same copy. Everything else stays there: USB, the recorder and its banks, the decoder, the
 * transmitter. The spare core writes no register at all, only its half of c2 and the copy.
 *
 * Every shared word has one writer, no exclusive accesses, no interrupts; the M4 has no data cache. If the spare core
 * does not answer, or stops counting, the Wi-Fi core puts it back into reset and searches by itself.
 *
 * Start: as the vendor's firmware does it for DBG_START_NPC_REQ (lmacfw_rf_8800d80_u02, 0x14DE8E): address of the vector
 * table to 0x40500048, then bit 6 to 0x4050012C. Bit 6 to 0x40500128 = into reset: taken over from how the vendor's patch
 * table starts the Bluetooth core (bit 7), not seen for this one. */
#include "zbdemod.h"
#include "zbacq.h"
#include "core2.h"
#define REG(a) (*(volatile uint32_t *)(a))
#define TICKS REG(0x4032011Cu)
#define S0_VECT REG(0x40500048u)
#define RST_ON REG(0x40500128u)
#define RST_OFF REG(0x4050012Cu)
#define S0_BIT 0x40u
#define DMB() __asm__ volatile("dmb" ::: "memory")
#define DSB() __asm__ volatile("dsb" ::: "memory")
#define RING ((const uint32_t *)0x100000u)
#define NW 32768u

core2_t c2;                                     /* (.bss is not cleared by anybody: c2_start() does it) */
#define STACK_TOP 0x1DF000u                     /* behind the copy, which leaves 3.8 KB; zb_acq needs 1.3 */
static uint32_t vec[16] __attribute__((aligned(512)));
static zb_acq_t aq2;
static zb_sums_t sm;
static uint8_t gains[32];                       /* the AGC's index, one for every 128 sums of the copy */

static void pause(void)
{
    for (uint32_t i = 0; i < 30; i++)           /* 0.5 us off the bus */
        __asm__ volatile("nop");
}

static void __attribute__((noreturn)) fault(void)
{
    for (;;)
        pause();
}

static uint32_t seen;                           /* seq of the posting below */
static uint32_t prun, plo, plim;

static uint32_t posting(void)                   /* 0: it is being changed just now */
{
    const uint32_t s = c2.seq;
    DMB();
    prun = c2.run, plo = c2.lo, plim = c2.lim;
    DMB();
    seen = s;
    return !(s & 1) && c2.seq == s;
}

static void __attribute__((noreturn)) core2_main(void)
{
    uint32_t myrun = 0;
    __asm__ volatile("cpsid i");
    sm.buf = C2_SUMS, sm.mask = C2_NSUMS - 1;
    for (;;) {
        c2.beat++;
        if (!posting()) {
            pause();
            continue;
        }
        if (prun != myrun) {
            myrun = prun;
            c2.srun = 0;
            DMB();
            sm.next = 0;
            c2.slo = c2.sn = 0;
            DMB();
            c2.srun = myrun;
            zb_acq_reset(&aq2, 0);
        }
        const uint32_t s = seen, lim = plim;
        if (plo != lim) {                       /* the copy comes first: the bank will be taken away */
            const zb_sums_t old = sm;
            const uint32_t a = zb_sums_fill(&sm, RING, NW - 1, 2, plo, lim, 128);
            if (a == 2) {                       /* too late, samples are lost */
                const uint32_t n = (plo + 4) / 5;
                sm.next = 5 * n;
                c2.slo = n;
                DMB();
                c2.sn = n;
                continue;
            }
            if (a == 1) {
                const uint32_t g = RING[(2 * (sm.next - 1)) & (NW - 1)] & 15;
                DMB();
                /* was the bank still there when the last sample was read? */
                while (!posting())
                    ;
                if (prun == myrun && plo != plim && (int32_t)(old.next - plo) >= 0)
                    c2.sn = sm.next / 5, gains[(sm.next / 640) & 31] = (uint8_t)g;
                else
                    sm = old;
                continue;
            }
        }
        const uint32_t hi = 5 * c2.sn, n0 = c2.sn - (C2_NSUMS - 200), lo = 5 * ((int32_t)(n0 - c2.slo) > 0 ? n0 : c2.slo);
        const uint32_t a = zb_acq(&aq2, sm.buf, sm.mask, 0, 0, lo, hi, AQ_FLUSH | AQ_STEP);
        if (a == AQ_FOUND) {
            c2.hrun = myrun, c2.pos = aq2.pos, c2.w = aq2.w, c2.ref = aq2.ref, c2.quality = aq2.quality, c2.gain = gains[(aq2.pos / 640) & 31];
            DMB();
            c2.hit++;
            zb_acq_reset(&aq2, (aq2.pos + 4) / 5 * 5);
        }
        c2.mode = aq2.mode;
        DMB();
        if (a == AQ_MORE) {
            c2.done = s;                        /* (after the hit, if there was one) */
            if (c2.seq == s)
                pause();
        }
    }
}

void c2_kill(void)
{
    RST_ON = S0_BIT;
    DSB();
}

uint32_t c2_start(void)
{
    c2_kill();
    for (uint32_t i = 0; i < sizeof c2 / 4; i++)
        ((volatile uint32_t *)&c2)[i] = 0;
    vec[0] = STACK_TOP;
    vec[1] = (uint32_t)core2_main;              /* (a function address has bit 0 set) */
    for (uint32_t i = 2; i < 16; i++)
        vec[i] = (uint32_t)fault;
    DSB();
    S0_VECT = (uint32_t)vec;
    DSB();
    RST_OFF = S0_BIT;
    for (const uint32_t t0 = TICKS; TICKS - t0 < 60u * 200u;)
        if (c2.beat > 2)
            return 1;
    c2_kill();
    return 0;
}

void c2_post(uint32_t run, uint32_t lo, uint32_t lim)
{
    if (c2.run == run && c2.lo == lo && c2.lim == lim)
        return;
    const uint32_t s = c2.seq;
    c2.seq = s + 1;
    DMB();
    c2.run = run, c2.lo = lo, c2.lim = lim;
    DMB();
    c2.seq = s + 2;
}
