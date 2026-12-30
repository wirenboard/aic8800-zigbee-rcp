#include <stdint.h>
uint32_t zb_txbuild(uint32_t *w, const uint8_t *psdu, uint32_t n);
void zb_txframe(const uint32_t *w, uint32_t nsym, uint32_t delay, uint32_t settle, uint32_t dev, uint32_t *t);
void zb_txchips(const uint32_t *words, uint32_t nchips, uint32_t delay, const uint32_t *par);

/* ---- RCP: MAC loop on the chip (rcp_loop, stub command 0x400) ---- */
typedef struct {
    uint32_t flags;         /* +0   bit0 promiscuous (no filter, no ACK), bit2 search on 4-sample means (the loop sets use bit 28 to match),
                                    bit3 engine in the paired 40 Mwords/s mode (control 0x01; also set use bit 27),
                                    bit4 stop the engine when a burst of 0.45-1.5 ms ends on air,
                                    bits 8..15 margin added to the ACK turnaround, units of 4 us; bits 16..23 time to keep
                                    listening after a transmission before returning, units of 100 us;
                                    bit 24 the aligned capture stays at 20 Msps; bit 26 hold the AGC while transmitting;
                                    bit 25 with bit 2: no 4-sample means in the aligned capture (CPU time of its first bank);
                                    bit5 restart the engine (paired mode) at a burst onset and stop it at the burst end:
                                    ACK in time for short frames (see rcp_loop) */
    uint32_t pan;           /* +4   our PAN ID */
    uint32_t saddr;         /* +8   our short address */
    uint8_t laddr[8];       /* +12  our extended address, as on air (least significant octet first) */
    uint32_t tx_len;        /* +20  PSDU octets without FCS to transmit; 0 = nothing. The chip does not clear it */
    uint32_t tx_flags;      /* +24  bit0 CSMA-CA, bits 8..15 max frame retries, bits 16..23 max CSMA backoffs */
    uint32_t tx_status;     /* +28  written by the chip: bit31 done, bits 0..7 Spinel status (0 ok, 17 no ack, 18 CCA failure),
                                    bit 8 the ACK had frame pending set.
                                    The host writes +20 .. +32+len in one block: request and status reset together */
    uint8_t tx_psdu[128];   /* +32 */
    uint32_t stat[8];       /* +160 0 ACKs sent, 1 frames filtered out, 2 transmissions, 3 CCA busy, 4 ACK lateness of the
                                    last ACK (ticks after end + 192 us), 5 frames decoded, 6 engine starts, 7 frame-end stops */
    uint32_t pend;          /* +192 0, or the address of a firmware word that is non-zero while a host message waits
                                    to be handled (0x183DC4 in lmacfw_rf_8800d80_u02: head of the pending list;
                                    found with stub command 0x801, pendscan.py chg). The loop then returns as soon
                                    as it can, so calls may be long and the chip is rarely away */
    uint32_t dbg[8];        /* +196 aligned capture: 0 onsets, 1 burst too short, 2 no sync in 0.6 ms, 3 burst-end stops,
                                    4 frames decoded in aligned runs, 5 in unaligned runs, 6 generation of the
                                    output buffer, 7 mask field of the last trigger = generation << 16 | bytes the host
                                    has read (arg3 bit 2, see rcp_loop) */
    uint32_t txw[272];      /* +228 symbol words of the frame to transmit */
    uint32_t ackw[24];      /*      symbol words of the ACK */
    uint32_t fe[512];       /*      5 Msps copy for the search */
    uint32_t sm_n;          /* +3460 source match (written by the host): 0 = off - a Data Request is acknowledged with frame
                             * pending = 1 (an RCP without the table); else 1 + entries in sm[]: frame pending only for a
                             * short source address in the list (and always for an extended one) */
    uint16_t sm[16];        /* +3464 */
} rcp_t;
struct cb_s;
void rcp_loop(void *cb);
