/* control block of the resident demodulator (lmacfw_rf_8800d80_u02), shared with the host tool rxdemod.py */
#include "zbdemod.h"
typedef struct {
    uint32_t cmd;       /* +0   host: bit0 reset the demodulator, bit1 process (cleared by the stub when left == 0);
                           0x10 spin, 0x20 dump calibration - see stub_main.c */
    uint32_t next;      /* +4   handler to continue with when cmd == 0 (previous hook owner: firmware or TX player) */
    uint32_t orig;      /* +8   firmware handler, used after our own work */
    uint32_t runs;      /* +12  calls that did work */
    uint32_t ring;      /* +16  ring base address */
    uint32_t mask;      /* +20  ring length in words - 1 */
    uint32_t idx;       /* +24  next word index, advanced by the stub */
    uint32_t left;      /* +28  words still to process, decremented by the stub */
    uint32_t chunk;     /* +32  max words per call */
    uint32_t trig;      /* +36  scratch target of the triggering DBG_MEM_MASK_WRITE */
    uint32_t cyc;       /* +40  DWT CYCCNT spent in the last call (0 if the counter is not running) */
    uint32_t rsvd;      /* +44 */
    uint32_t arg[4];    /* +48  command arguments */
    uint32_t res[8];    /* +64  command results */
    zb_t zb;            /* +96 */
} cb_t;
