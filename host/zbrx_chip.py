#!/usr/bin/env python3
"""AIC8800D80 (lmacfw_rf, PID 8d81) chip control for 802.15.4 reception through the debug I/Q dump.
Python 3 stdlib only (uses aicusb.py). RX only, RAM / register writes only.

What it changes on the chip (all of it is undone by Chip.restore(), also `zbrx_chip.py restore`):
  * RAM 0x14C390/0x14C394  - SET_RX 2.4G frequency base (addw constant), gives 1 MHz tuning steps
  * RAM 0x130DC8           - clamp in the message-to-host path (128 -> full length): DBG_MEM_BLOCK_READ returns
                             1024 valid bytes per message instead of 120 (ring read 0.7 s -> 0.1 s)
  * 0x40500034, 0x4034404C, 0x40344070, 0x4034205C, 0x4033B300, RF gain table 0x40346000.. - narrow-band
    receiver mode 10 / 5 MHz; halves / quarters every clock after the ADC,
    including the dump writer: 0x361 gives 20 / 10 / 5 Msample/s, ring = 1.64 / 3.28 / 6.55 ms
  * 0x40330800, 0x40342000, 0x4034202C, 0x40342004 - dump registers
The original values are stored in zbrx_state.json next to this file BEFORE the first write, so that a later
`zbrx_chip.py restore` can undo everything even after a crash of the tool.

CLI:  zbrx_chip.py restore [home_chan]     undo everything, SET_RX home_chan (default 52)
      zbrx_chip.py status                  print the relevant registers
"""
import json, os, signal, struct, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from aicusb import Aic

R800, R2C, R000, R004, R228 = 0x40330800, 0x4034202C, 0x40342000, 0x40342004, 0x40342228
RING, NW = 0x100000, 0x8000
P_BASE0, P_BASE1, P_CLAMP = 0x14C390, 0x14C394, 0x130DC8
ORIG = {P_BASE0: 0xF6030386, P_BASE1: 0xF8AD1367, P_CLAMP: 0xF1072280}     # lmacfw_rf_8800d80_u02 image
CLAMP_PATCHED = 0xF107BF00                                                # "movcs r2,#128" -> nop
R_CLK, R_4C, R_ADC, R_5C, R_B300, R_TABEN, R_TAB = (0x40500034, 0x4034404C, 0x40344070, 0x4034205C,
                                                    0x4033B300, 0x40344094, 0x40346000)
R_GAIN = 0x40344258            # live RF gain word, (changes when the AGC backs off)
# bw: (0x40500034, 0x4034404C[27:25], gain table in fw RAM, ADC clock divider multiplier, 0x4033B300, 0x4034205C OR)
BWTAB = {20: (0x1F, 0x08000000, 0x15B66C, 1, 0x0C, 0), 10: (0x1D, 0x04000000, 0x15B52C, 2, 0x0C, 0),
         5: (0x19, 0x02000000, 0x15B8EC, 4, 0x11, 3)}
STATE = os.path.join(HERE, "zbrx_state.json")
SAVE_REGS = (P_BASE0, P_BASE1, P_CLAMP, R800, R2C, R000, R_5C)


class Chip:
    def __init__(self, home_chan=52):
        self.d = Aic()
        if self.d.pid != "8d81":
            self.d.close()
            raise SystemExit("AIC stick PID is %s, need 8d81 (RF firmware running): run aicboot.py" % self.d.pid)
        self.home = home_chan
        self.bw = 20
        self.fs = 20.0
        self.ctl = 0x361

    # ---- state ----
    def save_state(self):
        """remember the registers we are going to touch; keeps an existing file (earlier crash) untouched"""
        if os.path.exists(STATE):
            return
        st = {"%08x" % a: self.d.r32(a) for a in SAVE_REGS}
        st["home_chan"] = self.home
        for a, v in ORIG.items():           # never store an already-patched value as "original"
            if a != P_CLAMP and st["%08x" % a] != v:
                print("# warning: %08x = %08x, expected %08x; will restore the expected value" % (a, st["%08x" % a], v),
                      file=sys.stderr)
            st["%08x" % a] = v
        json.dump(st, open(STATE, "w"))

    def restore(self):
        d = self.d
        try:
            st = json.load(open(STATE))
        except (OSError, ValueError):
            st = {}
        d.w32(R004, 0)
        self.set_bw(20)
        if "%08x" % R_5C in st:
            d.w32(R_5C, st["%08x" % R_5C])
        for a in (R800, R2C, R000):
            if "%08x" % a in st:
                d.w32(a, st["%08x" % a])
        d.w32(P_BASE0, ORIG[P_BASE0]); d.w32(P_BASE1, ORIG[P_BASE1])
        d.rftest(5); d.rftest(3, bytes([st.get("home_chan", self.home), 0]))
        d.w32(P_CLAMP, ORIG[P_CLAMP]); d.blk = 120
        if os.path.exists(STATE):
            os.remove(STATE)

    def close(self):
        self.d.close()

    # ---- setup ----
    def fast_read(self, on=True):
        self.d.w32(P_CLAMP, CLAMP_PATCHED if on else ORIG[P_CLAMP])
        self.d.blk = 1024 if on else 120

    def tune(self, freq_mhz):
        """2.4G path: SET_RX computes 5*chan + base; patch base so that chan 1 gives freq_mhz"""
        d = self.d
        base = freq_mhz - 5
        if not 2340 <= freq_mhz <= 2945:
            raise ValueError("frequency outside the measured VCO range 2345..2945 MHz")
        d.w32(P_BASE0, (ORIG[P_BASE0] & 0xFFFF) | ((0xF203 | (((base >> 11) & 1) << 10)) << 16))
        d.w32(P_BASE1, (ORIG[P_BASE1] & 0xFFFF0000) | ((base >> 8) & 7) << 12 | 3 << 8 | (base & 0xFF))
        d.rftest(5); d.rftest(3, bytes([1, 0]))
        time.sleep(0.2)
        self.bw = 20; self.fs = 20.0

    def _gain_table(self, src):
        """RF gain table: 16 entries x 5 words -> 0x40346000 + 0x20*i"""
        d = self.d
        tab = struct.unpack("<80I", d.block_read(src, 320))
        v = d.r32(R_TABEN)
        for clr, st in ((0x10, 0), (0x20, 0), (0, 0x40), (0, 0x10)):
            v = (v & ~clr) | st; d.w32(R_TABEN, v)
        for i in range(16):
            for j in range(5):
                d.w32(R_TAB + 0x20 * i + 4 * j, tab[5 * i + j])
        for clr, st in ((0x40, 0), (0x10, 0), (0, 0x20), (0, 0x10)):
            v = (v & ~clr) | st; d.w32(R_TABEN, v)

    def set_bw(self, bw):
        """receiver bandwidth 20 / 10 / 5 MHz (2.4G); the dump rate at ctl 0x361 becomes 20 / 10 / 5 Msps"""
        d = self.d
        clk, f4c, src, mul, b300, r5c = BWTAB[bw]
        if r5c:
            d.w32(R_5C, d.r32(R_5C) | r5c)
        d.w32(R_CLK, clk)                    # bit 4 is a load strobe: without it the divider is not updated
        d.w32(R_4C, (d.r32(R_4C) & 0xF1FFFFFF) | f4c)
        self._gain_table(src)
        div = (d.r32(0x15833C) & 0xFFFF) * mul
        d.w32(R_ADC, (d.r32(R_ADC) & 0xFFC01FFF) | (div & 0x1FF) << 13)
        d.w32(R_B300, b300)
        self.bw = bw; self.fs = float(bw)

    # ---- dump ----
    def dump_prepare(self):
        d = self.d
        o2c = d.r32(R2C)
        d.w32(R800, 0x10000002)
        d.w32(R2C, (o2c & 0xFFFFFF00) | (o2c & 0x70))
        d.w32(R000, 0x44F10010)             # rxiq tap
        d.w32(R004, 0)

    def dump_start(self):
        """start; needs R004 == 0 before (bit 0 must see a 0 -> 1 edge: 0x369 -> 0x361 does not restart, measured).
        The writer starts at ring word 0. Returns perf_counter() before / after the start write."""
        ta = time.perf_counter()
        self.d.w32(R004, self.ctl)
        return ta, time.perf_counter()

    def dump_release(self):
        """R004 = 0: gives the ring RAM back to the CPU. Until then block reads of the ring return one frozen
        word (measured), even after the stop bit."""
        self.d.w32(R004, 0)

    def dump_stop(self):
        """stop, release; returns index of the last written word"""
        self.d.w32(R004, self.ctl | 8)
        e = self.pointer()
        self.dump_release()
        return e

    def pointer(self):
        """index of the last written word (valid after the stop write)"""
        for _ in range(20):
            e = self.d.r32(R228)
            if not e & 0x80000000:
                return e & 0x7FFF
        raise RuntimeError("dump did not stop")

    def read_words(self, start, n):
        """n ring words starting at word index start (wraps); returns bytes"""
        start %= NW
        if start + n <= NW:
            return self.d.block_read(RING + 4 * start, 4 * n)
        k = NW - start
        return self.d.block_read(RING + 4 * start, 4 * k) + self.d.block_read(RING, 4 * (n - k))

    def read_ring(self, end):
        """whole ring, oldest sample first"""
        return self.read_words(end + 1, NW)


def install_signals():
    """make SIGTERM / SIGHUP raise SystemExit so that `finally:` blocks run (timeout(1) sends SIGTERM)"""
    def h(sig, frm):
        raise SystemExit("signal %d" % sig)
    for s in (signal.SIGTERM, signal.SIGHUP):
        signal.signal(s, h)


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else ""
    if cmd == "restore":
        c = Chip(int(sys.argv[2]) if len(sys.argv) > 2 else 52)
        c.restore(); c.close()
        print("restored; SET_RX chan %d" % c.home)
    elif cmd == "status":
        c = Chip()
        for a in (P_BASE0, P_BASE1, P_CLAMP, R_CLK, R_4C, R_ADC, R_5C, R_B300, R800, R2C, R000, R004, 0x40342010):
            print("%08x: %08x%s" % (a, c.d.r32(a), ("  (image: %08x)" % ORIG[a]) if a in ORIG else ""))
        print("state file:", "present" if os.path.exists(STATE) else "absent")
        c.close()
    else:
        raise SystemExit(__doc__)
