#!/usr/bin/env python3
"""stub command 0x400 (rcp_loop, the MAC loop of the RCP) under unicorn, with a model of the chip around it:
timer, dump engine (20 Msps and paired mode, two banks, ownership, pipeline, orderly stop), the live receive-path
register, the transmit path (takes time, nothing else) and the host (calls, pause between calls, c->rsvd resume).
The air is synthetic: 802.15.4 frames (MSK, 20 Msps) at random moments over idle noise, with an AGC modelled on the
recordings (see "air model" below).  Prints which frames were lost and what the loop was doing
around each of them, and the time from the end of every frame to the first chip of its ACK.

   emu_rcp.py [dir=../firmware/build] [flags=32] [n=100] [seed=1] [len=12] [period=10] [maxt=50] [away=0.3] [pskip=8]
              [margin=40] [dips=150] [amp=180] [cfo=30] [idleg=14] [dipg=12] [agc=strong|over] [eng=lag|lead]
              [unowned=drop|write] [const=0] [mhz=240] [cpi=1.3] [app=1] [v=0|1|2|3] [promisc=0] [trace=..]
              [zb.<field>=..] [json=file] [dump=file] [noise=45] [snr=dB]
 dir     directory with stub.bin, stub.elf, stub.base, offs.json (what `make -C firmware` produces)
 flags   rcp_t.flags without the ACK margin (32 = aligned capture, 0 = plain 20 Msps reading, 8 = paired mode)
 n       frames;  len = PSDU octets with FCS (5..127; "5-127" = random per frame; 12 = the test frame 61 88 ..)
 period  mean ms between frame starts (uniformly +-40 %; the phase against banks and calls is random anyway)
 maxt    ms per call (arg0);  away = ms the host is away between two calls ("0.2-1.5" = uniform range)
 dips    idle AGC dips per second (gain index dipg for 14.5 us; they are the false burst onsets)
 agc     strong: gain 14 -> 6 after 2..10 us of clipping, as most recorded frames;  over: 6 for 7 us (signal gone),
         then 10 (the weaker recorded frames)
 eng     lag:  the word of ring position p is written at start + 3 p ticks and holds the air of 643 samples
               earlier; an orderly stop writes 643 more samples (32 us)
         lead: the pointer is 643 samples ahead from the start (the first 643 are written at once); a stop
               takes 32 us but writes nothing more.  Both give "pointer = ticks / 3 + 643" after a stop.
 unowned what the engine does with words that fall into a bank the CPU owns: drop (default) or write
 mhz     core clock (240); the timer runs at 60 MHz
 cpi     cycles per instruction (1.3); cpi=0: the cycle model of emu_core.py, which gives about 1.6 (the ACK of
         an aligned capture is then ready 50 us later than the chip was seen to have it)
 app     1 (default with host=): arg3 = 2 | 4, records appended, the trigger tells what the host has read;
         0 (default without host=): arg3 = 1 | 2, every call empties the output.  app=1 without host= sends a
         mask that is one call behind: with a frame in every call the 960-byte output is never emptied and
         overflows (frames then vanish after the sync) - an artefact of that combination, do not use it
 host    host=4-7: the exchange of rcpd.py loop_app. One trigger is always queued in the firmware behind the
         running call (rcp_t.pend is modelled); the host thread reacts to a call return after this many ms: it
         reads the output and sends two triggers. `away` is then the time from a return to the start of the
         queued call (0.05). Without host=: every call starts `away` ms after the previous one returned
 resume  0: arg3 without bit 1 (the engine is stopped at the end of every call and restarted in the next one)
 trace   trace=zb_run,zb_fdec,...: print every entry of these functions and every engine control write
 noise   idle noise, RMS of I + jQ in LSB (45), white over the 20 MHz
 snr     weak frames instead of the strong ones: the gain index stays at the idle value, the noise goes on under the
         frame; snr = signal / noise in the 2 MHz channel, dB (= the ratio over the full 20 MHz band + 10 dB).
         Such frames do not move the AGC: with flags=32 they are received by the 20 Msps reader, not by an
         aligned capture. Front-end comparison: flags=0 against flags=4 (rcp_t.flags bit 2)
 core2   ok (default), nostart, hang: how the spare core behaves (flags bits 1 and 6 use it);  cpi2: its cycles per
         instruction (default: cpi)
 maxlost exit with status 1 if more frames than this were lost, or if the ACKs are missing or late (for CI)
 dump=f  write 30 ms of the air (20 Msps words) to f and exit (for host20)
The numbers at the end: frames received / lost, engine (re)starts, reads of an engine-owned bank, engine words
that fell into a CPU-owned bank, counters of rcp_t, ACK timing.
Needs numpy, unicorn and arm-none-eabi-objdump / nm.  About 30 x slower than real time."""
import bisect, ctypes, json, os, re, struct, subprocess, sys
import numpy as np
from unicorn import *
from unicorn.arm_const import *

HERE = os.path.dirname(os.path.abspath(__file__))
kw = dict(a.split("=", 1) for a in sys.argv[1:] if "=" in a)
D = os.path.join(HERE, kw.get("dir", "../firmware/build"))
FLAGS = int(kw.get("flags", "32"), 0)
NFR, SEED = int(kw.get("n", 100)), int(kw.get("seed", 1))
LENS = [int(x) for x in kw.get("len", "12").split("-")]
PERIOD, MAXT = float(kw.get("period", 10)), float(kw.get("maxt", 50))
AWAY = [float(x) for x in kw.get("away", "0.3").split("-")]
PSKIP, MARGIN = int(kw.get("pskip", 8)), int(kw.get("margin", 40))
DIPS, AMP, CFO = float(kw.get("dips", 150)), float(kw.get("amp", 180)), float(kw.get("cfo", 30))
IDLEG, DIPG, AGC = int(kw.get("idleg", 14)), int(kw.get("dipg", 12)), kw.get("agc", "strong")
ENG, UNOWNED, CONST = kw.get("eng", "lag"), kw.get("unowned", "drop"), int(kw.get("const", "0"), 0)
MHZ, V = float(kw.get("mhz", 240)), int(kw.get("v", 1))
NOISE = float(kw.get("noise", 45))
PROMISC = int(kw.get("promisc", 0))
SNR = float(kw["snr"]) if "snr" in kw else None
POFF, NW = 643, 32768
US = 60                                           # timer ticks per microsecond
CTL, PTR, TICKS, LIVE = 0x40342004, 0x40342228, 0x4032011C, 0x40342238
RING, ORIG = 0x100000, 0x0014E1FD

# ------------------------------------------------ air model ------------------------------------------------
# Sample n of the air is the receive-path output at timer tick 3 n. What the recordings show :
# idle gain index 13..15, noise 40..90; a strong frame clips at the idle gain for 2..10 us, then the index is 6 for
# the whole frame and the amplitude creeps from 80 to 200 in the first 10 us; after the last chip the index stays 6
# for about 20 us (samples 1..2), then it is 11 for 12..290 us (samples about 5), then idle again. Some bursts show
# 6 for 146 samples with nothing in them and then 8..11. Idle dips: index 11/12 for 290 samples.
CHIPW = [0x744ac39b, 0x44ac39b7, 0x4ac39b74, 0xac39b744, 0xc39b744a, 0x39b744ac, 0x9b744ac3, 0xb744ac39,
         0xdee06931, 0xee06931d, 0xe06931de, 0x06931dee, 0x6931dee0, 0x931dee06, 0x31dee069, 0x1dee0693]
TAILS = [1894, 282, 790, 522, 346, 1806, 1886, 2242, 234, 310, 310, 1538, 238, 326, 1392, 994, 234, 234, 234, 588,
         238, 826, 258, 5862, 1922, 1094, 290, 5442, 242, 256, 234, 610, 3662, 234, 238, 290, 234, 240, 464, 258]


def crc16(d):
    c = 0
    for b in d:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ 0x8408 if c & 1 else c >> 1
    return c


def freq_bits(psdu):
    """frequency sign per chip interval of the PPDU (rcp.c, sym()): 1 = +deviation"""
    octs = bytes([0, 0, 0, 0, 0xA7, len(psdu)]) + bytes(psdu)
    prev, out = 0, []
    for o in octs:
        for s in (o & 15, o >> 4):
            c = CHIPW[s]
            w = ((c ^ ((c << 1 | prev) & 0xFFFFFFFF)) ^ 0xAAAAAAAA) & 0xFFFFFFFF
            prev = c >> 31
            out.extend((w >> k) & 1 for k in range(32))
    return np.array(out, dtype=np.int8)


def pack(i, q, g):
    i = np.clip(np.rint(i), -2047, 2047).astype(np.int32)
    q = np.clip(np.rint(q), -2047, 2047).astype(np.int32)
    return ((i & 0xFFF).astype(np.uint32) << 20) | ((q & 0xFFF).astype(np.uint32) << 4) | np.asarray(g, dtype=np.uint32)


def frame_words(psdu, rng):
    """-> (words, samples of the frame itself): the frame with its AGC lead-in and tail"""
    fb = freq_bits(psdu)
    n = len(fb) * 10
    frac = rng.random()
    t = (np.arange(n + 1) + frac) / 10.0                    # in chips
    k = np.minimum(t.astype(int), len(fb) - 1)
    sgn = 2.0 * fb - 1.0
    cum = np.concatenate(([0.0], np.cumsum(sgn)))
    ph = (np.pi / 2) * (cum[k] + sgn[k] * (t - k)) + 2 * np.pi * rng.random()
    cfo = rng.uniform(-CFO, CFO) * 1e3
    z = np.exp(1j * (ph[:n] + 2 * np.pi * cfo * np.arange(n) / 20e6))
    g = np.full(n, 6, dtype=np.uint32)
    env = np.empty(n)
    nz = lambda m, s: (rng.normal(0, s, m) + 1j * rng.normal(0, s, m))
    if SNR is not None:                                     # weak frame: nothing but the signal added to the idle noise
        x = z * NOISE * np.sqrt(10 ** (SNR / 10) * 0.1) + nz(n, NOISE / 1.41)
        return pack(x.real, x.imag, np.full(n, IDLEG, dtype=np.uint32)), n
    if AGC == "over":
        lead, dead = int(rng.integers(44, 80)), 146
        env[:lead] = AMP * 16
        env[lead:lead + dead] = 0
        env[lead + dead:] = AMP
        g[:lead] = IDLEG
        g[lead + dead:] = 10
        x = z * env + nz(n, 3)
        x[:lead] += nz(lead, NOISE / 1.41)
    else:
        lead = int(rng.choice([44, 50, 57, 62, 68, 68, 69, 70, 72, 75, 78, 90, 130, 150, 190, 198]))
        env[:lead] = AMP * 40
        m = np.arange(n - lead)
        env[lead:] = AMP * (0.42 + 0.58 * (1 - np.exp(-m / 110.0)))
        g[:lead] = IDLEG
        x = z * env + nz(n, 1)
        x[:lead] += nz(lead, NOISE / 1.41)
    xi, xq = np.clip(x.real, -1975, 1975), np.clip(x.imag, -1975, 1975)
    hold, tail = int(rng.integers(300, 500)), int(rng.choice(TAILS))
    t1, t2 = nz(hold, 1.0), nz(tail, 3.5)
    w = np.concatenate((pack(xi, xq, g), pack(t1.real, t1.imag, np.full(hold, g[-1])), pack(t2.real, t2.imag, np.full(tail, 11))))
    return w, n


class Air:
    CH = 4096

    def __init__(self, seed):
        self.seed = seed
        self.ev = []                                # (first sample, words), sorted, not overlapping
        self.starts = []
        self.cache = {}

    def add(self, n0, words):
        self.ev.append((n0, words))

    def done(self):
        self.ev.sort(key=lambda e: e[0])
        self.starts = [e[0] for e in self.ev]

    def chunk(self, c):
        w = self.cache.get(c)
        if w is None:
            rng = np.random.default_rng([self.seed, c])
            s = NOISE / 1.41
            w = pack(rng.normal(0, s, self.CH), rng.normal(0, s, self.CH), np.full(self.CH, IDLEG))
            a, b = c * self.CH, (c + 1) * self.CH
            i = max(0, bisect.bisect_right(self.starts, a) - 1)
            while i < len(self.ev) and self.ev[i][0] < b:
                n0, ew = self.ev[i]
                lo, hi = max(a, n0), min(b, n0 + len(ew))
                if lo < hi:
                    w[lo - a:hi - a] = ew[lo - n0:hi - n0]
                i += 1
            if len(self.cache) > 256:
                self.cache.clear()
            self.cache[c] = w
        return w

    def get(self, n0, n):
        out = np.empty(n, dtype=np.uint32)
        o = 0
        while o < n:
            c, k = divmod(n0 + o, self.CH)
            m = min(n - o, self.CH - k)
            out[o:o + m] = self.chunk(c)[k:k + m]
            o += m
        return out

    def at(self, n):
        c, k = divmod(n, self.CH)
        return int(self.chunk(c)[k])


def psdu_of(seq, ln, rng):
    """the test frame (data, ACK request, PAN 0x1a62, to 0x0000 from 0x1234) cut or padded to ln octets with FCS.
    9 and 10 octets: no source address, still acknowledged. Below 9 there is no room for an address: such frames
    pass only the promiscuous filter (promisc=1) and get no ACK"""
    p = bytes([0x61, 0x88, seq & 0xFF, 0x62, 0x1a, 0x00, 0x00, 0x34, 0x12])
    if ln < 9:
        p = bytes([0x01, 0x00, seq & 0xFF] + [0x55] * (ln - 5))
    elif ln < 11:
        p = p[:ln - 2]
    else:
        p += bytes([0x41]) if ln == 12 else bytes(rng.integers(0, 256, ln - 11, dtype=np.uint8).tolist())
    c = crc16(p)
    return p + bytes([c & 0xFF, c >> 8])


def build_air():
    rng = np.random.default_rng(SEED)
    air = Air(SEED)
    frames = []
    t = 3.0 + rng.uniform(0, PERIOD)
    busy = []
    for i in range(NFR):
        ln = LENS[0] if len(LENS) == 1 else int(rng.integers(LENS[0], LENS[1] + 1))
        psdu = psdu_of(i + 1, ln, rng)
        w, n = frame_words(psdu, rng)
        n0 = int(t * 20e3)
        air.add(n0, w)
        frames.append(dict(i=i, n0=n0, n1=n0 + n, psdu=psdu, got=0, ack=None))
        busy.append((n0 - 2000, n0 + len(w) + 2000))
        t += max(PERIOD * rng.uniform(0.6, 1.4), (len(w) + 60000) / 20e3 if PERIOD < 6 else 0)
    total = t + 3.0
    k = rng.poisson(DIPS * total / 1e3)
    bs = [b[0] for b in busy]
    nd = []
    for n0 in sorted(rng.integers(1000, int(total * 20e3), k).tolist()):
        j = bisect.bisect_right(bs, n0 + 300) - 1
        if (j >= 0 and n0 < busy[j][1]) or (nd and n0 < nd[-1] + 600):
            continue
        z = rng.normal(0, 3.5, 290) + 1j * rng.normal(0, 3.5, 290)
        air.add(n0, pack(z.real, z.imag, np.full(290, DIPG)))
        nd.append(n0)
    air.done()
    return air, frames, total, nd


air, frames, TOTAL, dips = build_air()
if "dump" in kw:
    air.get(0, 600000).tofile(kw["dump"])
    print("frames:", [(f["n0"], f["n1"], f["psdu"].hex()) for f in frames if f["n1"] < 600000])
    sys.exit(0)

# ------------------------------------------------ the stub ------------------------------------------------
BASE = int(open(os.path.join(D, "stub.base")).read(), 16)
OFFS = json.load(open(os.path.join(D, "offs.json")))
CODE = open(os.path.join(D, "stub.bin"), "rb").read()
ELF = os.path.join(D, "stub.elf")
sym = {}
for l in subprocess.run(["arm-none-eabi-nm", ELF], capture_output=True, text=True).stdout.splitlines():
    p = l.split()
    if len(p) == 3:
        sym[p[2]] = int(p[0], 16) & ~1
CB = sym["cb"]
TRACE = {sym[n]: n for n in kw.get("trace", "").split(",") if n}
PARAM = 0x1F1000                                            # parameters of the trigger message: address, mask, value
PEND = PARAM + 32                                           # stands for the firmware's list of waiting host messages
HOST = [float(x) for x in kw["host"].split("-")] if "host" in kw else None
queue = []                                                  # host=..: mask fields of the triggers queued in the firmware
host_due = [None]                                           # ... and when the host thread acts on the last event
RCP, OUT, OUTCAP = BASE - 0x40000, CB + 0x400, 1024      # layout.json of rxdemod/Makefile
ins = {}                                                    # address -> (size, cycles), model of emu_core.py
for l in subprocess.run(["arm-none-eabi-objdump", "-d", ELF], capture_output=True, text=True).stdout.splitlines():
    m = re.match(r"\s*([0-9a-f]+):\s+((?:[0-9a-f]{4} ?){1,2})\s*\t(\S+)\s*(.*)", l)
    if not m or m.group(3).startswith("."):
        continue
    a, size, mn, ops = int(m.group(1), 16), 2 * len(m.group(2).split()), m.group(3).split(".")[0], m.group(4)
    if re.match(r"(ldrd|strd)", mn):
        c = 3
    elif re.match(r"(ldr|str)", mn):
        c = 2
    elif re.match(r"(push|pop|ldm|stm)", mn):
        regs = ops[ops.index("{") + 1:ops.index("}")].split(",")
        c = 1 + sum((int(r.split("-")[1].strip()[1:]) - int(r.split("-")[0].strip()[1:]) + 1) if "-" in r else 1 for r in regs)
    elif mn.startswith("tb"):
        c = 2
    else:
        c = 1
    ins[a] = (size, c)

u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
ram = (ctypes.c_uint8 * 0x100000)()                         # one RAM for both cores
u.mem_map_ptr(0x100000, 0x100000, UC_PROT_ALL, ctypes.addressof(ram))
u.mem_map(0x40300000, 0x100000)
u.mem_map(0x40500000, 0x1000)
u.mem_map(0xE0000000, 0x10000)
u.mem_write(BASE, CODE)
w32 = lambda a, v: u.mem_write(a, struct.pack("<I", v & 0xFFFFFFFF))
r32 = lambda a: struct.unpack("<I", u.mem_read(a, 4))[0]

cyc = [0, 0.0, 0]                                           # cycles, extra ticks (host away, transmissions), instructions
bcost = {}
prev_end = [0]
TPC = 60.0 / MHZ
stop_reason = [None]
TXCHIPS = sym["zb_txchips"]


def on_block(uc, addr, size, d):
    v = bcost.get(addr)
    if v is None:
        a, c, k = addr, 0, 0
        while a < addr + size and a in ins:
            c += ins[a][1]
            k += 1
            a += ins[a][0]
        v = bcost[addr] = (c, k)
    cyc[0] += v[0] + (2 if prev_end[0] != addr else 0)
    cyc[2] += v[1]
    prev_end[0] = addr + size
    if C2.on and ticks() - C2.t > 60:
        C2.run(ticks())
    if addr in TRACE:                                       # trace=zb_run,zb_fdec,...: entry time and arguments
        sp = uc.reg_read(UC_ARM_REG_SP)
        print("T %.1f us %s r1=%x r2=%x r3=%d sp0=%d state=%d nsamp=%d fd_pos=%d" % (
            ticks() / US, TRACE[addr], uc.reg_read(UC_ARM_REG_R1), uc.reg_read(UC_ARM_REG_R2), uc.reg_read(UC_ARM_REG_R3),
            struct.unpack("<I", uc.mem_read(sp, 4))[0], r32(CB + OFFS["zb.state"]), r32(CB + OFFS["zb.nsamp"]), r32(CB + OFFS["zb.fd_pos"])), file=sys.stderr)
    if addr == TXCHIPS:
        stop_reason[0] = "tx"
        uc.emu_stop()
    elif not BASE <= addr < BASE + len(CODE):
        stop_reason[0] = "ret"
        uc.emu_stop()


CPI = float(kw.get("cpi", 1.3))                             # 0: the cycle model of emu_core.py (about 1.6 per instruction)
ticks = (lambda: int(cyc[2] * CPI * TPC + cyc[1])) if CPI else (lambda: int(cyc[0] * TPC + cyc[1]))
events = []                                                 # (tick, what, ...): engine and host events for the reports


def unit(f):
    """for hooks on memory: when one is called by a load or store inside an IT block, unicorn leaves the IT state set, and
    the next block may skip its first instructions. Clear it"""
    def g(uc, *a):
        f(uc, *a)
        p = uc.reg_read(UC_ARM_REG_XPSR)
        if p & 0x0600FC00:
            uc.reg_write(UC_ARM_REG_XPSR, p & ~0x0600FC00)
    return g


class Core2:
    """the spare core: same RAM, own registers; reads the ring, touches no register of the chip. It follows the first
    core in steps of about 1 us. core2=nostart: stays in reset; core2=hang: stops for good after half of the run"""
    def __init__(self):
        self.on = False
        self.t = self.pc = self.starts = self.viol = self.ins = self.idle = 0
        self.mode = kw.get("core2", "ok")
        self.cpi = float(kw.get("cpi2", CPI or 1.6))
        c = self.u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        c.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        c.mem_map_ptr(0x100000, 0x100000, UC_PROT_ALL, ctypes.addressof(ram))
        c.hook_add(UC_HOOK_BLOCK, self.block)
        c.hook_add(UC_HOOK_MEM_READ, unit(self.read), begin=RING, end=RING + 4 * NW - 1)

    def block(self, uc, addr, size, d):
        if self.t >= self.goal:
            self.pc = addr | 1
            uc.emu_stop()
            return
        v = bcost.get(addr)
        if v is None:
            a, c, k = addr, 0, 0
            while a < addr + size and a in ins:
                c += ins[a][1]; k += 1; a += ins[a][0]
            v = bcost[addr] = (c, k)
        self.ins += v[1]
        self.t += v[1] * self.cpi * TPC

    def read(self, uc, acc, addr, size, value, d):
        if E.active and E.ctl & (0x100 << ((addr - RING) >> 16)):
            self.viol += 1

    def reset(self, on):
        if on and not self.on and self.mode != "nostart":
            sp, pc = struct.unpack("<2I", u.mem_read(r32(0x40500048), 8))
            self.u.reg_write(UC_ARM_REG_SP, sp)
            self.pc, self.t, self.on = pc, ticks(), True
            self.starts += 1
        elif not on:
            self.on = False

    def run(self, t):
        if self.mode == "hang" and t > TOTAL * 30e3:                # (TOTAL in ms, 60 ticks per us)
            self.on = False
            return
        self.goal = t
        self.u.emu_start(self.pc, 0)


C2 = Core2()


class Engine:
    """mirror = what the engine has really written; the CPU sees a bank of it only while the engine does not own it"""
    def __init__(self):
        self.mirror = np.zeros(NW, dtype=np.uint32)
        self.active = False         # control word non-zero since the last start
        self.run = False            # writing
        self.ctl = 0
        self.ts = self.n = self.a0 = 0
        self.stop_end = self.busy_end = None
        self.W = 1
        self.starts = self.viol_r = self.viol_w = 0
        self.viol_first = None
        self.vis = [None, None]

    def phys(self, t):
        if self.stop_end is not None and t > self.stop_end:
            t = self.stop_end
        return (t - self.ts) // 3 + (POFF if ENG == "lead" else 0)

    def advance(self, t):
        if not self.run:
            return
        n1 = self.phys(t)
        if n1 > self.n:
            ring = NW // self.W
            j = max(self.n, n1 - ring)
            wrote = False
            while j < n1:
                idx = j % ring
                seg = min(n1 - j, ring // 2 - idx % (ring // 2))
                bank = idx // (ring // 2)
                if self.ctl & (0x100 << bank) or UNOWNED == "write":
                    d = air.get(self.a0 + j, seg)
                    if self.W == 2:
                        d = np.repeat(d, 2)
                    self.mirror[idx * self.W:(idx + seg) * self.W] = d
                    wrote = True
                if not self.ctl & (0x100 << bank):
                    self.viol_w += seg
                    if self.viol_first is None:
                        self.viol_first = ("engine->cpu bank", j, hex(self.ctl), (t - self.ts) // 3)
                j += seg
            self.n = n1
            if wrote and UNOWNED == "write":
                self.vis = [None, None]
                self.refresh()
        if self.stop_end is not None and t >= self.stop_end:
            self.run = False

    def refresh(self):
        for b in (0, 1):
            hidden = self.active and bool(self.ctl & (0x100 << b))
            if hidden:
                if self.vis[b] is not False:
                    u.mem_write(RING + b * 0x10000, struct.pack("<I", CONST) * (NW // 2))
                    self.vis[b] = False
            else:
                u.mem_write(RING + b * 0x10000, self.mirror[b * (NW // 2):(b + 1) * (NW // 2)].tobytes())
                self.vis[b] = True

    def write_ctl(self, v):
        t = ticks()
        self.advance(t)
        if v == 0:
            if self.active:
                events.append((t, "halt", self.n))
            self.run = self.active = False
            self.stop_end = self.busy_end = None
        elif v & 8:
            if self.run and self.stop_end is None:
                self.stop_end = t + (POFF * 3 if ENG == "lag" else 0)
                self.busy_end = t + POFF * 3
                events.append((t, "stop", self.n))
        elif v & 1 and not self.active:
            self.active = self.run = True
            self.ts, self.n = t, 0
            self.a0 = t // 3 - POFF
            self.W = 1 if v & 0x20 else 2
            self.stop_end = self.busy_end = None
            self.starts += 1
            w32(PTR, 0x80000000)
            events.append((t, "start", self.W))
        if V >= 3:
            events.append((t, "ctl%x" % v, self.n))
        if TRACE:
            print("T %.1f us DCTL=%x n=%d" % (t / US, v, self.n), file=sys.stderr)
        self.ctl = v
        self.vis = [None, None]
        self.refresh()

    def read_ptr(self):
        t = ticks()
        self.advance(t)
        if self.busy_end is not None and t >= self.busy_end:
            w32(PTR, (self.n * self.W - 1) & (NW - 1))
        elif self.active:
            w32(PTR, 0x80000000)

    def read_ring(self, addr, pc):
        b = (addr - RING) >> 16
        if self.active and self.ctl & (0x100 << b):
            self.viol_r += 1
            if self.viol_first is None:
                self.viol_first = ("cpu reads engine bank", hex(addr), hex(pc), hex(self.ctl), (ticks() - self.ts) // 3)


E = Engine()


def on_reset(uc, acc, addr, size, value, d):
    if value & 0x40:
        C2.reset(addr == 0x4050012C)


def on_write(uc, acc, addr, size, value, d):
    E.write_ctl(value & 0xFFFFFFFF)


def on_read(uc, acc, addr, size, value, d):
    if PEND <= addr < PEND + 8:                             # head / tail: 0 0 nothing waits, equal: one message, else more
        host_poll(ticks())
        n = len(queue)
        u.mem_write(PEND, struct.pack("<2I", 0x1000 if n else 0, 0 if n == 0 else 0x1000 if n == 1 else 0x2000))
    elif addr == TICKS:
        w32(TICKS, ticks())
    elif addr == LIVE:
        w32(LIVE, air.at(ticks() // 3))
    elif addr == PTR:
        E.read_ptr()
    else:
        E.read_ring(addr, uc.reg_read(UC_ARM_REG_PC))


u.hook_add(UC_HOOK_BLOCK, on_block)
u.hook_add(UC_HOOK_MEM_WRITE, unit(on_write), begin=CTL, end=CTL + 3)
for a in (0x40500128, 0x4050012C):
    u.hook_add(UC_HOOK_MEM_WRITE, unit(on_reset), begin=a, end=a + 3)
for a in (TICKS, LIVE, PTR):
    u.hook_add(UC_HOOK_MEM_READ, unit(on_read), begin=a, end=a + 3)
u.hook_add(UC_HOOK_MEM_READ, unit(on_read), begin=PEND, end=PEND + 7)
u.hook_add(UC_HOOK_MEM_READ, unit(on_read), begin=RING, end=RING + 4 * NW - 1)

# ------------------------------------------------ the host ------------------------------------------------
zb = dict(P=5, max_err=18, out=OUT + 64, out_cap=OUTCAP - 64, gate=1, gmax=12, kthr=4, use=0x15 | 0x20000000,
          qmin=120, qmax=230, qerr=9, tmo=640)
for k_, v_ in kw.items():
    if k_.startswith("zb."):
        zb[k_[3:]] = int(v_, 0)
for k_, v_ in zb.items():
    w32(CB + OFFS["zb." + k_], v_)
u.mem_write(RCP, bytes(228))
w32(RCP + 0, FLAGS | (MARGIN // 4 & 0xFF) << 8 | PROMISC)
w32(RCP + 4, 0x1a62)
w32(RCP + 8, 0x0000)
if HOST:
    w32(RCP + 192, PEND)
APP = int(kw.get("app", 1 if "host" in kw else 0))          # arg3 bit 2: records are appended, the trigger says what was read
RESUME = int(kw.get("resume", 1))                           # 0: arg3 without bit 1 - every call stops the engine when it ends
ARG3 = ((2 | 4 if APP else 1 | 2) if RESUME else 1) | (600 << 8 if FLAGS & 8 else 0) | PSKIP << 24
for i, v_ in enumerate([int(MAXT * 1e3 * US), 0x01 if FLAGS & 8 else 0x21, RCP, ARG3]):
    w32(CB + OFFS["arg"] + 4 * i, v_)
w32(CB + OFFS["next"], ORIG)
w32(CB + OFFS["orig"], ORIG)
w32(CB + 44, 0)
w32(CB, 0x400)
w32(0x40500010, 0)

rngh = np.random.default_rng(SEED + 1000)
txlog = []                                                  # (tick of the first chip, chips)
calls = []                                                  # (start, end, rsvd, nframes, counters)
ZN = lambda nm: r32(CB + OFFS["zb." + nm])
cur = [0]


def run_call():
    u.reg_write(UC_ARM_REG_SP, 0x1F0000)
    u.reg_write(UC_ARM_REG_LR, 0xDEAD)
    w32(CB, 0x400)
    u.reg_write(UC_ARM_REG_R0, 0x1234)                      # stub_main(msgid, param)
    u.reg_write(UC_ARM_REG_R1, PARAM)
    u.mem_write(PARAM, struct.pack("<3I", CB + 36, mask_q[0], 0))
    pc = BASE | 1
    while True:
        stop_reason[0] = None
        prev_end[0] = 0
        u.emu_start(pc, 0)
        if stop_reason[0] == "tx":                          # zb_txchips(words, nchips, delay, par): 0.5 us per chip
            n = u.reg_read(UC_ARM_REG_R1)
            txlog.append((ticks(), n))
            events.append((ticks(), "tx", n))
            cyc[1] += n * 30
            pc = u.reg_read(UC_ARM_REG_LR) | 1
            continue
        break
    assert u.reg_read(UC_ARM_REG_PC) == ORIG & ~1, hex(u.reg_read(UC_ARM_REG_PC))


seen = [0, 0]                                               # generation of the output buffer, bytes read from it
mask_q = [0]                                                # mask field of the trigger that is queued in the chip


def records():
    """the host reads the results. With arg3 bit 2 (as rcpd.py): only what is new; the trigger of the call after the
    next one will say how much has been read (the next one is queued already)"""
    h = struct.unpack("<16I", u.mem_read(OUT, 64))
    out = bytes(u.mem_read(OUT + 64, OUTCAP - 64))
    recs, o = [], 0
    if APP and RESUME:
        if not HOST:
            mask_q[0] = seen[0] << 16 | seen[1]
        gen, dropped = h[12] & 0xFFFF, h[12] >> 16          # upper half: bytes the chip dropped at the last step
        o = seen[1] if gen == seen[0] else max(0, seen[1] - dropped) if gen == (seen[0] + 1) & 0xFFFF else 0
        seen[0], seen[1] = gen, h[8]
    while o < h[8]:
        ln, fl = out[o], out[o + 1]
        recs.append((out[o + 12:o + 12 + ln], fl))
        o += (12 + ln + 3) & ~3
    return h, recs


notifs, ignore, host_free = [], [0], [0]


def host_poll(now):
    """the host thread up to the time `now` (rcpd.py, loop_app). It takes the call returns in the order they came.
    A return it expects (the call that was running when it sent its two triggers) is swallowed; any other one is
    an event: HOST ms later it has read the output and sent two triggers that tell what it has read."""
    while True:
        if host_due[0] is not None:
            if now < host_due[0]:
                return
            h = struct.unpack("<16I", u.mem_read(OUT, 64))
            queue.extend([(h[12] & 0xFFFF) << 16 | h[8]] * 2)
            ignore[0] += 1
            host_free[0], host_due[0] = host_due[0], None
            continue
        if not notifs:
            return
        ta = notifs.pop(0)
        if ignore[0] > 0:
            ignore[0] -= 1
            continue
        host_due[0] = max(ta, host_free[0]) + int((HOST[0] if len(HOST) == 1 else rngh.uniform(HOST[0], HOST[1])) * 1e3 * US)


TEND = int(TOTAL * 1e3 * US)
cyc[1] = 1000 * US
last_frame = 0
if HOST:
    queue.extend([0xFFFF0000] * 2)
while ticks() < TEND:
    if HOST:
        host_poll(ticks())
        if not queue:                                       # nothing queued: the chip is out of the loop until the host acts
            assert host_due[0] is not None
            cyc[1] += max(0, host_due[0] - ticks())
            continue
        mask_q[0] = queue.pop(0)
    t0 = ticks()
    events.append((t0, "call", r32(CB + 44)))
    run_call()
    t1 = ticks()
    h, recs = records()
    for psdu, fl in recs:
        for f in frames[last_frame:]:
            if f["n0"] * 3 > t1:
                break
            if f["psdu"] == psdu and not f["got"] and (fl & 1):
                f["got"] = 1
                f["rx_call"] = len(calls)
                break
    while last_frame < len(frames) and frames[last_frame]["n1"] * 3 + 20000 * US < t1:
        last_frame += 1
    cnt = dict(nsync=ZN("nsync"), nburst=ZN("nburst"), res=h[0:8], rsvd=h[10], nframes=h[9])
    calls.append((t0, t1, cnt))
    events.append((t1, "ret", h[10], h[9], "behind%d" % h[5], "gaveup%d" % h[6], "declost%d" % h[7], "nsync%d" % cnt["nsync"], "nburst%d" % cnt["nburst"]))
    if HOST:
        notifs.append(t1)
    cyc[1] += int((AWAY[0] if len(AWAY) == 1 else rngh.uniform(AWAY[0], AWAY[1])) * 1e3 * US)

# ------------------------------------------------ report ------------------------------------------------
for tk, n in txlog:                                         # an ACK belongs to the last frame that ended before it
    j = bisect.bisect_right([f["n1"] * 3 for f in frames], tk) - 1
    if j >= 0 and frames[j]["ack"] is None and tk - frames[j]["n1"] * 3 < 3000 * US:
        frames[j]["ack"] = (tk - frames[j]["n1"] * 3) / US
stat = [r32(RCP + 160 + 4 * i) for i in range(8)]
dbg = [r32(RCP + 196 + 4 * i) for i in range(8)]
lost = [f for f in frames if not f["got"]]
ev_t = [e[0] for e in events]
if V:
    for f in lost if V == 1 else frames:
        s, e = f["n0"] * 3, f["n1"] * 3
        a, b = bisect.bisect_left(ev_t, s - 2500 * US), bisect.bisect_right(ev_t, e + 4500 * US)
        near = " ".join("%+d:%s" % ((x[0] - s) // US, ",".join(str(y) for y in x[1:])) for x in events[a:b])
        dp = [(d * 3 - s) // US for d in dips if -2500 * US < d * 3 - s < (e - s) + 500 * US]
        print("%s frame %d len %d at %.3f ms (%d us long)%s: %s%s" % ("LOST" if not f["got"] else "ok  ", f["i"], len(f["psdu"]), s / US / 1e3, (e - s) // US,
              " ack %+.0f" % f["ack"] if f["ack"] is not None else "", near, " dips " + str(dp) if dp else ""))
acks = sorted(f["ack"] for f in frames if f["ack"] is not None)
print("flags %d len %s agc %s eng %s away %s maxt %g period %g dips %g seed %d: frames %d, received %d, LOST %d (%.1f %%)" % (
    FLAGS, kw.get("len", "12"), AGC, ENG, kw.get("away", "0.3"), MAXT, PERIOD, DIPS, SEED, len(frames), len(frames) - len(lost), len(lost), 100.0 * len(lost) / len(frames)))
print("  calls %d, engine starts %d, cpu reads of an engine-owned bank %d, engine words into a cpu-owned bank %d %s" % (
    len(calls), E.starts, E.viol_r, E.viol_w, E.viol_first or ""))
print("  nsync %d nburst %d ntmo %d nquick %d; stat: acks %d filtered %d decoded %d starts %d stops %d; dbg: onsets %d short %d nosync %d endstops %d al %d unal %d" % (
    ZN("nsync"), ZN("nburst"), ZN("ntmo"), ZN("nquick"), stat[0], stat[1], stat[5], stat[6], stat[7], dbg[0], dbg[1], dbg[2], dbg[3], dbg[4], dbg[5]))
print("  sum over calls: blocks lost behind (res5) %d, gave up (res6) %d, fell behind in decode (res7) %d" % (
    sum(c[2]["res"][5] for c in calls), sum(c[2]["res"][6] for c in calls), sum(c[2]["res"][7] for c in calls)))
if acks:
    want = 192 + (MARGIN // 4) * 4
    print("  ACK first chip after the frame end, us: n %d min %.0f median %.0f max %.0f (wanted %d; late > %d: %d)" % (
        len(acks), acks[0], acks[len(acks) // 2], acks[-1], want, 192 + 320, sum(1 for a in acks if a > 192 + 320)))
print("  simulated %.1f ms, %.0f M instructions, %.2f cycles per instruction" % (ticks() / US / 1e3, cyc[2] / 1e6, cyc[0] / max(1, cyc[2])))
if C2.starts:
    print("  spare core: starts %d, running at the end %d, %.0f M instructions, its reads of an engine-owned bank %d" % (C2.starts, C2.on, C2.ins / 1e6, C2.viol))
if "json" in kw:
    json.dump(dict(frames=[dict(i=f["i"], n0=f["n0"], n1=f["n1"], got=f["got"], ack=f["ack"], len=len(f["psdu"])) for f in frames],
                   stat=stat, dbg=dbg, starts=E.starts, viol_r=E.viol_r, viol_w=E.viol_w), open(kw["json"], "w"))
if "maxlost" in kw:
    late = sum(1 for a in acks if a > 192 + 320)
    if len(lost) > int(kw["maxlost"]) or late or not acks:
        sys.exit("FAILED: %d frames lost (allowed %s), %d ACKs, %d of them late" % (len(lost), kw["maxlost"], len(acks), late))
