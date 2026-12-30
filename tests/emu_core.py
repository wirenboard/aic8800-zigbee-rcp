#!/usr/bin/env python3
"""Run a stub build (stub.bin + stub.elf + stub.base + offs.json in one directory) under unicorn (Cortex-M4) on a
recorded capture, through the stub's own command interface (cmd = 1 reset | 2 process), and account for what it
executes: instructions, a cycle-weighted estimate, a per-symbol histogram and a split by demodulator state.

Cycle model (Cortex-M4, as asked for): single load/store 2, LDRD/STRD 3, PUSH/POP/LDM/STM 1 + N registers, TBB 2,
everything else 1 (multiplies and DSP instructions are single-cycle), +2 for every branch that is actually taken
(= 3 cycles; also POP {pc}, BX, BL, TBB).  IT counts as an instruction (unicorn does the same).

Accounting is done per translation block (static cost of the block from the disassembly, taken / not taken from the
address of the next block), so it runs at full emulation speed."""
import json, os, re, struct, subprocess
from unicorn import *
from unicorn.arm_const import *

RING, OUT, OUTCAP = 0x10000000, 0x00300000, 0x10000
ORIG, NEXT = 0x0014E1FD, 0x001DA001
GATE_SYMS = ("zb_run", "zb_scan", "stub_main", "_start", "listen", "probe", "zb_probe8", "zb_reset", "zb_spur",
             "zb_wcor", "spur_block")
USE = {4: 0x5, 5: 0x15, 10: 0x111, 20: 0x4081}


def load_capture(fn):
    """-> (bytes, first index, mask): a full ring with a .json is read from its oldest word, anything else linearly
    (the same rule as host_main.c)"""
    raw = open(fn, "rb").read()
    n = len(raw) // 4
    if os.path.exists(fn + ".json") and n & (n - 1) == 0:
        end = json.load(open(fn + ".json"))["end"] & 0x7FFF
        return raw, (end + 1) % n, n - 1
    return raw, 0, (1 << 23) - 1


class Stub:
    def __init__(self, d, split=False):
        self.d = d
        self.base = int(open(os.path.join(d, "stub.base")).read(), 16)
        self.offs = json.load(open(os.path.join(d, "offs.json")))
        self.code = open(os.path.join(d, "stub.bin"), "rb").read()
        self._disasm()
        u = self.u = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        u.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        u.mem_map(0x100000, 0x100000)
        u.mem_map(OUT, OUTCAP)
        u.mem_map(RING, 4 << 23)
        u.mem_map(0xE0000000, 0x10000)
        u.mem_map(0x40300000, 0x100000)
        u.mem_write(self.base, self.code)
        self.split = split
        self.blk_n = {}                         # block address -> [executions, taken exits, size]
        self.reg_i = [0, 0, 0]                  # instructions / cycles / samples per regime: search, decode, gate
        self.reg_c = [0, 0, 0]
        self.reg_s = [0, 0, 0]
        self._prev = None
        self._regime = 2
        self.sp_min = 0x1F0000
        u.hook_add(UC_HOOK_BLOCK, self._on_block)
        if split:
            u.hook_add(UC_HOOK_MEM_READ, self._on_ring, begin=RING, end=RING + (4 << 23) - 1)

    # ---- static tables ----
    def _disasm(self):
        elf = os.path.join(self.d, "stub.elf")
        self.ins = {}                           # address -> (size, static cycles, mnemonic)
        for l in subprocess.run(["arm-none-eabi-objdump", "-d", elf], capture_output=True, text=True).stdout.splitlines():
            m = re.match(r"\s*([0-9a-f]+):\s+((?:[0-9a-f]{4} ?){1,2})\s*\t(\S+)\s*(.*)", l)
            if not m or m.group(3).startswith("."):
                continue
            a, size, mn, ops = int(m.group(1), 16), 2 * len(m.group(2).split()), m.group(3), m.group(4)
            b = mn.split(".")[0]
            if re.match(r"(ldrd|strd)", b):
                c = 3
            elif re.match(r"(ldr|str)", b):
                c = 2
            elif re.match(r"(push|pop|ldm|stm)", b):
                regs = ops[ops.index("{") + 1:ops.index("}")].split(",")
                c = 1 + sum((int(r.split("-")[1].strip()[1:]) - int(r.split("-")[0].strip()[1:]) + 1) if "-" in r else 1
                            for r in regs)
            elif b.startswith("tb"):
                c = 2
            else:
                c = 1
            self.ins[a] = (size, c, mn)
        syms = []
        for l in subprocess.run(["arm-none-eabi-nm", "-n", "-S", elf], capture_output=True, text=True).stdout.splitlines():
            p = l.split()
            if len(p) == 3 and p[2] == "cb":
                self.cb = int(p[0], 16)
            if len(p) == 4 and p[2] in "tT":            # sized symbols = functions; local labels have no size
                syms.append((int(p[0], 16) & ~1, p[3]))
        self.syms = sorted(syms)
        self.sym_of = {}
        self._gate_fn = set()
        for a in self.ins:
            name = "?"
            for sa, sn in self.syms:
                if sa <= a:
                    name = sn
                else:
                    break
            self.sym_of[a] = name
        self._bcache = {}

    def _block_static(self, addr, size):
        k = (addr, size)
        v = self._bcache.get(k)
        if v is None:
            n = c = 0
            a = addr
            while a < addr + size:
                s, cc, _ = self.ins[a]
                n += 1
                c += cc
                a += s
            gate = self.sym_of[addr] in GATE_SYMS
            v = self._bcache[k] = (n, c, gate)
        return v

    # ---- hooks ----
    def _on_block(self, uc, addr, size, d):
        p = self._prev
        if p is not None and p[0] + p[1] != addr:       # the previous block left through a taken branch
            p[2][1] += 1
            self.reg_c[p[3]] += 2
        if not self.base <= addr < self.base + len(self.code):
            self._prev = None
            uc.emu_stop()
            return
        n, c, gate = self._block_static(addr, size)
        e = self.blk_n.get(addr)
        if e is None:
            e = self.blk_n[addr] = [0, 0, size]
        e[0] += 1
        r = 2 if gate else self._regime
        self.reg_i[r] += n
        self.reg_c[r] += c
        self._prev = (addr, size, e, r)

    def _on_ring(self, uc, acc, addr, size, value, d):
        pc = uc.reg_read(UC_ARM_REG_PC)
        if self.sym_of.get(pc, "?") in GATE_SYMS:
            return
        st = struct.unpack("<I", uc.mem_read(self.cb + self.offs["zb.state"], 4))[0]
        self._regime = 1 if st == 2 else 0
        self.reg_s[self._regime] += 1

    # ---- running ----
    def w(self, a, v):
        self.u.mem_write(a, struct.pack("<I", v & 0xFFFFFFFF))

    def r(self, a):
        return struct.unpack("<I", self.u.mem_read(a, 4))[0]

    def call(self):
        u = self.u
        regs = (0x11, 0x22, 0x33, 0x44)
        for reg, v in zip((UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3), regs):
            u.reg_write(reg, v)
        callee = (UC_ARM_REG_R4, UC_ARM_REG_R5, UC_ARM_REG_R6, UC_ARM_REG_R7, UC_ARM_REG_R8, UC_ARM_REG_R9,
                  UC_ARM_REG_R10, UC_ARM_REG_R11)
        for i, reg in enumerate(callee):
            u.reg_write(reg, 0xC0DE0000 + i)
        u.reg_write(UC_ARM_REG_SP, 0x1F0000)
        u.reg_write(UC_ARM_REG_LR, 0xDEAD)
        self._prev = None
        u.emu_start(self.base | 1, 0)
        assert tuple(u.reg_read(x) for x in (UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3)) == regs
        assert all(u.reg_read(reg) == 0xC0DE0000 + i for i, reg in enumerate(callee)), "callee-saved register lost"
        assert u.reg_read(UC_ARM_REG_SP) == 0x1F0000 and u.reg_read(UC_ARM_REG_LR) == 0xDEAD
        return u.reg_read(UC_ARM_REG_PC)

    def run(self, fs, fn, gate=1, chunk=4096, cfg=None, raw=None):
        """-> dict(lines=[...as host_main prints...], counters..., instr, cycles)"""
        if raw is None:
            raw, idx, mask = load_capture(fn)
        else:
            idx, mask = 0, (1 << 23) - 1
        n = len(raw) // 4
        self.u.mem_write(RING, raw)
        if mask != n - 1:                       # host_main: static zero ring behind a linear file
            self.u.mem_write(RING + 4 * n, bytes(min(4 * 256, (4 << 23) - 4 * n)))
        o, cb = self.offs, self.cb
        self.u.mem_write(cb, bytes(o["size"]))
        self.u.mem_write(OUT, bytes(OUTCAP))
        z = dict(P=fs, max_err=14, out=OUT, out_cap=OUTCAP, gate=gate, gmax=12, kthr=4, use=USE[fs], qmin=120,
                 qmax=230, qerr=9, tmo=640)
        z.update(cfg or {})
        for k, v in z.items():
            self.w(cb + (o["zb.sp_rot"] + 4 if k == "sp_rot1" else o["zb.sp_rot"] + 8 if k == "wthr" else o["zb." + k]), v)
        for k, v in dict(next=NEXT, orig=ORIG, ring=RING, mask=mask, idx=idx, left=n, chunk=chunk, cmd=3).items():
            self.w(cb + o[k], v)
        i0, c0 = sum(self.reg_i), sum(self.reg_c)
        calls = 0
        while self.r(cb):
            pc = self.call()
            calls += 1
            assert pc == ORIG & ~1
        res = {k: self.r(cb + o["zb." + k]) for k in ("out_len", "nframes", "nsync", "nsamp", "nproc", "nburst", "ntmo",
                                                      "floor", "nquick", "state")}
        out = bytes(self.u.mem_read(OUT, OUTCAP))
        lines = []
        p = 0
        while p < res["out_len"]:
            ln, fl, se, ph, ce, g, _, samp = struct.unpack_from("<BBBBHBBI", out, p)
            lines.append("len %d fcs %s sfd_err %d chip_err %d ph %d g%d @%u %s" % (
                ln, "ok" if fl & 1 else "BAD", se, ce, ph, g, samp, out[p + 12:p + 12 + ln].hex()))
            p += (12 + ln + 3) & ~3
        res.update(lines=lines, instr=sum(self.reg_i) - i0, cycles=sum(self.reg_c) - c0, calls=calls)
        res["stderr"] = "nsamp %u nproc %u nburst %u ntmo %u floor %u nquick %u" % (
            res["nsamp"], res["nproc"], res["nburst"], res["ntmo"], res["floor"], res["nquick"])
        return res

    def reset_stats(self):
        self.blk_n.clear()
        self.reg_i = [0, 0, 0]
        self.reg_c = [0, 0, 0]
        self.reg_s = [0, 0, 0]

    def by_symbol(self):
        """-> {symbol: [instructions, cycles]}"""
        h = {}
        for addr, (cnt, taken, size) in self.blk_n.items():
            a = addr
            while a < addr + size:
                s, c, _ = self.ins[a]
                e = h.setdefault(self.sym_of[a], [0, 0])
                e[0] += cnt
                e[1] += cnt * c
                a += s
            h[self.sym_of[addr]][1] += 2 * taken
        return h

    def by_address(self):
        """-> {address: executions} per instruction"""
        h = {}
        for addr, (cnt, taken, size) in self.blk_n.items():
            a = addr
            while a < addr + size:
                h[a] = h.get(a, 0) + cnt
                a += self.ins[a][0]
        return h


def native(d, fs, fn, gate=1, env=None, chunk=0):
    """host_main of directory d on the same capture -> (frame lines, stderr line)"""
    raw, idx, mask = load_capture(fn)
    args = [os.path.join(d, "host_main"), str(fs), fn]
    if mask == len(raw) // 4 - 1:
        args.append(str((idx - 1) % (mask + 1)))
    elif chunk:
        args.append("-1")
    if chunk:                                   # the same calls as the stub gets (matters with the pre-filter on:
        args.append(str(chunk))                 # the raw / filtered decision is taken per chunk of a call)
    e = dict(os.environ, GATE=str(gate), USE=hex(USE[fs]))
    e.update(env or {})
    r = subprocess.run(args, capture_output=True, text=True, env=e)
    return [l for l in r.stdout.splitlines() if l.startswith("len ")], r.stderr.strip()
