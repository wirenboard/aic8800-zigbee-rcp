#!/usr/bin/env python3
"""On-chip IEEE 802.15.4 demodulator for AIC8800D80 (lmacfw_rf, PID 8d81): host side.
The resident stub (stub.bin, sources next to this file) demodulates the debug I/Q dump ring on the chip's MCU and
leaves PSDUs in RAM; the host only captures (start / stop of the dump engine), triggers the stub and reads results.

  rxdemod.py install            load stub.bin, chain it in front of the DBG_MEM_MASK_WRITE handler
  rxdemod.py uninstall          give the handler slot back to the previous owner
  rxdemod.py status
  rxdemod.py timing             cost of the stub per word (wall clock and DWT cycle counter) for growing chunks
  rxdemod.py run --channel 26 --seconds 20 [--check] [--chunk N] [--bw 5]
        capture bursts (AGC-gain trigger as zbrx_sniff.py), demodulate ON THE CHIP, print one line per frame.
        --check: also read the same ring to the host, decode with zbrx_dec.py and compare.
Only RAM / register writes. The chip state is restored on exit (zbrx_chip.Chip.restore)."""
import argparse, json, math, os, struct, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import zbrx_chip as Z
import zbrx_dec

STUB = os.environ.get("RXSTUB") or os.path.join(HERE, "..", "firmware", "build")   # stub build to use: stub.bin, stub.base, offs.json, layout.json
BASE = int(open(os.path.join(STUB, "stub.base")).read(), 16)
try:
    LAY = json.load(open(os.path.join(STUB, "layout.json")))
except OSError:
    LAY = dict(cb=0x1000, out=0x1400, out_cap=0xC00)
CB, OUT, OUTCAP = BASE + LAY["cb"], BASE + LAY["out"], LAY["out_cap"]
LISTENCAP = LAY.get("out_cap_listen", OUTCAP)      # listen does not use rcp_t: its output may run over that area
HOOK, ORIG = 0x14E5BC, 0x0014E1FD
C_CMD, C_NEXT, C_ORIG, C_RUNS, C_RING, C_MASK, C_IDX, C_LEFT, C_CHUNK, C_TRIG, C_CYC = (CB + 4 * i for i in range(11))
C_ARG, C_RES = CB + 48, CB + 64
ZB = CB + 96            # zb_t: P, max_err, out, out_cap, gate, gmax, kthr, use, tmo, then results (ZR)

TICK_HZ = 240e6
OFF = json.load(open(os.path.join(STUB, "offs.json")))
assert OFF["zb.P"] == 96 and OFF["res"] == 64, "offs.json does not match this tool"
ZR = CB + OFF["zb.out_len"]         # out_len nframes nsync nsamp nproc nburst ntmo floor
zoff = lambda name: CB + OFF["zb." + name]
USE = {4: 0x5, 5: 0x15, 10: 0x111, 20: 0x4081}          # timing phases searched for sync
TMO = 640               # chips of sync search per burst
NW = Z.NW


def stub_bytes():
    b = open(os.path.join(STUB, "stub.bin"), "rb").read()
    return b + b"\0" * (-len(b) % 4)


def installed(d):
    return d.r32(HOOK) == (BASE | 1)


def ours(a):
    """an entry of one of our stubs: the first 256 bytes of the small layout (0x1DA000) or of the big one (0x165800)"""
    return 0x1DA000 <= a < 0x1DA100 or 0x165800 <= a < 0x165900


def chained(d):
    """handler the installed stub chains to. A stub built with another memory layout keeps it elsewhere: writing
    what this build finds at C_NEXT into the slot would then put garbage there (it happened: slot = 0)."""
    nxt = d.r32(C_NEXT)
    if nxt != ORIG and not ours(nxt):
        raise SystemExit("a stub of another build is installed (its control block is not at %06x): write %08x to %06x "
                         "by hand if nothing else is chained" % (CB, ORIG, HOOK))
    return nxt


def install(d):
    cur = d.r32(HOOK)
    was = cur & ~0xFF
    if cur == (BASE | 1):                       # re-install: take the hook out first
        cur = chained(d)
        d.w32(HOOK, cur)
    if cur != ORIG and not ours(cur):
        raise SystemExit("handler slot holds %08x: neither the firmware handler nor the TX player" % cur)
    if ours(cur) and cur != (BASE | 1):
        # a stub of the other memory layout is installed: take it out (its control block is at its own cb offset),
        # do not chain in front of it - both MAC loops would then run (it happened: 7 of 200 frames)
        ob = cur & ~0xFF; ocb = ob + (17408 if ob == 0x1DA000 else 38912)
        nxt = d.r32(ocb + (C_NEXT - CB))
        if nxt != ORIG:
            raise SystemExit("the stub at %06x chains to %08x, not the firmware handler: write %08x to %06x by hand"
                             % (ob, nxt, ORIG, HOOK))
        d.w32(HOOK, ORIG); cur = ORIG
        print("stub of the other layout at %06x taken out" % ob)
    b = stub_bytes()
    assert len(b) <= LAY["cb"]
    if LAY.get("core2") or was == 0x165800:     # the spare core may be running the code that is replaced now: into reset
        d.w32(0x40500128, 0x40)
    for i in range(0, len(b), 4):
        d.w32(BASE + i, struct.unpack_from("<I", b, i)[0])
    back = d.block_read(BASE, len(b))
    if back != b:
        raise SystemExit("stub read-back mismatch, hook not installed")
    for i in range(0, OUT - CB + OUTCAP, 4):    # control block + output area
        d.w32(CB + i, 0)
    d.w32(C_NEXT, cur); d.w32(C_ORIG, ORIG)
    d.w32(HOOK, BASE | 1)
    d.mask_w32(C_TRIG, 0, 0)                    # idle call: must be confirmed, must not count as a run
    assert d.r32(C_RUNS) == 0
    print("installed at %06x (%d bytes), chained in front of %08x" % (BASE, len(b), cur))


def uninstall(d):
    if installed(d):
        d.w32(HOOK, chained(d))
    print("handler slot: %08x" % d.r32(HOOK))


def read_frames(d, out_len):
    return parse_frames(d.block_read(OUT, (out_len + 3) & ~3) if out_len else b"", out_len)


def parse_frames(raw, out_len):
    frames = []; o = 0
    while o < out_len:
        ln, fl, se, ph, ce, g, cap, samp = struct.unpack_from("<BBBBHBBI", raw, o)
        frames.append(dict(len=ln, fcs_ok=bool(fl & 1), sfd_err=se, phase=ph, chip_err=ce, gain=g, samp=samp,
                           cap=cap * 128, psdu=raw[o + 12:o + 12 + ln]))
        o += (12 + ln + 3) & ~3
    return frames


def zb_config(d, fs, gate=1, max_err=18, **kw):
    cfg = dict(P=int(fs), max_err=max_err, out=OUT, out_cap=OUTCAP, gate=gate, gmax=12, kthr=4, use=USE[int(fs)],
               qmin=120, qmax=230, qerr=9, tmo=TMO)
    cfg.update(kw)
    for nm, v in cfg.items():
        d.w32(zoff(nm), v)


def cmd_holes(c, a):
    """bank switching must not leave unwritten words: fill the ring with a marker, run the ping-pong without
    triggering, stop, look for markers"""
    d = c.d
    MARK = 0x5A5A5A5A
    if os.path.exists(Z.STATE):
        c.restore()
    c.save_state()
    try:
        c.fast_read(True); c.tune(2405 + 5 * (a.channel - 11)); c.set_bw(a.bw); c.dump_prepare()
        for periods in (0.3, 0.8, 1.2, 2.5, 3.5, 10.3, 50.7):
            call(d, 0x80, [MARK])
            assert d.block_read(Z.RING, 1024) == struct.pack("<I", MARK) * 256
            res = call(d, 0x40, [int(periods * 32768 * 12), c.ctl & 0xFF, a.guard, 4])
            raw = d.block_read(Z.RING, 4 * NW)
            w = struct.unpack("<%dI" % NW, raw)
            holes = [i for i, x in enumerate(w) if x == MARK]
            runs = []
            for i in holes:
                if runs and i == runs[-1][1] + 1:
                    runs[-1][1] = i
                else:
                    runs.append([i, i])
            print("%.1f ring periods: pointer %5d, bank switches %d, marker words left %d %s" % (
                periods, res[4] & 0x7FFF, res[6], len(holes), ["%d..%d" % tuple(r) for r in runs[:6]]), flush=True)
    finally:
        c.restore()


def hclk(d, mhz):
    """core clock of the Wi-Fi MCU, 160 (as the ROM leaves it) or 240 MHz: 0x40500010 bit 2 selects the 320 or the
    480 MHz PLL output in front of the /2 divider. A 10 s PMU watchdog is armed around the write: a
    hang ends in a reset to the ROM loader instead of a dead stick."""
    v = d.r32(0x40500010)
    if (v & 4 == 0) == (mhz == 240):
        return
    assert v & 2 and d.r32(0x40500024) & 0xF == 0xD and d.r32(0x40500020) & 0xFF == 1, "unexpected clock state, not touching"
    w0, w1, w2 = d.r32(0x7000000C), d.r32(0x70000000), d.r32(0x70001400)
    d.w32(0x7000000C, (w0 & ~0x1030000) | 0x30000)
    d.w32(0x70000000, w1 | 1); d.w32(0x70001400, 0x50000); d.w32(0x70001408, d.r32(0x70001408) | 2)
    d.w32(0x40500010, v & ~4 if mhz == 240 else v | 4)
    time.sleep(0.05)
    assert (d.r32(0x40500010) & 4 == 0) == (mhz == 240)
    d.w32(0x70001408, 0)                        # watchdog off, then the PMU words as they were
    d.w32(0x70001400, w2); d.w32(0x70000000, w1); d.w32(0x7000000C, w0)


def spur_tones(c, fs, nmax=2, span=80e3):
    """the receiver's own clock lines near the channel centre (about -37 kHz and +59 kHz at 2405 MHz, up to a
    third of the idle power): frequencies measured from idle rings, as rotation words for zb.sp_rot.
    Pure Python (the controller has no numpy): boxcar-decimate by 16, then a DFT scan of +-span in 150 Hz steps.
    Returns [(f_hz, word)]"""
    import cmath
    D = 16; fd = fs / D; step = 150.0; nf = int(span / step)
    acc = [0.0] * (2 * nf + 1); used = 0
    for _ in range(4):
        c.dump_start(); time.sleep(0.008)
        raw = c.read_ring(c.dump_stop())
        w = struct.unpack("<%dI" % (len(raw) // 4), raw)
        if sorted(x & 15 for x in w[::64])[len(w) // 640] < 13:       # a strong burst in this ring: not idle
            continue
        z = []
        for k in range(0, len(w) - D + 1, D):
            si = sq = 0
            for x in w[k:k + D]:
                si += ((x >> 20) ^ 0x800) - 0x800; sq += (((x >> 4) & 0xFFF) ^ 0x800) - 0x800
            z.append(complex(si, sq))
        n = len(z)
        for m in range(-nf, nf + 1):
            r = cmath.exp(-2j * math.pi * m * step / fd); ph = 1 + 0j; a = 0j
            for v in z:
                a += v * ph; ph *= r
            acc[m + nf] += abs(a) ** 2
        used += 1
        if used >= 2:
            break
    if not used:
        return []
    med = sorted(acc)[len(acc) // 2]; out = []
    for i in sorted(range(len(acc)), key=lambda i: -acc[i]):
        fq = (i - nf) * step
        if acc[i] < 30 * med or len(out) >= nmax:
            break
        if any(abs(fq - x) < 6e3 for x, _ in out):
            continue
        j = range(max(0, i - 2), min(len(acc), i + 3))
        fc = sum((k - nf) * step * acc[k] for k in j) / sum(acc[k] for k in j)
        th = 2 * math.pi * 8 * fc / fs
        out.append((fc, (int(round(32767 * math.cos(th))) & 0xFFFF) << 16 | (int(round(32767 * math.sin(th))) & 0xFFFF)))
    return out


def cmd_listen(c, a):
    """continuous reception: the stub scans, captures and demodulates by itself; the host only collects frames"""
    d = c.d
    if os.path.exists(Z.STATE):
        c.restore()
    c.save_state()
    tot = [0] * 8; ok = bad = 0; calls = 0; t_in = 0.0; rearm = 0; nsnap = 0; fast_clock = False; away = []; host = []; t_ret = 0
    q = th = None; cnt = [0, 0]; t0 = time.perf_counter(); w_start = time.time(); zs = {}
    try:
        c.fast_read(True); c.tune(a.freq or 2405 + 5 * (a.channel - 11)); c.set_bw(a.bw); c.dump_prepare()
        if a.hclk == 240:
            hclk(d, 240); fast_clock = True
        if a.rate == 4:                     # 0x40500034 code 3: 4 Msps = 2 samples per chip 
            assert a.bw == 5
            d.w32(Z.R_CLK, 0x17); c.fs = 4.0; time.sleep(0.2)
        if a.fixgain >= 0:
            # every row of the RF gain table = row fixgain: the AGC still reports its index (the burst detector
            # uses it) but the gain no longer steps, so a burst on top of a frame causes no gain transient
            tab = struct.unpack("<80I", d.block_read(Z.BWTAB[5][2], 320))
            row = tab[5 * a.fixgain:5 * a.fixgain + 5]
            v = d.r32(Z.R_TABEN)
            for clr, st in ((0x10, 0), (0x20, 0), (0, 0x40), (0, 0x10)):
                v = (v & ~clr) | st; d.w32(Z.R_TABEN, v)
            for i in range(16):
                for j in range(5):
                    d.w32(Z.R_TAB + 0x20 * i + 4 * j, row[j])
            for clr, st in ((0x40, 0), (0x10, 0), (0, 0x20), (0, 0x10)):
                v = (v & ~clr) | st; d.w32(Z.R_TABEN, v)
        zcfg = dict((k, int(v, 0)) for k, v in (x.split("=") for x in a.zb))
        if not a.spur:
            a.spur = "auto" if a.sensitive else "off"
        if not a.sensitive:
            a.nofilt = True
        tones = []
        if a.spur == "auto" and "zb.sp_rot" in OFF:
            tones = spur_tones(c, c.fs * 1e6)
        elif a.spur not in ("auto", "off"):
            tones = [(float(x), None) for x in a.spur.split(",")]
            tones = [(fq, (int(round(32767 * math.cos(2 * math.pi * 8 * fq / (c.fs * 1e6)))) & 0xFFFF) << 16 |
                      (int(round(32767 * math.sin(2 * math.pi * 8 * fq / (c.fs * 1e6)))) & 0xFFFF)) for fq, _ in tones]
        if "zb.sp_rot" in OFF:
            for i in range(2):
                d.w32(zoff("sp_rot") + 4 * i, tones[i][1] if i < len(tones) else 0)
            print("# spur canceller: %s" % (", ".join("%+.1f kHz" % (fq / 1e3) for fq, _ in tones) or "off"), file=sys.stderr)
            if not a.nofilt and "use" not in zcfg:
                zcfg["use"] = USE[int(c.fs)] | 0x40000000   # [1 2 1] I/Q pre-filter
        if "zb.wthr" in OFF and "wthr" not in zcfg:
            zcfg["wthr"] = 128 if a.spur != "off" else 0    # preamble detector for weak signals (needs the canceller)
        zb_config(d, c.fs, **zcfg)
        for nm in ["floor", "nburst", "ntmo", "nquick", "nproc", "nsync"] + [x for x in ("nstep", "nabort", "nwdet") if "zb." + x in OFF]:
            d.w32(zoff(nm), 0)
        ticks = int(a.slice * 1e-3 * c.fs * 1e6 * 12)
        a.bw = c.fs                         # for the tick -> time conversions below
        flags = 1 | (2 if a.early else 0) | {"freeze": 0, "skip": 8, "skipidle": 16}[a.behind]
        if not a.stop:
            flags |= 32 | 64                # the engine keeps running while the host collects the frames
            if a.snap:
                flags |= 128
            d.w32(zoff("out"), OUT + 64); d.w32(zoff("out_cap"), LISTENCAP - 64)
        d.w32(CB + 44, 0)
        pc = time.perf_counter
        import queue, threading
        q = queue.Queue()
        def printer():
            while True:
                it = q.get()
                if it is None:
                    return
                wall, raw, out_len = it
                for f in parse_frames(raw, out_len):
                    cnt[0] += f["fcs_ok"]; cnt[1] += not f["fcs_ok"]
                    if f["fcs_ok"] or a.bad:
                        pos = (f["cap"] + f["samp"]) % NW       # ring index of the end of the sync pattern
                        print("%.4f chip len=%d fcs=%s sfd_err=%d chip_err=%d ph=%d g=%d ring=%d %s" % (
                            wall, f["len"], "ok" if f["fcs_ok"] else "BAD", f["sfd_err"], f["chip_err"], f["phase"],
                            f["gain"], pos, f["psdu"].hex()), flush=True)
        th = threading.Thread(target=printer, daemon=True); th.start()
        try:                                # the host must be back within a few ms of every stub return
            os.sched_setscheduler(0, os.SCHED_FIFO, os.sched_param(20))
        except (OSError, AttributeError):
            pass
        t0 = pc(); t_end = t0 + a.seconds
        w_start = time.time()
        while pc() < t_end:
            ta = pc()
            if a.stop:
                res = call(d, 0x40, [ticks, c.ctl & 0xFF, a.guard, flags])
                t_in += pc() - ta; calls += 1
            else:
                # lean path: the dump engine keeps writing while the host is away, and the ring holds only one
                # period (6.5 ms at 5 Msps), so every USB transaction (0.4 ms) between two calls counts
                if not calls:
                    for i, v in enumerate([ticks, c.ctl & 0xFF, a.guard, flags]):
                        d.w32(C_ARG + 4 * i, v)
                    d.w32(C_CMD, 0x40)
                d.mask_w32(C_TRIG, 0, 0)
                t_in += pc() - ta; calls += 1
                blk = d.block_read(OUT, 1024)                   # results header + the first 960 bytes of records
                res = struct.unpack_from("<8I", blk, 0)
                out_len, nframes, running = struct.unpack_from("<3I", blk, 32)
                raw = blk[64:64 + out_len]
                if out_len > 960:
                    raw += d.block_read(OUT + 1024, (out_len - 960 + 3) & ~3)
                away.append(res[4] / (c.fs * 12e3))
                if not running:                                 # the stub fell back to a full stop: arm it again
                    snap, ptr = struct.unpack_from("<2I", blk, 44)
                    if a.snap and snap and not ptr & 0x80000000:
                        os.makedirs(a.snap, exist_ok=True)
                        fr = parse_frames(raw, out_len)
                        fn = os.path.join(a.snap, "snap_%d_%03d.bin" % (int(w_start), nsnap)); nsnap += 1
                        open(fn, "wb").write(c.read_ring(ptr & 0x7FFF))
                        json.dump(dict(end=ptr & 0x7FFF, pos=snap - 1, fs=c.fs, rec=[dict(f, psdu=f["psdu"].hex()) for f in fr[-1:]]), open(fn + ".json", "w"))
                    d.w32(C_CMD, 0x40); rearm += 1
            for i in (0, 1, 3, 5, 6, 7):
                tot[i] += res[i]
            tot[2] = max(tot[2], res[2])
            if a.stop:
                out_len, nframes = struct.unpack("<2I", d.block_read(ZR, 8))
                raw = d.block_read(OUT, (out_len + 3) & ~3) if out_len else b""
            # parsing and printing go to a thread: the next call must be triggered before the ring wraps
            q.put((time.time(), raw, out_len))
    finally:
        # every step on its own: an error in one must not leave the command armed, the engine running or 240 MHz
        for step in (lambda: d.w32(C_CMD, 0), lambda: d.w32(CB + 44, 0), lambda: d.w32(Z.R004, 0),
                     lambda: fast_clock and hclk(d, 160)):
            try:
                step()
            except Exception as e:
                print("# cleanup step failed: %r" % (e,), file=sys.stderr)
        if q is not None:
            q.put(None); th.join(5)
        ok, bad = cnt
        el = time.perf_counter() - t0
        tk = a.bw * 1e6 * 12
        print("# listened from %.3f to %.3f" % (w_start, time.time()), file=sys.stderr)
        print("# calls that ended with a full engine stop: %d" % rearm, file=sys.stderr)
        if away:
            aw = sorted(away[1:]) or [0]
            print("# host away per call, by the chip timer: median %.2f ms, max %.2f ms" % (aw[len(aw) // 2], aw[-1]), file=sys.stderr)
        zs = {nm: d.r32(zoff(nm)) for nm in ("nburst", "ntmo", "nquick", "nproc", "nsync", "floor")}
        if "zb.nstep" in OFF:
            print("# timing steps %d, decodes given up %d%s" % (d.r32(zoff("nstep")), d.r32(zoff("nabort")),
                  ", bursts opened by the preamble detector %d" % d.r32(zoff("nwdet")) if "zb.nwdet" in OFF else ""), file=sys.stderr)
        print("# %.1f s, %d calls (%.1f s inside the stub), fcs ok %d, bad %d; freezes %d, dead time %.3f s = %.1f %% "
              "(longest %.1f ms), delayed for a frame %d, skipped %.1f ms (reader behind), bank periods %d, engine starts %d; bursts %d, of them dropped %d "
              "(%d by the preamble test), sync hits %d, samples demodulated %d, idle level %d" % (
                  el, calls, t_in, ok, bad, tot[0], tot[1] / tk, 100 * tot[1] / tk / max(t_in, 1e-9), tot[2] / tk * 1e3,
                  tot[3], tot[5] * 64 / (a.bw * 1e3), tot[6], tot[7], zs["nburst"], zs["ntmo"], zs["nquick"], zs["nsync"], zs["nproc"],
                  zs["floor"]), file=sys.stderr)
        c.restore()


def demod(d, fs, start, n, chunk, max_err=14, gate=1):
    """run the on-chip demodulator over n ring words from index start; returns (frames, info)"""
    zb_config(d, fs, gate, max_err)
    for a, v in ((C_RING, Z.RING), (C_MASK, NW - 1), (C_IDX, start % NW), (C_LEFT, n), (C_CHUNK, chunk)):
        d.w32(a, v)
    runs0 = d.r32(C_RUNS)
    t0 = time.perf_counter()
    d.w32(C_CMD, 3)
    calls = 0
    while True:
        d.mask_w32(C_TRIG, 0, 0); calls += 1
        if calls * chunk >= n and d.r32(C_CMD) == 0:
            break
        if calls > n // chunk + 4:
            raise RuntimeError("stub does not finish: cmd %x left %d" % (d.r32(C_CMD), d.r32(C_LEFT)))
    t1 = time.perf_counter()
    st = struct.unpack("<8I", d.block_read(ZR, 32))
    out_len, nframes, nsync, nsamp, nproc, nburst, ntmo, floor = st
    state = 0
    assert d.r32(C_RUNS) - runs0 == calls and nsamp == n, (calls, nsamp, n)
    frames = read_frames(d, out_len)
    return frames, dict(calls=calls, t=t1 - t0, nsync=nsync, nproc=nproc, nburst=nburst, ntmo=ntmo, floor=floor, t_total=time.perf_counter() - t0)


def cmd_timing(c):
    d = c.d
    cpuid = d.r32(0xE000ED00)
    print("CPUID %08x" % cpuid)
    d.w32(0xE000EDFC, d.r32(0xE000EDFC) | 1 << 24)          # DEMCR.TRCENA
    d.w32(0xE0001000, d.r32(0xE0001000) | 1)                # DWT_CTRL.CYCCNTENA
    a, ta = d.r32(0xE0001004), time.perf_counter(); time.sleep(0.2)
    b, tb = d.r32(0xE0001004), time.perf_counter()
    hz = ((b - a) & 0xFFFFFFFF) / (tb - ta)
    print("DWT CYCCNT: %.1f MHz%s" % (hz / 1e6, "" if hz else "  (counter not running)"))
    d.w32(Z.R004, 0)
    for chunk in (64, 256, 1024, 2048, 4096, 8192, 16384, 32768):
        fr, inf = demod(d, 5, 0, chunk, chunk)
        cyc = d.r32(C_CYC)
        print("chunk %5d words: call %.2f ms wall, %d cycles = %.0f cycles/word%s" % (
            chunk, inf["t"] * 1e3, cyc, cyc / chunk, " = %.2f ms" % (cyc / hz * 1e3) if hz else ""))


def call(d, cmd, args=()):
    """one-shot stub command; returns res[0..7]"""
    for i, v in enumerate(args):
        d.w32(C_ARG + 4 * i, v)
    r0 = d.r32(C_RUNS)
    d.w32(C_CMD, cmd)
    d.mask_w32(C_TRIG, 0, 0)
    assert d.r32(C_CMD) == 0 and d.r32(C_RUNS) == r0 + 1
    return struct.unpack("<8I", d.block_read(C_RES, 32))


def cmd_spin(c):
    """how long may the handler block, and how long do interrupts hold the CPU"""
    d = c.d
    for ms in (1, 10, 60, 100, 250, 500, 1000, 2000):
        t = time.perf_counter()
        n, worst = call(d, 0x10, [int(ms * 1e-3 * TICK_HZ)])[:2]
        w = time.perf_counter() - t
        print("spin %5d ms: wall %.1f ms, %d timer reads = %.0f ns each, longest gap %.1f us" % (
            ms, w * 1e3, n, ms * 1e6 / n, worst / TICK_HZ * 1e6), flush=True)


def cmd_cal(c, a):
    """dump pointer against the 240 MHz counter: start, run N ticks, stop, read the pointer"""
    d = c.d
    if os.path.exists(Z.STATE):
        c.restore()
    c.save_state()
    try:
        c.tune(2405 + 5 * (a.channel - 11))
        for bw in (20, 5):
            if bw != 20:
                c.set_bw(bw)
            c.dump_prepare()
            t = time.perf_counter(); v0 = d.r32(0x4032011C); time.sleep(0.5); v1 = d.r32(0x4032011C)
            print("bw %d: counter rate %.2f MHz" % (bw, ((v1 - v0) & 0xFFFFFFFF) / (time.perf_counter() - t) / 1e6))
            pts = []
            for rep_ in range(3):
                for us in (100, 500, 1000, 2000, 3000, 5000, 6000, 6500, 7000, 9000, 13000, 20000):
                    r = call(d, 0x20, [int(us * 240), c.ctl])
                    run = (r[2] - r[1]) & 0xFFFFFFFF
                    pts.append((run, r[4] & 0x7FFF, (r[1] - r[0]) & 0xFFFFFFFF, (r[3] - r[2]) & 0xFFFFFFFF, r[5]))
            tps = 240 // bw                                 # ticks per sample if the writer runs at bw Msps
            for run, p, dstart, dstop, n in pts[:12]:
                exp = run / tps
                print("  run %8d ticks (%.1f samples at %d ticks/sample): pointer %5d, pointer - expected (mod ring) %+.1f; "
                      "start write %d ticks, stop write %d, pointer polls %d" % (
                          run, exp, tps, p, ((p - exp + 16384) % 32768) - 16384, dstart, dstop, n))
            off = [((p - run / tps + 16384) % 32768) - 16384 for run, p, _, _, _ in pts]
            print("  offset pointer - run/%d over %d runs: min %+.1f max %+.1f samples" % (tps, len(off), min(off), max(off)))
    finally:
        c.restore()


def cmd_run(c, a):
    d = c.d
    freq = a.freq or 2405 + 5 * (a.channel - 11)
    st = dict(nproc=0, nsamp=0, cyc=0, trig=0, chip_ok=0, chip_bad=0, host_ok=0, same=0, t_demod=0.0, n_demod=0)
    if os.path.exists(Z.STATE):
        c.restore()
    c.save_state()
    try:
        c.fast_read(True)
        c.tune(freq)
        if a.bw != 20:
            c.set_bw(a.bw)
        c.dump_prepare()
        fs = c.fs * 1e6
        v = sorted((d.r32(Z.R_GAIN) >> 8) & 0xFF for _ in range(150))
        thr = v[len(v) // 2] - 0x20
        print("# %d MHz, bw %d, %.0f Msps, gain idle 0x%02x, trigger below 0x%02x, mode %s" % (
            freq, a.bw, c.fs, v[len(v) // 2], thr, a.mode), file=sys.stderr)
        pc = time.perf_counter
        t_end = pc() + a.seconds
        while pc() < t_end:
            ta, tb = c.dump_start()
            t_act = None
            if a.mode == "blind":
                time.sleep(NW / fs * 1.02 + 0.0005); t_act = pc()
            else:
                t_cyc = pc() + 0.5
                while True:
                    g = (d.r32(Z.R_GAIN) >> 8) & 0xFF; now = pc()
                    if t_act is None:
                        if g < thr:
                            t_act = now
                        elif now > t_cyc:
                            break
                    elif g >= thr or now - t_act > 0.0052:
                        break
            d.w32(Z.R004, c.ctl | 8)
            ran = pc() - tb
            e = c.pointer()
            c.dump_release()
            st["cyc"] += 1
            if t_act is None:
                continue
            st["trig"] += 1
            n = NW if ran * fs > NW else e + 1          # the writer starts at word 0: older words are stale
            if a.mode == "trig" and not a.full:         # only the tail that can hold the burst
                n = min(n, int((pc() - t_act + 0.003) * fs))
            start = (e + 1 - n) % NW
            frames, inf = demod(d, c.fs, start, n, a.chunk, gate=0 if a.nogate else 1)
            st["nproc"] += inf["nproc"]; st["nsamp"] += n
            st["t_demod"] += inf["t"]; st["n_demod"] += 1
            wall = time.time()
            for f in frames:
                st["chip_ok" if f["fcs_ok"] else "chip_bad"] += 1
                if f["fcs_ok"] or a.bad:
                    print("%.4f chip len=%d fcs=%s sfd_err=%d chip_err=%d ph=%d g=%d %s  (demod %.1f ms, %d calls)" % (
                        wall, f["len"], "ok" if f["fcs_ok"] else "BAD", f["sfd_err"], f["chip_err"], f["phase"],
                        f["gain"], f["psdu"].hex(), inf["t"] * 1e3, inf["calls"]), flush=True)
            if a.check:
                raw = c.read_words(start, n)
                ref = [f for f in zbrx_dec.decode(raw, c.fs) if f["fcs_ok"]]
                chip = [f["psdu"] for f in frames if f["fcs_ok"]]
                st["host_ok"] += len(ref)
                st["same"] += sum(1 for f in ref if f["psdu"] in chip)
                if sorted(f["psdu"] for f in ref) != sorted(chip):
                    print("# MISMATCH host %s chip %s" % ([f["psdu"].hex() for f in ref], [p.hex() for p in chip]),
                          flush=True)
                    if a.save:
                        os.makedirs(a.save, exist_ok=True)
                        open(os.path.join(a.save, "mm_%d_fs%d.bin" % (st["trig"], int(c.fs))), "wb").write(raw)
    finally:
        c.restore()
        print("# cycles %d, triggers %d, chip: fcs ok %d, bad %d; host check: fcs ok %d, same PSDU on chip %d; "
              "on-chip demod %.1f ms avg, demodulated %d of %d samples" % (st["cyc"], st["trig"], st["chip_ok"], st["chip_bad"], st["host_ok"],
                                            st["same"], 1e3 * st["t_demod"] / max(1, st["n_demod"]), st["nproc"], st["nsamp"]), file=sys.stderr)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("cmd", choices=("install", "uninstall", "status", "timing", "run", "spin", "cal", "holes", "listen"))
    ap.add_argument("--channel", type=int, default=26)
    ap.add_argument("--freq", type=int, default=0)
    ap.add_argument("--bw", type=int, default=5, choices=(5, 10, 20))
    ap.add_argument("--seconds", type=float, default=20)
    ap.add_argument("--chunk", type=int, default=4096)
    ap.add_argument("--mode", default="trig", choices=("trig", "blind"))
    ap.add_argument("--check", action="store_true")
    ap.add_argument("--zb", nargs="*", default=[], help="listen: demodulator settings, e.g. qmax=0 kthr=8 tmo=640")
    ap.add_argument("--slice", type=float, default=500, help="listen: ms per stub call")
    ap.add_argument("--guard", type=int, default=1500, help="listen: samples around a bank boundary with both banks owned")
    ap.add_argument("--behind", default="skip", choices=("freeze", "skip", "skipidle"), help="listen: what to do when the reader is behind and no frame is in progress")
    ap.add_argument("--rate", type=int, default=0, choices=(0, 4), help="listen: 4 = dump at 4 Msps (with --bw 5)")
    ap.add_argument("--stop", action="store_true", help="listen: stop the dump engine at the end of every stub call (old behaviour)")
    ap.add_argument("--fixgain", type=int, default=-1, help="listen: use RF gain table row N for every AGC index (fixed gain)")
    ap.add_argument("--snap", default="", help="listen: directory for ring snapshots taken when a frame fails its FCS")
    ap.add_argument("--hclk", type=int, default=240, choices=(160, 240), help="listen: core clock while listening, MHz (restored to 160 at the end)")
    ap.add_argument("--sensitive", action="store_true", help="listen: weak-signal mode: clock-line canceller, [1 2 1] pre-filter and the preamble detector. Costs 0.3-0.9 %% of strong frames (CPU), so it is off by default")
    ap.add_argument("--spur", default="", help="listen: clock-line canceller: auto (measure from idle rings), off, or f1[,f2] in Hz; default: auto with --sensitive, else off")
    ap.add_argument("--nofilt", action="store_true", help="listen: no I/Q pre-filter")
    ap.add_argument("--early", action="store_true", help="listen: return to the host as soon as a frame is decoded")
    ap.add_argument("--nogate", action="store_true", help="demodulate every sample (stage-1 behaviour)")
    ap.add_argument("--full", action="store_true", help="demodulate the whole ring, not only the burst tail")
    ap.add_argument("--bad", action="store_true")
    ap.add_argument("--save", default="")
    a = ap.parse_args()
    Z.install_signals()
    c = Z.Chip()
    d = c.d
    try:
        if a.cmd == "install":
            install(d)
        elif a.cmd == "uninstall":
            uninstall(d)
        elif a.cmd == "status":
            print("slot %08x (%s), next %08x, runs %d, stub bytes match: %s" % (
                d.r32(HOOK), "ours" if installed(d) else "not ours", d.r32(C_NEXT), d.r32(C_RUNS),
                d.block_read(BASE, len(stub_bytes())) == stub_bytes()))
        else:
            if not installed(d):
                raise SystemExit("stub not installed: rxdemod.py install")
            {"timing": lambda: cmd_timing(c), "run": lambda: cmd_run(c, a), "spin": lambda: cmd_spin(c),
             "cal": lambda: cmd_cal(c, a), "holes": lambda: cmd_holes(c, a), "listen": lambda: cmd_listen(c, a)}[a.cmd]()
    finally:
        c.close()


if __name__ == "__main__":
    main()
