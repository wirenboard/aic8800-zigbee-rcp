#!/usr/bin/env python3
"""Self-test of the virtual air of rcpd.py (SimRadio with --air) without OpenThread: two radios on a private hub.
Checks the address filter, the automatic ACK, frame pending in the ACK to a Data Request, retries and NO_ACK."""
import asyncio, os, struct, subprocess, sys, time
here = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(here, "..", "host"))
import rcpd

PORT = int(os.environ.get("AIRPORT", 9981))
bad = 0


def frame(fcf, seq, rest):
    b = struct.pack("<HB", fcf, seq) + rest
    return b + struct.pack("<H", rcpd.fcs154(b))


def check(name, got, want):
    global bad
    ok = got == want; bad += not ok
    print("%-62s %s" % (name, "ok" if ok else "FAIL: got %r, want %r" % (got, want)))


async def run(hubargs, tests):
    hub = subprocess.Popen([sys.executable, os.path.join(here, "airhub.py"), "--listen", "127.0.0.1:%d" % PORT] + hubargs, stderr=subprocess.DEVNULL)
    await asyncio.sleep(0.3)
    try:
        a, b = rcpd.SimRadio(lambda s: None), rcpd.SimRadio(lambda s: None)
        for r, sa, la in ((a, 0x1111, bytes(range(1, 9))), (b, 0x2222, bytes(range(0x11, 0x19)))):
            r.air = "127.0.0.1:%d" % PORT; await r.start()
            r.configure(channel=15, pan=0xABCD, saddr=sa, laddr=la, enabled=True)
        await asyncio.sleep(0.1)
        await tests(a, b)
        await a.stop(); await b.stop()
    finally:
        hub.kill(); hub.wait()


def rxn(r):
    n = 0
    while not r.rxq.empty():
        r.rxq.get_nowait(); n += 1
    return n


async def plain(a, b):
    S = lambda dst, src=0x1111, pan=0xABCD: struct.pack("<HHH", pan, dst, src)
    check("data, short dst, AR: OK", await a.tx(frame(0x8861, 1, S(0x2222) + b"x"), 15, retries=3), 0)
    check("  delivered once, one ACK sent", (rxn(b), b.stat["acks"]), (1, 1))
    check("data, wrong short dst, AR: NO_ACK", await a.tx(frame(0x8861, 2, S(0x3333) + b"x"), 15, retries=3), 17)
    check("  not delivered, 4 attempts", (rxn(b), a.stat["retries"], b.stat["filtered"]), (0, 3, 4))
    check("data, wrong PAN: NO_ACK", await a.tx(frame(0x8861, 3, S(0x2222, pan=0x1234) + b"x"), 15, retries=0), 17)
    check("data, other channel: NO_ACK", await a.tx(frame(0x8861, 4, S(0x2222) + b"x"), 16, retries=0), 17)
    st = await a.tx(frame(0x8841, 5, S(0xFFFF) + b"x"), 15); await asyncio.sleep(0.05)
    check("broadcast, no AR: OK, delivered", (st, rxn(b)), (0, 1))
    check("broadcast PAN + broadcast dst, AR set: delivered, no ACK", (await a.tx(frame(0x8861, 6, S(0xFFFF, pan=0xFFFF) + b"x"), 15), rxn(b)), (17, 1))
    ext = struct.pack("<H", 0xABCD) + bytes(range(0x11, 0x19)) + bytes(range(1, 9))
    check("data, extended dst and src, AR: OK", (await a.tx(frame(0xCC61, 7, ext + b"x"), 15), rxn(b)), (0, 1))
    rxn(b)
    check("Data Request (short): OK with frame pending", await a.tx(frame(0x8863, 8, S(0x2222) + b"\x04"), 15), 0x100)
    check("Data Request (extended src): OK with frame pending", await a.tx(frame(0xC863, 9, struct.pack("<HH", 0xABCD, 0x2222) + bytes(range(1, 9)) + b"\x04"), 15), 0x100)
    check("other MAC command: OK, no frame pending", await a.tx(frame(0x8863, 10, S(0x2222) + b"\x07"), 15), 0)
    check("secured 2006 Data Request: frame pending 0 (as the chip)", await a.tx(frame(0x986B, 11, S(0x2222) + b"\x0d" + bytes(4) + b"\x01\x04" + bytes(4)), 15), 0)
    rxn(b)
    # frame version 2015, extended to extended with PAN ID compression: no PAN ID at all
    check("2015 data, ext/ext, no PAN IDs, AR: OK", (await a.tx(frame(0xEC61, 12, bytes(range(0x11, 0x19)) + bytes(range(1, 9)) + b"x"), 15), rxn(b)), (0, 1))
    check("2015 data, short/short, dst PAN only, AR: OK", (await a.tx(frame(0xA861, 13, S(0x2222) + b"x"), 15), rxn(b)), (0, 1))
    rxn(b); b.configure(promisc=True)
    check("promiscuous peer: frame for another node delivered, no ACK", (await a.tx(frame(0x8861, 14, S(0x3333) + b"x"), 15), rxn(b)), (17, 1))
    b.configure(promisc=False, enabled=False)
    check("peer radio disabled: NO_ACK", (await a.tx(frame(0x8861, 15, S(0x2222) + b"x"), 15, retries=1), rxn(b)), (17, 0))
    b.configure(enabled=True)
    # both directions at once: the ACK does not go through tx(), so nothing can deadlock
    r = await asyncio.gather(a.tx(frame(0x8861, 16, S(0x2222) + b"x"), 15), b.tx(frame(0x8861, 16, S(0x1111, src=0x2222) + b"x"), 15))
    check("simultaneous AR frames in both directions", r, [0, 0])


async def lossy(a, b):
    S = struct.pack("<HHH", 0xABCD, 0x2222, 0x1111)
    r = [await a.tx(frame(0x8861, i, S + b"x"), 15, retries=3) for i in range(6)]
    check("every 2nd frame lost: all OK after a retry", (r, a.stat["retries"] > 0, a.stat["noack"]), ([0] * 6, True, 0))
    check("  the receiver sees the duplicates of lost ACKs only (none here)", rxn(b), 6)


async def noacks(a, b):
    S = struct.pack("<HHH", 0xABCD, 0x2222, 0x1111)
    check("all ACKs lost: NO_ACK after 1 + 3 attempts, 4 copies delivered", (await a.tx(frame(0x8861, 1, S + b"x"), 15, retries=3), rxn(b)), (17, 4))


asyncio.run(run([], plain))
asyncio.run(run(["--drop-nth", "2"], lossy))
asyncio.run(run(["--drop-acks"], noacks))
print("FAILED: %d" % bad if bad else "all ok")
sys.exit(bool(bad))
