#!/usr/bin/env python3
"""Spinel RCP daemon: the host-side half of the AIC8800 802.15.4 radio co-processor.

  rcpd.py [--listen 127.0.0.1:9999] [--radio sim|aic] [--channel N] [-v]

It serves the Spinel subset that zigbee-on-host (and an OpenThread-style host) uses, over TCP (HDLC-lite framing);
point the host at tcp://127.0.0.1:9999.  The radio is a pluggable object:
  sim - no hardware: a simulated radio, optionally on a virtual air shared with other daemons (--air)
  aic - the resident stub on the AIC8800D80 (aicboot.py and rxdemod.py install first)
Time-critical things (ACK, CSMA-CA, retries, address filter) are done by the chip, not here.
The TCP port has no authentication: do not expose it to an untrusted network."""
import argparse, asyncio, os, struct, sys, tempfile, time

DUMPDIR = os.environ.get("AIC_DUMPDIR", tempfile.gettempdir())      # debug captures (--snap, event log)

# ---- Spinel ----
CMD_NOOP, CMD_RESET, CMD_PROP_GET, CMD_PROP_SET, CMD_PROP_IS = 0, 1, 2, 3, 6
P_LAST_STATUS, P_PROTOCOL_VERSION, P_NCP_VERSION, P_INTERFACE_TYPE, P_CAPS, P_HWADDR = 0, 1, 2, 3, 5, 8
P_PHY_ENABLED, P_PHY_CHAN, P_PHY_CHAN_SUPPORTED, P_PHY_CCA_THRESHOLD, P_PHY_TX_POWER, P_PHY_RSSI, P_PHY_RX_SENSITIVITY = (
    0x20, 0x21, 0x22, 0x24, 0x25, 0x26, 0x27)
P_MAC_SCAN_STATE, P_MAC_SCAN_MASK, P_MAC_SCAN_PERIOD = 0x30, 0x31, 0x32
P_MAC_LADDR, P_MAC_SADDR, P_MAC_PANID, P_MAC_RAW_STREAM_ENABLED, P_MAC_PROMISCUOUS, P_MAC_ENERGY_SCAN_RESULT = (
    0x34, 0x35, 0x36, 0x37, 0x38, 0x39)
P_MAC_RX_ON_WHEN_IDLE = 0x3B
P_STREAM_DEBUG, P_STREAM_RAW = 0x70, 0x71
P_RCP_API_VERSION, P_RCP_MIN_HOST_API_VERSION = 0xB0, 0xB1
P_RADIO_CAPS = 0x120B
def fcs154(d):
    """802.15.4 FCS (CRC-16 ITU-T, initial value 0)"""
    c = 0
    for b in d:
        c ^= b
        for _ in range(8):
            c = (c >> 1) ^ (0x8408 if c & 1 else 0)
    return c


SRC_MATCH = (0x1303, 0x1304, 0x1305)             # MAC_SRC_MATCH_ENABLED, _SHORT_ADDRESSES, _EXTENDED_ADDRESSES
ST_OK, ST_FAILURE, ST_UNIMPLEMENTED, ST_INVALID_ARGUMENT, ST_BUSY, ST_PROP_NOT_FOUND, ST_NO_ACK, ST_CCA_FAILURE = 0, 1, 2, 3, 12, 13, 17, 18
ST_RESET_POWER_ON = 112
CAP_802_15_4_2450_OQPSK, CAP_CONFIG_RADIO, CAP_MAC_RAW = 24, 34, 513
# OT_RADIO_CAPS_*: ACK_TIMEOUT 1, ENERGY_SCAN 2, TRANSMIT_RETRIES 4, CSMA_BACKOFF 8
import macsec
# ack-timeout, tx-retries, CSMA-backoff; tx-security and tx-timing are done here in the daemon (Thread 1.2+ needs them)
RADIO_CAPS = 1 | 4 | 8 | ((0x20 | 0x40) if macsec.AESCCM else 0)
P_RCP_MAC_KEY, P_RCP_MAC_FRAME_COUNTER, P_RCP_TIMESTAMP = 0x800, 0x801, 0x802


def pack_uint(v):
    out = bytearray()
    while True:
        b = v & 0x7F; v >>= 7
        out.append(b | (0x80 if v else 0))
        if not v:
            return bytes(out)


def unpack_uint(data, off=0):
    v = s = 0
    while True:
        b = data[off]; off += 1
        v |= (b & 0x7F) << s; s += 7
        if not b & 0x80:
            return v, off


def crc16(data, crc=0xFFFF):
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = (crc >> 1) ^ 0x8408 if crc & 1 else crc >> 1
    return crc ^ 0xFFFF


def hdlc_encode(payload):
    out = bytearray([0x7E])
    for b in bytes(payload) + struct.pack("<H", crc16(payload)):
        if b in (0x7E, 0x7D, 0x11, 0x13, 0xF8):
            out += bytes([0x7D, b ^ 0x20])
        else:
            out.append(b)
    out.append(0x7E)
    return bytes(out)


class HdlcReader:
    def __init__(self):
        self.buf = bytearray(); self.esc = False; self.bad = 0

    def feed(self, data):
        frames = []
        for b in data:
            if b == 0x7E:
                if len(self.buf) >= 3:
                    f = bytes(self.buf)
                    if crc16(f[:-2]) == struct.unpack("<H", f[-2:])[0]:
                        frames.append(f[:-2])
                    else:
                        self.bad += 1
                self.buf.clear(); self.esc = False
            elif b == 0x7D:
                self.esc = True
            else:
                self.buf.append(b ^ 0x20 if self.esc else b); self.esc = False
        return frames


# ---- radios ----
def mac_addressing(p):
    """Addressing fields of a MAC frame (psdu), frame versions 2003 / 2006 / 2015. Returns None if it cannot be
    parsed, else (dst PAN or None, dst address or None, src PAN or None, src address or None, offset of what follows).
    Addresses are as on air: int for short, 8 bytes (little-endian) for extended."""
    fcf = p[0] | p[1] << 8; pc, ver, dam, sam = fcf >> 6 & 1, fcf >> 12 & 3, fcf >> 10 & 3, fcf >> 14 & 3
    if dam == 1 or sam == 1 or ver == 3:
        return None
    o = 2 if (ver == 2 and fcf & 0x100) else 3          # sequence number suppression
    if ver < 2:
        dpan, span = bool(dam), bool(sam) and not (pc and dam)
    elif not dam and not sam:
        dpan, span = bool(pc), False
    elif not sam:
        dpan, span = not pc, False
    elif not dam:
        dpan, span = False, not pc
    elif dam == 3 and sam == 3:
        dpan, span = not pc, False
    else:
        dpan, span = True, not pc
    out = []
    for pan, am in ((dpan, dam), (span, sam)):
        n = 2 * pan + (0, 0, 2, 8)[am]
        if o + n > len(p) - 2:
            return None
        out.append(p[o] | p[o + 1] << 8 if pan else None)
        a = p[o + 2 * pan:o + n]
        out.append(None if not am else a[0] | a[1] << 8 if am == 2 else bytes(a))
        o += n
    return out[0], out[1], out[2], out[3], o


def secured_data_request(p):
    """A Data Request with MAC security, frame version 2003 / 2006: the command identifier is in the clear after
    the auxiliary security header. Thread data polls are such frames. rcp.c mac_filter and Rcp.frame_meta look for
    the identifier right after the addressing fields, so they do not see these (the ACK goes out with frame
    pending = 0 and a sleepy Thread child gets nothing); the simulated radio does the same unless --fp-secured."""
    fcf = p[0] | p[1] << 8; a = mac_addressing(p)
    if fcf & 0x3007 != 0x0003 and fcf & 0x3007 != 0x1003 or not fcf & 0x08 or a is None or a[4] >= len(p) - 2:
        return False
    o = a[4] + 5 + (0, 1, 5, 9)[p[a[4]] >> 3 & 3]
    return o < len(p) - 2 and p[o] == 0x04


class SimRadio:
    """no hardware: receives what is injected. Without --air every transmission is accepted and only logged.
    With --air host:port (tests/airhub.py) the frames go to the other daemons on the same hub and channel, and the
    radio does what the MAC loop on the chip does (rcp.c mac_filter): address filter, immediate ACK, wait for the
    ACK of our own frames with retries. No timing, CCA or collisions."""
    name = "SIM"
    rx_sensitivity = -90
    ack_wait = 0.03                                      # s; the peer answers within the same event loop turn

    def __init__(self, log):
        self.log = log; self.rxq = asyncio.Queue(); self.cfg = dict(channel=11, pan=0xFFFF, saddr=0xFFFE, laddr=bytes(8), promisc=False, enabled=False)
        self.sent = []
        self.air = None; self.hwaddr = None; self.sock = None; self.ackfut = None; self.fp_secured = False
        self.id = struct.pack("<I", (id(self) ^ int(time.time() * 1e6)) & 0xFFFFFFFF)
        self.stat = dict(tx=0, retries=0, noack=0, rx=0, acks=0, filtered=0)

    async def start(self):
        if self.air:
            host, port = self.air.rsplit(":", 1); radio = self
            class Proto(asyncio.DatagramProtocol):
                def datagram_received(self, data, addr):
                    try:
                        radio.air_rx(data)
                    except Exception as e:
                        radio.log("air: %r on %s" % (e, data.hex()))
            self.sock, _ = await asyncio.get_running_loop().create_datagram_endpoint(Proto, remote_addr=(host, int(port)))
            self.sock.sendto(self.id + b"\0")            # registers with the hub
            self.log("air: hub %s, node %s" % (self.air, self.id.hex()))

    async def stop(self):
        if self.sock:
            self.log("air stats %s" % self.stat); self.sock.close()

    def configure(self, **kw):
        self.cfg.update(kw); self.log("radio config %s" % {k: (v.hex() if isinstance(v, bytes) else v) for k, v in kw.items()})

    async def tx(self, psdu, channel, csma=True, retries=0):
        """psdu with FCS. Returns a Spinel status; bit 8: the ACK had frame pending set."""
        self.sent.append(bytes(psdu)); self.log("radio TX ch %d: %s" % (channel, psdu.hex()))
        if self.sock is None:
            return ST_OK
        self.stat["tx"] += 1
        ar = len(psdu) >= 5 and psdu[0] & 0x20 and psdu[0] & 7 != 2
        for attempt in range(1 + (retries if ar else 0)):
            if ar:
                self.ackfut = (psdu[2], asyncio.get_running_loop().create_future())
            # the radio writes the FCS (the host leaves the two octets as they are), as the chip does
            self.sock.sendto(self.id + bytes([channel]) + bytes(psdu[:-2]) + struct.pack("<H", fcs154(psdu[:-2])))
            if not ar:
                return ST_OK
            try:
                return ST_OK | (0x100 if await asyncio.wait_for(self.ackfut[1], self.ack_wait) else 0)
            except asyncio.TimeoutError:
                self.stat["retries"] += 1
            finally:
                self.ackfut = None
        self.stat["retries"] -= 1; self.stat["noack"] += 1
        return ST_NO_ACK

    def mac_filter(self, p):
        """rcp.c mac_filter: bit 0 for the host, bit 1 acknowledge, bit 2 the ACK has frame pending, bit 3 an ACK.
        Frame version 2015 is parsed by its own addressing rules (the chip code knows only the 2006 layout)."""
        if len(p) < 5:
            return 0
        fcf = p[0] | p[1] << 8; typ = fcf & 7
        if typ == 2:
            return 8
        if typ > 3:
            return 0
        a = mac_addressing(p)
        if a is None:
            return 0
        dpan, dst, span, src, o = a; c = self.cfg; bc = False
        if dst is not None:
            if dpan is not None and dpan not in (c["pan"], 0xFFFF):
                return 0
            bc = dst == 0xFFFF
            if not (bc or dst == (c["saddr"] if isinstance(dst, int) else c["laddr"])):
                return 0
        elif typ == 0:
            bc = True                                    # beacon
        elif not (src is not None and c["saddr"] == 0 and span == c["pan"]):
            return 0                                     # source addressing only: for the PAN coordinator
        res = 1
        if fcf & 0x20 and not bc:
            res |= 2
            if typ == 3 and not fcf & 0x08 and o < len(p) - 2 and p[o] == 0x04:
                res |= 4                                 # Data Request: frame pending always 1
            elif self.fp_secured and secured_data_request(p):
                res |= 4                                 # what the chip does not do yet: see secured_data_request
        return res

    def air_rx(self, data):
        ch, p = data[4], data[5:]; c = self.cfg
        if data[:4] == self.id or not c["enabled"] or ch != c["channel"] or len(p) < 3 or fcs154(p[:-2]) != p[-2] | p[-1] << 8:
            return
        f = 1 if c["promisc"] else self.mac_filter(p)
        if f & 8:                                        # an ACK: ours if we are waiting for this sequence number
            if self.ackfut and p[2] == self.ackfut[0] and not self.ackfut[1].done():
                self.ackfut[1].set_result(bool(p[0] & 0x10))
            return
        if f & 2:
            ack = bytes([0x12 if f & 4 else 0x02, 0x00, p[2]])
            self.sock.sendto(self.id + bytes([ch]) + ack + struct.pack("<H", fcs154(ack))); self.stat["acks"] += 1
        if f & 1:
            self.stat["rx"] += 1; self.inject(p)
        else:
            self.stat["filtered"] += 1

    def inject(self, psdu, rssi=-50):
        self.rxq.put_nowait((bytes(psdu), rssi, 255, time.time()))

    async def rssi(self): return -95


class AicRadio:
    """AIC8800D80 through the resident stub (rxdemod.py install first).
    The MAC loop runs on the chip (rcp.c): address filter, auto-ACK, CSMA-CA, retries and the ACK wait."""
    name = "AIC8800D80"
    rx_sensitivity = -85

    def __init__(self, log, slice_ms=2, pairs=False):
        # pairs: engine at 40 Mwords/s (bank 0.41 ms): ACK in time for short frames too, but 40-50 % of frames are lost
        # without the aligned capture (live); kept for experiments
        self.pairs = pairs
        self.live = 32          # rcp_t.flags: 16 burst-end stop, 32 aligned capture
        self.pskip = 26         # preamble part skipped at the start of an aligned capture, units of 3.2 us
        self.pend = 0x183DC4    # firmware word that is non-zero while a host message waits (rcp.h); 0 = short calls
        self.forcepromisc = False; self.txdelay = 0; self.waiting = False; self.dev = None
        self.statt = 0; self.statprev = None          # STAT log line every 30 s (loop_app)
        self.unheard = []; self.lastacked = None    # lateness of ACKs that had to be repeated (same frame came again)
        self.q = []             # per received frame: chip errors, SFD errors, timing phase, gain index, length
        self.snap = 0; self.snapn = 0; self.snapreq = False; self.snapt = 0; self.arg3 = 0   # debug: captures without sync to save
        self.S = None; self.xlock = __import__("threading").Lock(); self.txitem = None
        self.txrf = None
        self.txamp = 0
        self.sm_en = False; self.sm = []                  # source match (rcp_t.sm_n / sm): Data Request ACKs get frame pending only for these
        self.ackmargin = 40     # us added to the 192 us ACK turnaround
        self.zbkw = {}          # demodulator parameters to override (zb_t fields)
        self.dbgx = False
        self.xflags = 0         # extra rcp_t.flags bits: 0x1000000 = aligned capture stays at 20 Msps; 0x40 = no idle
                                # pre-gate (the reader then falls behind under traffic); 0x80 = event log;
                                # soft layout: 2 = continuous search, 0x42 = by the spare core
        self.linger = 0         # x 100 us to keep listening after a transmission before reporting its status (no gain measured)
        import threading, queue
        here = os.path.dirname(os.path.abspath(__file__))
        sys.path.insert(0, here)
        import rxdemod, zbrx_chip
        self.R, self.Z = rxdemod, zbrx_chip
        self.log = log; self.rxq = asyncio.Queue(); self.slice_ms = slice_ms
        self.cfg = dict(channel=11, pan=0xFFFF, saddr=0xFFFE, laddr=bytes(8), promisc=False, enabled=False, txpower=0)
        self.cmds = queue.Queue(); self.thread = threading.Thread(target=self._run, daemon=True); self.loop = None
        self.stats = dict(calls=0, frames=0, bad=0, tx=0, stops=0); self.acklate = []; self.txdur = []

    async def start(self):
        self.loop = asyncio.get_running_loop(); self.thread.start()

    async def stop(self):
        self.cmds.put(("quit", None, None)); self._kick()

    def configure(self, **kw):
        self.cfg.update(kw); self.cmds.put(("cfg", dict(self.cfg), None)); self._kick()

    async def tx(self, psdu, channel, csma=True, retries=0):
        fut = self.loop.create_future(); item = (bytes(psdu), bool(csma), min(int(retries), 15))
        if self.pend and self.tx_now(item, fut):
            return await fut
        self.cmds.put(("tx", item, fut)); self._kick()
        return await fut

    def sm_data(self):
        # more addresses than the chip's table holds: no table (0 = frame pending for every Data Request), never a cut list
        n = (1 + len(self.sm)) if self.sm_en and len(self.sm) <= 16 else 0
        return struct.pack("<I16H", n, *(self.sm[:16] + [0] * (16 - len(self.sm[:16]))))

    def sm_push(self):
        """the source match table to the chip at once (a block write; its confirm is skipped by the USB thread, any
        message ends a long call early, which the pipeline takes as an ordinary return)"""
        if self.dev is None or self.S is None:
            return
        from aicusb import MEM_BLOCK_WRITE
        data = self.sm_data()
        with self.xlock:
            self.dev.send(MEM_BLOCK_WRITE, struct.pack("<II", self.R.BASE + self.R.LAY["rcp"] + 3460, len(data)) + data)

    def tx_now(self, item, fut):
        """the transmit request goes to the chip from this thread, at once (see loop_app); False = not possible now"""
        S = self.S
        with self.xlock:
            if S is None or not S["ready"] or S["txstate"] or S["out"] < 1:
                return False
            S["fut"] = fut; self.txitem = item; self.stats["tx"] += 1
            self.request(item); S["txstate"] = 2; S["txskip"] = S["rpend"]; S["inflight"] = True
            self.T(); self.T(); S["ignore"] += 2
        return True

    async def rssi(self):
        return -95

    def _kick_now(self):
        from aicusb import MEM_WRITE
        self.dev.send(MEM_WRITE, struct.pack("<II", 0x19AFF0, 0))

    def _kick(self):
        """called from the daemon's thread after it has queued a command: if the USB thread is waiting for a long
        stub call to return, any message to the chip makes the call end (rcp_t.pend); its confirm is skipped"""
        if self.waiting and self.dev is not None:
            from aicusb import MEM_WRITE
            try:
                self.dev.send(MEM_WRITE, struct.pack("<II", 0x19AFF0, 0))      # scratch word behind rcp_t
            except Exception as e:
                self.log("kick: %r" % (e,))

    # ---- USB thread ----
    def _run(self):
        """The MAC loop runs on the chip (stub command 0x400). The exchange is a pipeline: while call n runs, the
        read of its results, an optional transmit request and the trigger of call n + 1 are already queued in the
        chip, so the pause between two calls is a few hundred microseconds and the dump engine is not restarted."""
        R, Z = self.R, self.Z
        from aicusb import MEM_WRITE, MEM_BLOCK_WRITE, MEM_BLOCK_READ, MEM_MASK_WRITE
        c = Z.Chip(); d = c.d; up = False; chan = None; self.dev = d
        RCP = R.BASE + R.LAY["rcp"]; NRD = 1024 if self.pend else 320       # the whole output buffer: what is not read is never released
        trig = lambda: d.send(MEM_MASK_WRITE, struct.pack("<III", R.C_TRIG, 0, 0))
        def filt(cfg):
            hdr = struct.pack("<3I", (1 if cfg["promisc"] or self.forcepromisc else 0) | (8 if self.pairs else 0) | (self.live if self.live else 0) | (self.ackmargin // 4 & 0xFF) << 8 | (self.linger & 0xFF) << 16 | self.xflags, cfg["pan"], cfg["saddr"]) + cfg["laddr"]
            for i in range(0, 20, 4):
                d.w32(RCP + i, struct.unpack_from("<I", hdr, i)[0])
        def bring_up(cfg):
            nonlocal up, chan
            ch = cfg["channel"]
            if os.path.exists(Z.STATE): c.restore()
            c.save_state()
            c.fast_read(True); c.tune(2405 + 5 * (ch - 11)); c.set_bw(5); c.dump_prepare()
            R.hclk(d, 240)
            R.zb_config(d, c.fs, **{"use": R.USE[5] | 0x20000000 | (0x08000000 if self.pairs else 0), **self.zbkw})   # raw decoder (+ paired engine words)
            d.w32(R.zoff("out"), R.OUT + 64); d.w32(R.zoff("out_cap"), R.OUTCAP - 64)
            for nm in ("floor", "nburst", "ntmo", "nquick", "nproc", "nsync"):
                d.w32(R.zoff(nm), 0)
            filt(cfg)
            for o in list(range(20, 32, 4)) + list(range(160, 192, 4)):
                d.w32(RCP + o, 0)
            d.w32(RCP + 192, self.pend)
            for i in range(0, 36, 4):                                        # source match table (rcp_t.sm_n, sm)
                d.w32(RCP + 3460 + i, struct.unpack_from("<I", self.sm_data(), i)[0])
            d.w32(0x19AFF4, 0); d.w32(0x19AFFC, 0)                          # event log index (rcp.c EV)
            for o in range(196, 228, 4):
                d.w32(RCP + o, 0)
            for i, v in enumerate([int((50 if self.pend else self.slice_ms) * 1e-3 * 60e6), 0x01 if self.pairs else 0x21, RCP, (2 | 4 if self.pend else 1 | 2) | (600 << 8 if self.pairs else 0) | self.pskip << 24]):
                d.w32(R.zoff("out_len"), 0); d.w32(R.zoff("nframes"), 0)
                d.w32(R.C_ARG + 4 * i, v)
            d.w32(R.CB + 44, 0); d.w32(R.C_CMD, 0x400)
            up = True; chan = ch
            self.arg3 = d.r32(R.C_ARG + 12); self.snapt = time.time() + self.snapdelay
            self.log("radio up on channel %d" % ch)
        def stand_down():
            d.w32(R.C_CMD, 0); d.w32(R.CB + 44, 0); d.w32(Z.R004, 0)
        def loop_app():
            """Exchange with one trigger always queued in the firmware behind the running stub call (rcp.c, arg3 bit
            2): when a call returns (frame, transmission done, time limit) the next one starts 0.05 ms later
            without waiting for this slow thread. On every such return ("event"): read the output buffer and send
            two triggers - the queued call returns when it sees them (that return is swallowed), the first new one
            runs, the second waits behind it. The triggers carry what has been read (generation, bytes); the chip
            empties its buffer only after that.
            A transmit request is sent by the daemon's thread itself (tx_now): request block and two triggers.
            The running call and the queued one return at once (both swallowed), the first new trigger transmits.
            Nothing is sent to the chip while it transmits: USB traffic stretches its chip loop."""
            from aicusb import MEM_READ
            import queue as _q
            nonlocal up, chan
            S = self.S = dict(out=0, ignore=0, rpend=0, txstate=0, txskip=0, inflight=False, fut=None, ready=False)
            seen = self.seen = [0xFFFF, 0]; acks = 0
            def T():
                d.send(MEM_MASK_WRITE, struct.pack("<III", R.C_TRIG, (seen[0] << 16 | seen[1]) & 0xFFFFFFFF, 0)); S["out"] += 1
            self.T = T
            def rx(timeout=2000):
                try:
                    r = d._in(timeout)
                except OSError:
                    return None
                if len(r) >= 12 and r[2] == 0x11:
                    rid, _, _, plen = struct.unpack_from("<HHHH", r, 4)
                    return rid, r[16:16 + plen]
                return 0, b""
            def drain():
                """stop the loop on the chip and swallow the confirms that are still on their way"""
                with self.xlock:
                    S["ready"] = False
                    d.send(MEM_WRITE, struct.pack("<II", R.C_CMD, 0)); d.send(MEM_READ, struct.pack("<I", R.C_RUNS))
                t_end = time.time() + 1.5; got = False
                while (S["out"] > 0 or not got) and time.time() < t_end:
                    m = rx(300)
                    if m is None:
                        continue
                    if m[0] == MEM_MASK_WRITE + 1: S["out"] -= 1
                    elif m[0] == MEM_READ + 1: got = True
                S["out"] = 0; S["ignore"] = 0; S["rpend"] = 0; S["inflight"] = False
                if S["txstate"] == 2:                   # the chip was stopped under a transmit request: again
                    S["txstate"] = 1
            def parse(pl):
                nonlocal acks
                blk = pl[8:8 + NRD]
                if len(blk) < 64:
                    return
                out_len, nframes, engine, txst, gen, nack, alate = struct.unpack_from("<7I", blk, 32)
                r8 = struct.unpack_from("<8I", blk, 0); dbg = struct.unpack_from("<I", blk, 60)[0]
                if dbg == 0xFEEDFACE:
                    self.snapreq = True                 # debug: a capture without sync is kept in the ring
                    return
                newack = nack != acks
                if newack:
                    acks = nack; self.acklate.append((round((alate - (1 << 32) if alate >> 31 else alate) / 60.0), dbg >> 28, round((dbg >> 14 & 0x3FFF) / 60.0), round(((dbg & 0x3FFF) - (0x4000 if dbg & 0x2000 else 0)) / 60.0), (r8[2] - r8[1]) & 0xFFFFFFFF))
                if not engine:
                    self.stats["stops"] += 1
                dropped = gen >> 16; gen &= 0xFFFF
                if gen == seen[0]:
                    o = seen[1]
                elif gen == (seen[0] + 1) & 0xFFFF:
                    o = max(0, seen[1] - dropped)       # the chip dropped what an earlier trigger acknowledged
                else:
                    o = 0
                if newack and out_len >= 15:
                    # the last record is the frame just acknowledged: the same frame again = the device did not hear the ACK
                    lo_ = 0; raw_ = blk[64:64 + out_len]
                    while lo_ + 12 <= len(raw_) and lo_ + ((12 + raw_[lo_] + 3) & ~3) < len(raw_):
                        lo_ += (12 + raw_[lo_] + 3) & ~3
                    key = bytes(raw_[lo_ + 12:lo_ + 12 + raw_[lo_]])
                    if self.lastacked is not None and key == self.lastacked[0]:
                        self.unheard.append(self.lastacked[1])
                    self.lastacked = (key, self.acklate[-1][0])
                raw = blk[64:]; lim = min(out_len, len(raw))
                while o + 12 <= lim:
                    ln = raw[o]; nxt = o + ((12 + ln + 3) & ~3)
                    if nxt > lim:
                        break                           # the rest comes with the next read
                    f = R.parse_frames(raw[o:nxt], nxt - o)[0]; o = nxt
                    if not f["fcs_ok"] or len(f["psdu"]) != f["len"]:
                        self.stats["bad"] += 1; continue
                    self.stats["frames"] += 1
                    self.q.append((f["chip_err"], f["sfd_err"], f["phase"], f["gain"], f["len"]))
                    rssi = int(-34 - 5 * (f["gain"] - 6.5))
                    # LQI from the share of wrong chips in the decided symbols: 255 = none, 0 = 20 % or more
                    chips = max(1, (f["len"] * 2 + 2) * 32)
                    lqi = max(0, min(255, int(round(255 * (1 - 5.0 * f["chip_err"] / chips)))))
                    self.loop.call_soon_threadsafe(self.rxq.put_nowait, (f["psdu"], rssi, lqi, time.time()))
                seen[0], seen[1] = gen, o
                with self.xlock:
                    S["rpend"] -= 1
                    if S["txstate"] == 2:
                        if S["txskip"]:
                            S["txskip"] -= 1            # this read was on its way before the request
                        elif txst & 0x80000000:
                            self.loop.call_soon_threadsafe(S["fut"].set_result, txst & 0x1FF); S["fut"] = None; S["txstate"] = 0
            def request(item):
                """transmit request: block write of rcp_t.tx_len .. tx_psdu (it resets the status too)"""
                psdu, csma, retries = item
                body = psdu[:-2]                         # the chip appends the FCS
                fl = (1 if csma else 0) | retries << 8 | 4 << 16
                if self.txrf is not None: fl |= 1 << 31 | (self.txrf & 0x3F) << 24 | (self.txrf >> 7 & 1) << 30   # test: TX gain (bits 0..5) and override (0x80) in 0x40344088
                if self.txamp: fl |= (self.txamp & 0xF) << 1                     # NCO amplitude (a << 8) | 0xFF
                req = struct.pack("<3I", len(body), fl, 0) + body; req += bytes(-len(req) % 4)
                d.send(MEM_BLOCK_WRITE, struct.pack("<II", RCP + 20, len(req)) + req)
            self.request = request
            held = []; queued = None
            while True:
                try:
                    while True:
                        it = self.cmds.get(block=not up and not held and queued is None)
                        if it[0] != "tx":
                            held.append(it)
                        elif not up or queued is not None or S["txstate"]:
                            self.loop.call_soon_threadsafe(it[2].set_result, ST_BUSY if up else ST_FAILURE)
                        else:
                            queued = it
                except _q.Empty:
                    pass
                while held:
                    what, arg, fut = held.pop(0)
                    if up:
                        drain()
                    if what == "quit":
                        return
                    if arg["enabled"] and (not up or arg["channel"] != chan):
                        if up:
                            stand_down()
                        bring_up(arg)
                    elif up:
                        stand_down(); filt(arg); d.w32(R.C_CMD, 0x400)
                    seen[0], seen[1] = 0xFFFF, 0
                if not up:
                    continue
                with self.xlock:
                    if S["out"] == 0:
                        if S["txstate"] == 1 or queued is not None:
                            # a request waiting from before the start: it goes first
                            if queued is not None:
                                S["fut"] = queued[2]; self.txitem = queued[1]; queued = None; self.stats["tx"] += 1
                            request(self.txitem); S["txstate"] = 2; S["txskip"] = S["rpend"]; S["inflight"] = True
                        T(); T()                        # one runs, one waits behind it
                        S["ready"] = True
                m = rx()
                if m is None:
                    continue
                rid, pl = m
                if rid == MEM_BLOCK_READ + 1 and len(pl) >= 40 and struct.unpack_from("<I", pl)[0] == RCP + 160:
                    # rcp_t.stat, read every 30 s (below): log the counters, with the share of the CCAs (128 us of the
                    # AGC gain before a transmission) that found the channel busy since the last line
                    st = struct.unpack_from("<8I", pl, 8); p_ = self.statprev or st; self.statprev = st
                    dtx, dbusy = (st[2] - p_[2]) & 0xFFFFFFFF, (st[3] - p_[3]) & 0xFFFFFFFF
                    dack = (st[0] - p_[0]) & 0xFFFFFFFF; ncca = max(1, dtx - dack + dbusy)
                    self.log("STAT transmissions %d (ACKs %d), CCA busy %d of ~%d (%.1f %%), decoded %d, filtered %d" % (
                        dtx, dack, dbusy, ncca, 100.0 * dbusy / ncca, (st[5] - p_[5]) & 0xFFFFFFFF, (st[1] - p_[1]) & 0xFFFFFFFF))
                    continue
                if rid == MEM_BLOCK_READ + 1:
                    parse(pl)
                    if self.snapreq:
                        self.snapreq = False; drain()
                        open(os.path.join(DUMPDIR, "nosync_%d.bin" % self.snapn), "wb").write(d.block_read(Z.RING, 4 * 32768)); self.snapn += 1
                        self.log("saved a capture without sync (%d)" % self.snapn)
                        d.w32(RCP + 196 + 20, 0); d.w32(R.OUT + 60, 0)
                        d.w32(R.C_ARG + 12, self.arg3 | (8 if self.snapn < self.snap else 0)); d.w32(R.C_CMD, 0x400)
                    continue
                if rid != MEM_MASK_WRITE + 1:
                    continue
                if self.snap and not self.snapn and self.snapt and time.time() > self.snapt:
                    self.snapt = 0; d.send(MEM_WRITE, struct.pack("<II", R.C_ARG + 12, self.arg3 | 8))
                with self.xlock:
                    S["out"] -= 1; self.stats["calls"] += 1
                    if S["ignore"]:
                        S["ignore"] -= 1; continue
                    S["inflight"] = False
                    d.send(MEM_BLOCK_READ, struct.pack("<II", R.OUT, NRD)); S["rpend"] += 1
                    if time.time() - self.statt >= 30 and not S["txstate"] and queued is None:
                        self.statt = time.time(); d.send(MEM_BLOCK_READ, struct.pack("<II", RCP + 160, 32))
                    if queued is not None and not S["txstate"]:
                        S["fut"] = queued[2]; self.txitem = queued[1]; queued = None; self.stats["tx"] += 1
                        request(self.txitem); S["txstate"] = 2; S["txskip"] = S["rpend"]; S["inflight"] = True
                    T(); T(); S["ignore"] += 1
        txfut = None; txstate = 0                   # 0 none, 1 request queued, 2 the chip has it, 3 clearing
        running = False                             # a trigger is outstanding
        acks = 0
        try:
            if self.pend:
                loop_app()
                return
            while True:
                # commands from the daemon. Anything but a transmit needs the pipeline drained first
                try:
                    while True:
                        what, arg, fut = self.cmds.get(block=not up, timeout=None) if not up else self.cmds.get_nowait()
                        if what == "tx":
                            if not up or txfut is not None:
                                self.loop.call_soon_threadsafe(fut.set_result, ST_BUSY if up else ST_FAILURE); continue
                            txfut = fut; txpsdu = arg[0][:-2]; txflags = (1 if arg[1] else 0) | arg[2] << 8 | 4 << 16   # CSMA-CA, frame retries, 4 backoffs
                            if self.txrf is not None: txflags |= 1 << 31 | (self.txrf & 0x3F) << 24 | (self.txrf >> 7 & 1) << 30   # test: TX gain (bits 0..5) and override (0x80) in 0x40344088
                            if self.txamp: txflags |= (self.txamp & 0xF) << 1                # NCO amplitude (a << 8) | 0xFF
                            txstate = 1; self.stats["tx"] += 1               # (the chip appends the FCS)
                            continue
                        if running:
                            d.r32(R.C_RUNS); running = False     # any message makes a long call return (rcp_t.pend)
                        if what == "quit":
                            return
                        if arg["enabled"] and (not up or arg["channel"] != chan):
                            if up:
                                stand_down()
                            bring_up(arg)
                        elif up:
                            stand_down(); filt(arg); d.w32(R.C_CMD, 0x400)
                except Exception as e:
                    if e.__class__.__name__ != "Empty":
                        raise
                if not up:
                    continue
                # queued behind the running call (or run at once if none is running): read the results, hand over /
                # clear a transmit request, start the next call
                d.send(MEM_BLOCK_READ, struct.pack("<II", R.OUT, NRD))
                wr = None
                if txstate == 1:
                    req = struct.pack("<3I", len(txpsdu), txflags, 0) + txpsdu
                    req += bytes(-len(req) % 4)
                    d.send(MEM_BLOCK_WRITE, struct.pack("<II", RCP + 20, len(req)) + req); wr = MEM_BLOCK_WRITE; txstate = 2; txseen = 0
                elif txstate == 3:
                    d.send(MEM_WRITE, struct.pack("<II", RCP + 20, 0)); wr = MEM_WRITE; txstate = 0
                trig()
                if running:
                    d.recv_cfm(MEM_MASK_WRITE + 1)
                running = True; self.stats["calls"] += 1
                p = d.recv_cfm(MEM_BLOCK_READ + 1)
                if wr is not None:
                    d.recv_cfm(wr + 1)
                if self.pend and wr != MEM_BLOCK_WRITE:
                    # long calls: nothing is sent while the chip listens. The call returns by itself when it has a
                    # frame; a transmit request (or anything else we send) makes it return within a millisecond
                    # (the daemon's thread sends a short message when it queues a command: _kick)
                    self.waiting = True
                    if self.cmds.empty():
                        d.recv_cfm(MEM_MASK_WRITE + 1, timeout=1000); running = False
                    self.waiting = False
                if wr == MEM_BLOCK_WRITE:
                    # the call just started transmits. USB traffic during a transmission stretches the chip loop
                    # (measured: +10 us per frame, half of the frames lost), so nothing is sent until it returns
                    d.recv_cfm(MEM_MASK_WRITE + 1); running = False
                blk = p[8:8 + NRD]
                out_len, nframes, engine, txst, _, nack, alate = struct.unpack_from("<7I", blk, 32)
                r8 = struct.unpack_from("<8I", blk, 0)
                dbg = struct.unpack_from("<I", blk, 60)[0]
                newack = nack != acks
                if nack != acks:
                    acks = nack; self.acklate.append((round((alate - (1 << 32) if alate >> 31 else alate) / 60.0), dbg >> 28, round((dbg >> 14 & 0x3FFF) / 60.0), round(((dbg & 0x3FFF) - (0x4000 if dbg & 0x2000 else 0)) / 60.0), (r8[2] - r8[1]) & 0xFFFFFFFF))
                if r8[5] and r8[6] and r8[1] != 0xFFFFFFFF:
                    self.txdur.append(((r8[6] - r8[5]) & 0xFFFFFFFF, (r8[5] - r8[4]) & 0xFFFFFFFF, r8[1]))
                if not engine:
                    self.stats["stops"] += 1
                raw = blk[64:64 + out_len]
                if newack and out_len >= 15:
                    self.log("ACKDBG seq %02x late %d path %d ready %d stop %d dur %d" % ((raw[14],) + self.acklate[-1]))
                for f in R.parse_frames(raw, min(out_len, NRD - 64)):
                    if not f["fcs_ok"] or len(f["psdu"]) != f["len"]:
                        self.stats["bad"] += 1; continue
                    self.stats["frames"] += 1
                    rssi = int(-34 - 5 * (f["gain"] - 6.5))                      # rough, not calibrated
                    self.loop.call_soon_threadsafe(self.rxq.put_nowait, (f["psdu"], rssi, 255, time.time()))
                if txstate == 2:
                    txseen += 1                     # the results read now are of a call that started after the request
                    if txseen >= 1 and txst & 0x80000000:
                        self.loop.call_soon_threadsafe(txfut.set_result, txst & 0x1FF); txfut = None; txstate = 3
        except Exception as e:
            import traceback
            self.log("radio thread died: %r\n%s" % (e, traceback.format_exc()))
        finally:
            st = None
            try:
                if running:
                    d.recv_cfm(MEM_MASK_WRITE + 1)
                stand_down()
                st = struct.unpack("<8I", d.block_read(RCP + 160, 32))
                self.zc = {nm: d.r32(R.zoff(nm)) for nm in ("nburst", "ntmo", "nquick", "nsync")}
                if self.xflags & 128:
                    n = d.r32(0x19AFFC); raw = d.block_read(0x19B000, 8 * 1536)
                    open(os.path.join(DUMPDIR, "ev.bin"), "wb").write(struct.pack("<I", n) + raw)
                self.zc["aligned: onsets, too short, no sync, burst-end stops, frames aligned, frames unaligned, gave up, fell behind"] = struct.unpack("<8I", d.block_read(RCP + 196, 32))
            except Exception as e:
                self.log("radio cleanup: %r" % (e,))
            for step in (lambda: R.hclk(d, 160), c.restore, c.close):
                try:
                    step()
                except Exception as e:
                    self.log("radio cleanup: %r" % (e,))
            self.log("radio stopped, stats %s, chip: ACKs sent %s, filtered %s, transmissions %s, CCA busy %s, decoded %s, engine starts %s; ACK (start vs end + 192 us, path, us from stop to ready, us from frame end to stop): %s" % (
                self.stats, *(st[i] if st else "?" for i in (0, 1, 2, 3, 5, 6)), self.acklate[-40:]))
            self.log("demodulator counters: %s" % (getattr(self, "zc", None),))
            self.log("ACKs the device did not hear (the same frame came again): %d; their start relative to the plan, us: %s" % (len(self.unheard), sorted(self.unheard)[:60]))
            if self.q:
                import collections as _c
                n = len(self.q); ce = sorted(x[0] * 100.0 / max(1, (x[4] * 2 + 2) * 32) for x in self.q)
                self.log("received frames: %d; chip errors per 100 chips: median %.2f, 90 %% %.2f, max %.2f; SFD errors %s; timing phase %s; gain %s" % (
                    n, ce[n // 2], ce[int(n * 0.9)], ce[-1], dict(_c.Counter(x[1] for x in self.q)), dict(_c.Counter(x[2] for x in self.q)), dict(_c.Counter(x[3] for x in self.q))))
            import collections
            self.log("ACK transmissions by duration in ticks (21146 = clean): %s" % (dict(collections.Counter(x[4] for x in self.acklate)),))
            lt = [x[0] for x in self.acklate]
            lim = 320 - self.ackmargin                   # the ACK must start within 192..512 us after the frame
            self.log("ACK start, us after the frame end: %d ACKs; at %d (as planned) %d, up to 100 us later %d, later but before 512 %d, after 512 (out of spec) %d; by path %s" % (
                len(lt), 192 + self.ackmargin, sum(1 for v in lt if v <= 0), sum(1 for v in lt if 0 < v <= 100), sum(1 for v in lt if 100 < v <= lim), sum(1 for v in lt if v > lim),
                dict(collections.Counter(x[1] for x in self.acklate))))
            self.log("transmissions (ticks first..last chip, TX on..first chip, k|both<<8): %s" % (self.txdur[-40:],))


# ---- the Spinel server ----
class Rcp:
    def __init__(self, radio, verbose=False):
        self.radio = radio; self.verbose = verbose; self.writer = None
        self.props = {P_PHY_ENABLED: b"\0", P_PHY_CHAN: b"\x0b", P_PHY_TX_POWER: b"\0", P_PHY_CCA_THRESHOLD: struct.pack("b", -75),
                      P_MAC_LADDR: bytes(8), P_MAC_SADDR: b"\xfe\xff", P_MAC_PANID: b"\xff\xff", P_MAC_RAW_STREAM_ENABLED: b"\0",
                      P_MAC_PROMISCUOUS: b"\0", P_MAC_RX_ON_WHEN_IDLE: b"\x01", P_MAC_SCAN_STATE: b"\0", P_MAC_SCAN_MASK: b"", P_MAC_SCAN_PERIOD: b"\0\0"}
        self.txlock = asyncio.Lock()
        self.mac_key = None; self.mac_key_index = 0; self.mac_counter = 0

    def log(self, s):
        if self.verbose:
            print("%.3f %s" % (time.time(), s), file=sys.stderr, flush=True)

    def send(self, tid, cmd, prop, value=b""):
        if self.writer is not None:
            self.writer.write(hdlc_encode(bytes([0x80 | (tid & 15)]) + pack_uint(cmd) + pack_uint(prop) + value))

    def status(self, tid, st):
        self.send(tid, CMD_PROP_IS, P_LAST_STATUS, pack_uint(st))

    def get(self, prop):
        r = self.radio
        if prop == P_PROTOCOL_VERSION: return pack_uint(4) + pack_uint(3)
        if prop == P_NCP_VERSION: return ("AIC8800-RCP/0.1; %s; %s" % (r.name, time.strftime("%Y-%m-%d"))).encode() + b"\0"
        if prop == P_INTERFACE_TYPE: return pack_uint(3)
        if prop == P_RCP_API_VERSION: return pack_uint(10)
        if prop == P_RCP_MIN_HOST_API_VERSION: return pack_uint(4)
        if prop == P_CAPS: return pack_uint(CAP_802_15_4_2450_OQPSK) + pack_uint(CAP_CONFIG_RADIO) + pack_uint(CAP_MAC_RAW)
        if prop == P_RADIO_CAPS: return pack_uint(RADIO_CAPS)
        if prop == P_HWADDR: return getattr(r, "hwaddr", None) or self.props[P_MAC_LADDR]
        if prop == P_PHY_RX_SENSITIVITY: return struct.pack("b", r.rx_sensitivity)
        if prop == P_PHY_CHAN_SUPPORTED: return bytes(range(11, 27))
        if prop == 0x29: return bytes(range(11, 27))            # PHY_CHAN_PREFERRED
        if prop == P_RCP_TIMESTAMP: return struct.pack("<Q", int(time.time() * 1e6))    # same clock as the RX timestamps
        if prop == P_RCP_MAC_FRAME_COUNTER: return struct.pack("<I", self.mac_counter)
        return self.props.get(prop)

    def apply(self, prop, v):
        r = self.radio
        if prop == P_PHY_CHAN: r.configure(channel=v[0])
        elif prop == P_PHY_ENABLED: r.configure(enabled=bool(v[0]))
        elif prop == P_MAC_PANID: r.configure(pan=struct.unpack("<H", v[:2])[0])
        elif prop == P_MAC_SADDR: r.configure(saddr=struct.unpack("<H", v[:2])[0])
        elif prop == P_MAC_LADDR: r.configure(laddr=bytes(v[:8])[::-1])         # Spinel 'E' is big-endian, on air it is LE
        elif prop == P_MAC_PROMISCUOUS: r.configure(promisc=bool(v[0]))
        elif prop == P_PHY_TX_POWER: r.configure(txpower=struct.unpack("b", v[:1])[0])

    async def on_frame(self, f):
        hdr = f[0]; tid = hdr & 15
        if hdr & 0xC0 != 0x80:
            return
        cmd, off = unpack_uint(f, 1)
        if cmd == CMD_RESET:
            self.log("RESET"); self.status(0, ST_RESET_POWER_ON); return
        if cmd == CMD_NOOP:
            self.status(tid, ST_OK); return
        if cmd in (4, 5):                                   # PROP_VALUE_INSERT / REMOVE -> INSERTED (7) / REMOVED (8)
            prop, off = unpack_uint(f, off); val = f[off:]
            if prop in SRC_MATCH:
                # short addresses go to the chip's table; for an extended source it always sets frame pending
                self.log("%s %#x %s" % ("INSERT" if cmd == 4 else "REMOVE", prop, val.hex()))
                if prop == SRC_MATCH[1] and len(val) >= 2 and hasattr(self.radio, "sm"):
                    a = struct.unpack_from("<H", val)[0]; r = self.radio
                    if cmd == 4 and a not in r.sm: r.sm.append(a)
                    if cmd == 5 and a in r.sm: r.sm.remove(a)
                    r.sm_push()
                self.send(tid, 7 if cmd == 4 else 8, prop, val)
            else:
                self.status(tid, ST_PROP_NOT_FOUND)
            return
        if cmd not in (CMD_PROP_GET, CMD_PROP_SET):
            self.log("command %d: unimplemented" % cmd); self.status(tid, ST_UNIMPLEMENTED); return
        prop, off = unpack_uint(f, off); val = f[off:]
        if cmd == CMD_PROP_SET and prop in SRC_MATCH and prop not in self.props:
            self.props[prop] = b""
        if cmd == CMD_PROP_SET and prop in SRC_MATCH[:2] and hasattr(self.radio, "sm"):
            r = self.radio
            if prop == SRC_MATCH[0]:
                r.sm_en = bool(val[:1] and val[0])
            else:
                r.sm = [struct.unpack_from("<H", val, i)[0] for i in range(0, len(val) - 1, 2)]
            self.log("source match %s, short addresses %s" % ("on" if r.sm_en else "off", ["%04x" % a for a in r.sm]))
            r.sm_push()
        if cmd == CMD_PROP_SET and prop == P_RCP_MAC_KEY:
            # key id mode, key index, previous / current / next key (each data with length)
            o = 2; keys = []
            for _ in range(3):
                n = struct.unpack_from("<H", val, o)[0]; keys.append(bytes(val[o + 2:o + 2 + n])); o += 2 + n
            self.mac_key_index = val[1]; self.mac_key = keys[1]
            self.log("SET MAC key: mode %d, index %d" % (val[0], val[1])); self.send(tid, CMD_PROP_IS, prop, val); return
        if cmd == CMD_PROP_SET and prop == P_RCP_MAC_FRAME_COUNTER:
            c = struct.unpack_from("<I", val, 0)[0]
            if not (len(val) > 4 and val[4]) or c > self.mac_counter:        # second field: set only if larger
                self.mac_counter = c
            self.log("SET MAC frame counter %d" % self.mac_counter); self.send(tid, CMD_PROP_IS, prop, val); return
        if cmd == CMD_PROP_GET:
            if prop == P_PHY_RSSI:
                v = struct.pack("b", await self.radio.rssi())
            else:
                v = self.get(prop)
            self.log("GET %#x -> %s" % (prop, v.hex() if v is not None else None))
            if v is None:
                self.status(tid, ST_PROP_NOT_FOUND)
            else:
                self.send(tid, CMD_PROP_IS, prop, v)
            return
        if prop == P_STREAM_RAW:
            n = struct.unpack_from("<H", val, 0)[0]; psdu = val[2:2 + n]; meta = val[2 + n:]
            chan = meta[0] if meta else self.props[P_PHY_CHAN][0]
            backoffs, retries, csma = (meta[1], meta[2], bool(meta[3])) if len(meta) >= 4 else (4, 3, True)
            hdr_upd, sec_done = (bool(meta[4]), bool(meta[6])) if len(meta) >= 7 else (True, True)
            delay, base = struct.unpack_from("<II", meta, 7) if len(meta) >= 15 else (0, 0)
            t_req = time.time(); sec = None
            self.log("TXREQ %d octets" % n)
            if not sec_done and n > 2 and psdu[0] & 0x08 and RADIO_CAPS & 0x20:
                # tx-security: the frame counter and the key index are ours unless the host has fixed them
                # (a retransmission); encrypt with the current MAC key
                body = bytes(psdu[:-2]); info = macsec.parse(body)
                if info and info["kim"] == 1 and self.mac_key:
                    try:
                        if not hdr_upd:
                            sec = (self.mac_key_index, self.mac_counter); self.mac_counter += 1
                        body = macsec.secure(body, self.props[P_MAC_LADDR], self.mac_key, *(sec[::-1] if sec else (None, None)))
                        psdu = body + struct.pack("<H", fcs154(body))
                        self.log("TX security: level %d, key index %d, frame counter %d (%s)" % (info["level"], psdu[info["kid"]], struct.unpack_from("<I", psdu, info["fc"])[0], "set by the host" if hdr_upd else "ours"))
                        hdr_upd = True
                    except Exception as e:
                        self.log("TX security: %r" % (e,)); sec = None
            if delay:
                # tx-timing: transmit at base + delay on the clock of RCP_TIMESTAMP (32-bit microseconds)
                wait = ((base + delay - int(time.time() * 1e6)) & 0xFFFFFFFF)
                if wait < 5_000_000:
                    await asyncio.sleep(max(0.0, wait * 1e-6 - 0.006))      # the transmit path itself takes about 6 ms
            if getattr(self.radio, 'txdelay', 0): await asyncio.sleep(self.radio.txdelay)
            async with self.txlock:                         # one transmission at a time; later ones queue here
                st = await self.radio.tx(psdu, chan, csma=csma, retries=retries)
            fp = bool(st & 0x100); st &= 0xFF                # bit 8: the ACK had frame pending set
            self.log("TX %d octets (asked %.1f ms ago) -> status %d" % (n, (time.time() - t_req) * 1e3, st))
            # transmit done as OpenThread expects it: status, frame pending, header updated, and on success the ACK
            # frame with receive metadata (empty if no ACK was requested). The chip reports only that the ACK
            # came and its frame pending bit, so the ACK is rebuilt here.
            v = pack_uint(st) + bytes([fp, hdr_upd])
            if st == ST_OK:
                ack = b""
                if n >= 3 and psdu[0] & 0x20:
                    ack = bytes([0x12 if fp else 0x02, 0x00, psdu[2]]); ack += struct.pack("<H", fcs154(ack))
                v += self.frame_meta(ack, -50, 255, time.time())
            if sec:
                v += struct.pack("<BI", *sec)                # key index and frame counter written by the RCP
            self.send(tid, CMD_PROP_IS, P_LAST_STATUS, v)
            return
        if prop not in self.props:
            self.log("SET %#x %s: not found" % (prop, val.hex())); self.status(tid, ST_PROP_NOT_FOUND); return
        self.props[prop] = bytes(val); self.apply(prop, val)
        self.log("SET %#x %s" % (prop, val.hex()))
        self.send(tid, CMD_PROP_IS, prop, val)

    def frame_meta(self, psdu, rssi, lqi, ts):
        """frame + metadata of STREAM_RAW: data with length, RSSI, noise floor, flags, PHY struct (channel, LQI,
        timestamp in us), vendor struct (receive error)"""
        phy = bytes([self.props[P_PHY_CHAN][0], lqi]) + struct.pack("<Q", int(ts * 1e6))
        flags = 0
        if len(psdu) >= 5 and psdu[0] & 0x27 == 0x23:
            # a MAC command with the ACK-request bit: a Data Request is acknowledged with frame pending = 1 by the
            # chip (unless a source match table is set). The command identifier follows the addressing fields
            fcf = psdu[0] | psdu[1] << 8; o = 3 + (2 + {2: 2, 3: 8}.get(fcf >> 10 & 3, 0) if fcf >> 10 & 3 else 0)
            o += (0 if fcf & 0x40 or not fcf >> 14 else 2) + {2: 2, 3: 8}.get(fcf >> 14, 0)
            if not fcf & 0x08 and o < len(psdu) - 2 and psdu[o] == 0x04:
                flags |= 0x0010                             # SPINEL_MD_FLAG_ACKED_FP
            elif getattr(self.radio, "fp_secured", False) and secured_data_request(psdu):
                flags |= 0x0010                             # sim --fp-secured only
        v = (struct.pack("<H", len(psdu)) + psdu + struct.pack("<bbH", rssi, -100, flags) + struct.pack("<H", len(phy)) + phy
             + struct.pack("<H", 1) + b"\0")
        if RADIO_CAPS & 0x20:
            v += struct.pack("<HBI", 5, 0, 0)               # MAC data: key index and frame counter of a secured ACK
        return v

    async def rx_pump(self):
        while True:
            psdu, rssi, lqi, ts = await self.radio.rxq.get()
            if self.props[P_MAC_RAW_STREAM_ENABLED] == b"\0":
                continue
            self.send(0, CMD_PROP_IS, P_STREAM_RAW, self.frame_meta(psdu, rssi, lqi, ts))
            self.log("RX %s rssi %d" % (psdu.hex(), rssi))

    async def serve(self, reader, writer):
        self.log("host connected"); self.writer = writer; h = HdlcReader()
        sock = writer.get_extra_info("socket")
        if sock is not None:
            import socket
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        try:
            while True:
                data = await reader.read(4096)
                if not data:
                    break
                for f in h.feed(data):
                    try:
                        await self.on_frame(f)
                    except Exception as e:                  # a malformed frame must not kill the link
                        self.log("frame %s: %r" % (f.hex(), e)); self.status(f[0] & 15, ST_FAILURE)
                await writer.drain()
        finally:
            self.log("host disconnected"); self.writer = None


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--listen", default="127.0.0.1:9999"); ap.add_argument("--radio", default="sim", choices=("sim", "aic"))
    ap.add_argument("-v", "--verbose", action="store_true")
    ap.add_argument("--slice", type=float, default=2, help="aic: ms per stub call"); ap.add_argument("--pairs", action="store_true", help="aic: 0.41 ms bank mode"); ap.add_argument("--pskip", type=int, default=26, help="aic: preamble part skipped after a burst-end stop, units of 3.2 us"); ap.add_argument("--promisc", action="store_true", help="test: no address filter, no ACK"); ap.add_argument("--txdelay", type=float, default=0, help="test: ms to hold every transmission"); ap.add_argument("--live", type=int, default=32, help="aic: 16 burst-end stop, 32 aligned capture"); ap.add_argument("--nopend", action="store_true", help="aic: short pipelined calls instead of long ones"); ap.add_argument("--ackmargin", type=int, default=40, help="aic: us added to the 192 us ACK turnaround"); ap.add_argument("--zb", action="append", default=[], help="aic: demodulator parameter name=value"); ap.add_argument("--linger", type=int, default=0, help="aic: x 100 us to keep listening after a transmission"); ap.add_argument("--nodet", action="store_true", help="aic: no preamble detector - frames are found by the AGC gain drop (quiet bands only)"); ap.add_argument("--dthr", type=int, default=None, help="aic: detector threshold 0..7. Old detector (small layout): (32 + 8 n) / 128, default 7. Detector of det.c (big layout): (20 + 3 n) / 64, default 2"); ap.add_argument("--dcfg", type=int, default=None, help="aic: detector settings. Old detector: bits 0..1 readings summed - 1, bit 2 hold 64 us, bit 3 one sample in 2.67 us instead of 2; default 11. det.c: bits 0..2 readings - 1, bits 3..4 one sample in 2.67 / 3.2 / 4 us, bit 5 no narrow-band test, bit 6 no one-sample test (narrow emitters); default 15 (8 readings, 3.2 us)"); ap.add_argument("--txrf", type=lambda v: int(v, 0), default=None, help="aic test: TX gain in 0x40344088 while transmitting: bits 0..5 gain, 0x80 gain override (default 0x8d)"); ap.add_argument("--txamp", type=int, default=0, help="aic: NCO (DAC) amplitude code 1..15 -> (a << 8) | 0xFF; 0 = chip default 0xFFF (15)"); ap.add_argument("--wmf", action="store_true", help="aic: weak (detector) captures searched on 4-sample means through the matched filter [1 2 2 2 1]/8 (rcp_t.flags bit 1; +3 dB on the bench, not yet tried on the chip). Soft layout: search all of the recording for preambles, not only after a hit of the detector"); ap.add_argument("--core2", action="store_true", help="aic, soft layout: the same, done by the spare core (core2.c; not yet tried on the chip)"); ap.add_argument("--xflags", type=lambda v: int(v, 0), default=0, help="aic: extra rcp_t.flags bits"); ap.add_argument("--snap", type=int, default=0, help="aic debug: save this many aligned captures that found no sync"); ap.add_argument("--snapdelay", type=float, default=14, help="aic debug: start saving this many seconds after the radio is up"); ap.add_argument("--nolive", action="store_true", help="aic: no engine stop at the end of a short burst")
    ap.add_argument("--air", help="sim: host:port of the virtual air hub (tests/airhub.py)"); ap.add_argument("--hwaddr", help="sim: EUI-64 reported to the host, 16 hex digits"); ap.add_argument("--fp-secured", action="store_true", help="sim: frame pending = 1 in the ACK to a secured Data Request too (the chip does not do that yet)")
    a = ap.parse_args()
    # the USB thread must get the interpreter at once when a stub call returns: with the default 5 ms switch
    # interval the chip stood idle for 2-5 ms after every frame while this thread was busy (measured)
    sys.setswitchinterval(0.0002)
    host, port = a.listen.rsplit(":", 1)
    log = lambda s: print("%.3f %s" % (time.time(), s), file=sys.stderr, flush=True) if a.verbose else None
    radio = AicRadio(log, a.slice, a.pairs) if a.radio == "aic" else SimRadio(log)
    if a.radio == "aic": radio.live = 0 if a.nolive else a.live; radio.pskip = a.pskip; radio.ackmargin = a.ackmargin; radio.snap = a.snap; radio.snapdelay = a.snapdelay; radio.xflags = a.xflags | (2 if a.wmf else 0) | (0x42 if a.core2 else 0); radio.txrf = a.txrf; radio.txamp = a.txamp; 
    if a.radio == "aic" and a.core2 and (a.nodet or not radio.R.LAY.get("core2")):
        sys.exit("--core2 needs the stub of the soft layout (make -C firmware LAYOUT=soft O=..., RXSTUB=...) and the detector")
    if a.radio == "aic" and not a.nodet:
        # the preamble detector (rcp.c, flags bit 28): threshold in bits 29..31, its settings in the pskip byte
        det2 = radio.R.LAY.get("det") == 2      # the stub of the big layout carries the detector of det.c
        dthr = a.dthr if a.dthr is not None else (2 if det2 else 7); dcfg = a.dcfg if a.dcfg is not None else (15 if det2 else 11)
        radio.xflags |= 0x10000000 | (dthr & 7) << 29; radio.pskip = dcfg
    if a.radio == "aic": radio.linger = a.linger; radio.zbkw = {k: int(v, 0) for k, v in (x.split('=') for x in a.zb)}; radio.pend = 0 if a.nopend else radio.pend; radio.forcepromisc = a.promisc; radio.txdelay = a.txdelay * 1e-3
    if a.radio == "sim": radio.air = a.air; radio.hwaddr = bytes.fromhex(a.hwaddr) if a.hwaddr else None; radio.fp_secured = a.fp_secured
    await radio.start()
    rcp = Rcp(radio, a.verbose)
    srv = await asyncio.start_server(rcp.serve, host, int(port))
    print("rcpd: %s radio, listening on %s" % (radio.name, a.listen), file=sys.stderr, flush=True)
    import signal
    stop = asyncio.Event()
    for sg in (signal.SIGINT, signal.SIGTERM):
        asyncio.get_running_loop().add_signal_handler(sg, stop.set)
    async with srv:
        pump = asyncio.ensure_future(rcp.rx_pump())
        await stop.wait()
        if rcp.writer is not None:               # a connected host would keep the server from closing
            rcp.writer.close()
        pump.cancel()
    await radio.stop()
    if getattr(radio, "thread", None):
        radio.thread.join(5)


if __name__ == "__main__":
    try:
        asyncio.run(main())
    except KeyboardInterrupt:
        pass
