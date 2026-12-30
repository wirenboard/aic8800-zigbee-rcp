#!/usr/bin/env python3
"""AIC8800D80 (USB) userspace access via usbfs, no kernel driver.  Python 3, stdlib only.

Message framing on the bulk endpoints:
  host->chip  EP 0x01: [len+4 lo][(len+4)>>8 &0xf][0x11][0] [4 dummy] id,dest=TASK_DBG,src=100,plen (u16 LE) param
  chip->host  EP 0x82: [len lo][len hi][type=0x11 cmd_rsp][..] id,dest,src,plen [4 pad] param
Works both with the ROM bootloader (PID 8d80) and with the started Wi-Fi firmware (PID 8d81).

Only RAM / register writes.  No efuse / flash commands are implemented on purpose.

CLI:
  aicusb.py info                       chip id word, PID
  aicusb.py r   <addr> [n]             read n words (DBG_MEM_READ)
  aicusb.py w   <addr> <val>           write word  (DBG_MEM_WRITE)
  aicusb.py br  <addr> <nbytes> <out>  block read (DBG_MEM_BLOCK_READ, firmware only) to file
  aicusb.py load <bin> <addr>          DBG_MEM_BLOCK_WRITE a file
  aicusb.py start <addr>               DBG_START_APP (boot type AUTO)
  aicusb.py reboot                     chip reboot through PMU watchdog 0x700014xx (~32 s)
  aicusb.py rftest <cmd> [hex bytes]   DBG_RFTEST_CMD_REQ (lmacfw_rf only), prints result words
"""
import ctypes, fcntl, glob, os, struct, sys, time

USBDEVFS_BULK = 0xC0185502
USBDEVFS_CLAIMINTERFACE = 0x8004550F
USBDEVFS_RELEASEINTERFACE = 0x80045510
USBDEVFS_RESET = 0x5514

TASK_DBG = 1
DRV_TASK_ID = 100
DBG = TASK_DBG << 10
MEM_READ, MEM_WRITE = DBG + 0, DBG + 2
MEM_BLOCK_WRITE, START_APP = DBG + 0x0B, DBG + 0x0D
MEM_MASK_WRITE, RFTEST = DBG + 0x11, DBG + 0x13
MEM_BLOCK_READ = DBG + 0x23


class Bulk(ctypes.Structure):
    _fields_ = [("ep", ctypes.c_uint), ("len", ctypes.c_uint),
                ("timeout", ctypes.c_uint), ("data", ctypes.c_void_p)]


def find_dev(vid="a69c"):
    for d in glob.glob("/sys/bus/usb/devices/*"):
        try:
            if open(d + "/idVendor").read().strip() != vid:
                continue
            pid = open(d + "/idProduct").read().strip()
            bus = int(open(d + "/busnum").read())
            dev = int(open(d + "/devnum").read())
            return "/dev/bus/usb/%03d/%03d" % (bus, dev), pid, d
        except OSError:
            pass
    return None


class Aic:
    def __init__(self, verbose=False):
        f = find_dev()
        if not f:
            raise SystemExit("no a69c device")
        path, self.pid, self.sysdir = f
        self.verbose = verbose
        self.fd = os.open(path, os.O_RDWR)
        # pick the vendor (class ff) interface; ROM loader: if0 EP01/82; firmware 8d81: if2 EP01,02 OUT / 81 IN
        self.intf, self.ep_out, self.ep_in = 0, 0x01, 0x82
        for i in sorted(glob.glob(self.sysdir + "/*:1.*")):
            if open(i + "/bInterfaceClass").read().strip() == "ff":
                self.intf = int(open(i + "/bInterfaceNumber").read(), 16)
                eps = [int(e.split("_")[1], 16) for e in glob.glob(i + "/ep_*")]
                ins = sorted(e for e in eps if e & 0x80)
                outs = sorted(e for e in eps if not e & 0x80)
                self.ep_in = ins[0]
                self.ep_out = outs[-1] if os.environ.get("MSGEP", "1") == "1" and len(outs) > 1 else outs[0]
        fcntl.ioctl(self.fd, USBDEVFS_CLAIMINTERFACE, struct.pack("I", self.intf))
        self.rbuf = (ctypes.c_uint8 * 65536)()
        self.prints = []
        self.blk = 120

    def close(self):
        try:
            fcntl.ioctl(self.fd, USBDEVFS_RELEASEINTERFACE, struct.pack("I", self.intf))
        except OSError:
            pass
        os.close(self.fd)

    def _out(self, data, timeout=2000):
        buf = (ctypes.c_uint8 * len(data)).from_buffer_copy(data)
        b = Bulk(self.ep_out, len(data), timeout, ctypes.cast(buf, ctypes.c_void_p))
        return fcntl.ioctl(self.fd, USBDEVFS_BULK, b)

    def _in(self, timeout=2000):
        b = Bulk(self.ep_in, len(self.rbuf), timeout, ctypes.cast(self.rbuf, ctypes.c_void_p))
        n = fcntl.ioctl(self.fd, USBDEVFS_BULK, b)
        return bytes(self.rbuf[:n])

    def send(self, mid, param):
        ln = 8 + len(param)
        frame = bytes([(ln + 4) & 0xFF, ((ln + 4) >> 8) & 0x0F, 0x11, 0]) + b"\0" * 4
        frame += struct.pack("<HHHH", mid, TASK_DBG, DRV_TASK_ID, len(param)) + param
        self._out(frame)

    def recv_cfm(self, want, tries=16, timeout=2000):
        for _ in range(tries):
            r = self._in(timeout)
            if len(r) >= 12 and r[2] == 0x11:
                rid, _, _, plen = struct.unpack_from("<HHHH", r, 4)
                if rid == want:
                    return r[16:16 + plen]
                if self.verbose:
                    print("skip msg id 0x%x plen %d" % (rid, plen), file=sys.stderr)
            elif len(r) >= 4 and r[2] == 0x13:      # firmware printf
                txt = r[4:4 + (r[0] | r[1] << 8)].split(b"\0")[0]
                self.prints.append(txt)
                if self.verbose:
                    print("FW:", txt, file=sys.stderr)
            elif self.verbose:
                print("skip pkt type 0x%x len %d" % (r[2] if len(r) > 2 else -1, len(r)), file=sys.stderr)
        raise RuntimeError("no confirm 0x%x" % want)

    def msg(self, mid, param, want):
        self.send(mid, param)
        return self.recv_cfm(want)

    def r32(self, addr):
        p = self.msg(MEM_READ, struct.pack("<I", addr), MEM_READ + 1)
        a, v = struct.unpack_from("<II", p)
        if a != addr:
            raise RuntimeError("addr mismatch %08x != %08x" % (a, addr))
        return v

    def w32(self, addr, val):
        self.msg(MEM_WRITE, struct.pack("<II", addr, val & 0xFFFFFFFF), MEM_WRITE + 1)

    def mask_w32(self, addr, mask, val):
        self.msg(MEM_MASK_WRITE, struct.pack("<III", addr, mask, val), MEM_MASK_WRITE + 1)

    def rmw(self, addr, clear, setbits):
        v = self.r32(addr)
        self.w32(addr, (v & ~clear) | setbits)

    def block_write(self, addr, data):
        for off in range(0, len(data), 1024):
            chunk = data[off:off + 1024]
            p = struct.pack("<II", addr + off, len(chunk)) + chunk.ljust(1024, b"\0")
            self.msg(MEM_BLOCK_WRITE, p, MEM_BLOCK_WRITE + 1)

    def block_read(self, addr, size):
        out = bytearray()
        while len(out) < size:
            n = min(self.blk, size - len(out))   # fw returns only 30 valid words per CFM
            p = self.msg(MEM_BLOCK_READ, struct.pack("<II", addr + len(out), n), MEM_BLOCK_READ + 1)
            a, sz = struct.unpack_from("<II", p)
            if a != addr + len(out):
                raise RuntimeError("blk addr mismatch")
            out += p[8:8 + n]
        return bytes(out)

    def start_app(self, addr, boottype=1):
        self.send(START_APP, struct.pack("<II", addr, boottype))

    def rftest(self, cmd, argv=b"", want_cfm=True):
        p = struct.pack("<II", cmd, len(argv)) + argv.ljust(30, b"\0")
        p = p.ljust(40, b"\0")       # sizeof(struct dbg_rftest_cmd_req) = 4+4+30 -> 40 aligned
        r = self.msg(RFTEST, p, RFTEST + 1)
        return struct.unpack("<%dI" % (len(r) // 4), r[:len(r) // 4 * 4])

    def reboot(self, ticks=0x100000):
        """Chip reset via the PMU watchdog (D80).
        Verified once from the ROM loader (expired after ~32 s with 0x100000,
        chip re-enumerated as a69c:5721). Not verified under running firmware."""
        v = self.r32(0x7000000C)
        self.w32(0x7000000C, (v & ~0x1030000) | 0x30000)
        self.w32(0x70000000, self.r32(0x70000000) | 1)
        self.w32(0x70001400, ticks)            # ~32 kHz ticks
        self.w32(0x70001408, self.r32(0x70001408) | 2)


def main():
    if len(sys.argv) < 2:
        raise SystemExit(__doc__)
    cmd = sys.argv[1]
    d = Aic(verbose=os.environ.get("V") == "1")
    try:
        if cmd == "info":
            v = d.r32(0x40500000)
            print("pid %s  0x40500000=%08x chip_id=%x mcu_bit25=%d" % (d.pid, v, (v >> 16) & 0xFF, (v >> 25) & 1))
        elif cmd == "r":
            a = int(sys.argv[2], 16)
            n = int(sys.argv[3], 0) if len(sys.argv) > 3 else 1
            for i in range(n):
                print("%08x: %08x" % (a + 4 * i, d.r32(a + 4 * i)))
        elif cmd == "w":
            d.w32(int(sys.argv[2], 16), int(sys.argv[3], 16))
        elif cmd == "br":
            a, n = int(sys.argv[2], 16), int(sys.argv[3], 0)
            t = time.time()
            data = d.block_read(a, n)
            open(sys.argv[4], "wb").write(data)
            print("read %d bytes in %.2fs" % (len(data), time.time() - t))
        elif cmd == "load":
            data = open(sys.argv[2], "rb").read()
            t = time.time()
            d.block_write(int(sys.argv[3], 16), data)
            print("wrote %d bytes in %.2fs" % (len(data), time.time() - t))
        elif cmd == "start":
            d.start_app(int(sys.argv[2], 16))
        elif cmd == "reboot":
            d.reboot()
        elif cmd == "rftest":
            argv = bytes.fromhex(sys.argv[3]) if len(sys.argv) > 3 else b""
            print(" ".join("%08x" % x for x in d.rftest(int(sys.argv[2], 0), argv)))
        else:
            raise SystemExit(__doc__)
        for p in d.prints:
            print("FW:", p)
    finally:
        d.close()


if __name__ == "__main__":
    main()
