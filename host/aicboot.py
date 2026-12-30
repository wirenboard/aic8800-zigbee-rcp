#!/usr/bin/env python3
"""Start the RF test firmware on an AIC8800D80 USB stick from user space: aicboot.py [firmware directory]

The stick must be in its ROM loader (USB ID a69c:8d80; a stick that shows up as a disk, a69c:5721, has to be switched
first: usb_modeswitch -KQ -v a69c -p 5721). The files come from fetch-firmware.sh. Everything goes to RAM: a power
cycle brings the stick back as it was. After the start it re-enumerates as a69c:8d81."""
import hashlib, os, struct, sys, time
HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from aicusb import Aic

FW_ADDR = 0x120000
# the stub hooks into this very image: with another build the addresses in rcp.c and rxdemod.py point elsewhere
FW_SHA256 = "5abae35d6718d031f93ae8287d008b6b9ee9504c47dd212239907e30c006bba8"
BT_MODE = {1: 1, 3: 0xFFFFFFFF, 5: 0, 7: 5, 9: 1, 11: 1500000, 13: 1, 15: 0, 17: 0x6F2F}   # values of the mode record


def records(data):
    """the patch table: 16-byte tag, then records {name[16], type, count, count x (address, value)}"""
    if data[:12] != b"AICBT_PT_TAG":
        raise SystemExit("bad patch table")
    p = 16
    while p < len(data):
        typ, n = struct.unpack_from("<II", data, p + 16); p += 24
        words = []
        if typ < 1000 and n:
            words = list(struct.unpack_from("<%dI" % (2 * n), data, p)); p += 8 * n
        yield typ, n, words


def main():
    fwdir = sys.argv[1] if len(sys.argv) > 1 else os.path.join(HERE, "..", "vendor-firmware")
    f = lambda n: open(os.path.join(fwdir, n), "rb").read()
    fw = f("lmacfw_rf_8800d80_u02.bin")
    if hashlib.sha256(fw).hexdigest() != FW_SHA256:
        raise SystemExit("lmacfw_rf_8800d80_u02.bin is not the build this project supports")
    d = Aic(verbose=os.environ.get("V") == "1")
    if d.pid != "8d80":
        raise SystemExit("the stick is not in its ROM loader (USB product ID %s, need 8d80)" % d.pid)
    chip = d.r32(0x40500000) >> 16 & 0xFF
    if chip not in (3, 7):
        raise SystemExit("chip revision %x is not supported (U02 / U03 only)" % chip)

    table = list(records(f("fw_patch_table_8800d80_u02.bin")))
    typ, n, info = table[0]                     # where the patches go: pairs of (tag, address)
    if typ != 0:
        raise SystemExit("unexpected patch table")
    d.block_write(info[1], f("fw_adid_8800d80_u02.bin"))
    d.block_write(info[3], f("fw_patch_8800d80_u02.bin"))
    if n > 4:
        for i in range(info[9]):
            d.block_write(info[11 + 2 * i], f("fw_patch_8800d80_u02_ext%d.bin" % info[10 + 2 * i]))
        table[0] = (typ, 4, info[:8])
    for typ, n, words in table:
        if typ == 6:                            # version string
            continue
        if typ == 3:
            for i, v in BT_MODE.items():
                words[i] = v
        for i in range(n):
            d.w32(words[2 * i], words[2 * i + 1])
        if typ == 4:
            time.sleep(0.1)
    d.block_write(FW_ADDR, fw)
    d.start_app(FW_ADDR, 1)
    d.close()
    print("RF test firmware started")


if __name__ == "__main__":
    main()
