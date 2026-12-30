"""802.15.4 MAC frame security for the RCP daemon (what OpenThread calls the tx-security radio capability): fill
in the frame counter and key index of an outgoing frame and apply AES-CCM* to it.
python3 macsec.py runs the self-test (IEEE 802.15.4-2006 annex C.2.3)."""
import struct
try:
    from cryptography.hazmat.primitives.ciphers.aead import AESCCM
except ImportError:                                     # the daemon then does not announce the capability
    AESCCM = None

MIC_LEN = {1: 4, 2: 8, 3: 16, 5: 4, 6: 8, 7: 16}


def parse(psdu):
    """psdu without FCS. Returns None for a frame without security, else a dict of offsets: aux (security
    control), fc (frame counter), kid (key index or None), open (first octet of the encrypted payload)."""
    fcf = psdu[0] | psdu[1] << 8
    if not fcf & 0x08:
        return None
    typ, pc, ver, dam, sam = fcf & 7, fcf >> 6 & 1, fcf >> 12 & 3, fcf >> 10 & 3, fcf >> 14 & 3
    o = 2 if (ver == 2 and fcf & 0x100) else 3          # sequence number suppression
    alen = {0: 0, 2: 2, 3: 8}
    if ver < 2:
        dpan, span = bool(dam), bool(sam) and not pc
    elif not dam and not sam:
        dpan, span = bool(pc), False
    elif dam and not sam:
        dpan, span = not pc, False
    elif not dam and sam:
        dpan, span = False, not pc
    elif dam == 3 and sam == 3:
        dpan, span = not pc, False
    else:
        dpan, span = True, not pc
    o += 2 * dpan + alen[dam] + 2 * span + alen[sam]
    aux = o; sc = psdu[o]; level, kim = sc & 7, sc >> 3 & 3
    o += 5
    kid = None
    if kim:
        o += {1: 0, 2: 4, 3: 8}[kim]                    # key source
        kid = o; o += 1
    if ver == 2 and fcf & 0x200:                        # header IEs stay in the clear; they end with HT1 / HT2
        while o + 2 <= len(psdu):
            d = psdu[o] | psdu[o + 1] << 8; ln, eid = d & 0x7F, d >> 7 & 0xFF
            o += 2 + ln
            if eid in (0x7E, 0x7F):
                break
    if typ == 3 and ver < 2:
        o += 1                                          # command identifier is not encrypted (2006)
    return dict(aux=aux, fc=aux + 1, kid=kid, open=o, level=level, kim=kim)


def secure(psdu, ext_addr_be, key, counter=None, key_index=None):
    """psdu without FCS, with room for the MIC at the end (as OpenThread hands it over). Writes the frame counter
    and the key index when given, encrypts the payload and writes the MIC. Returns the new psdu (without FCS)."""
    p = parse(psdu)
    if p is None:
        return bytes(psdu)
    b = bytearray(psdu)
    if counter is not None:
        struct.pack_into("<I", b, p["fc"], counter)
    if key_index is not None and p["kid"] is not None:
        b[p["kid"]] = key_index
    mic = MIC_LEN.get(p["level"])
    if mic is None or p["level"] < 5:
        raise ValueError("security level %d is not supported" % p["level"])
    fc = struct.unpack_from("<I", b, p["fc"])[0]
    nonce = bytes(ext_addr_be) + struct.pack(">I", fc) + bytes([p["level"]])
    end = len(b) - mic
    ct = AESCCM(bytes(key), tag_length=mic).encrypt(nonce, bytes(b[p["open"]:end]), bytes(b[:p["open"]]))
    b[p["open"]:] = ct
    return bytes(b)


if __name__ == "__main__":
    # annex C.2.3: MAC command frame, level 6 (ENC-MIC-64), key C0..CF, source ACDE480000000001, counter 5
    plain = bytes.fromhex("2BDC84214302000000 0048DEACFFFF010000000048DEAC 06 05000000 01 CE".replace(" ", "")) + bytes(8)
    want = bytes.fromhex("2BDC84214302000000 0048DEACFFFF010000000048DEAC 06 05000000 01 D8 4FDE529061F9C6F1".replace(" ", ""))
    got = secure(plain, bytes.fromhex("ACDE480000000001"), bytes(range(0xC0, 0xD0)))
    print("annex C.2.3:", "ok" if got == want else "MISMATCH\n got  %s\n want %s" % (got.hex(), want.hex()))
