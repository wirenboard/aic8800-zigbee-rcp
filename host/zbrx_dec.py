#!/usr/bin/env python3
"""IEEE 802.15.4 O-QPSK (2.4 GHz, 250 kbit/s) frame decoder for AIC8800D80 dump words. Python 3 stdlib only.

Input: raw ring words (little-endian u32, I = bits[31:20], Q = bits[15:4], 12-bit two's complement,
bits[3:0] = AGC RF-gain index), oldest first, one word per sample, sample rate fs (5 / 10 / 20 Msps).

Method (O-QPSK half-sine == MSK, one +-pi/2 phase step per chip, 2 Mchip/s):
  phase increment per sample (atan2 of x[n]*conj(x[n-1])) -> cumulative phase -> per-chip phase step by
  integrate-and-dump over one chip (linear interpolation, works with 2.5 samples per chip) -> sign = MSK bit ->
  search for last preamble symbol + SFD (95 known MSK bits) over all timing phases -> CFO from the preamble ->
  symbols by minimum Hamming distance over the 31 inner chip intervals -> PHR, PSDU, FCS (CRC-16 Kermit).

API:  decode(raw_bytes, fs) -> list of dict(psdu, fcs_ok, len, cfo_khz, amp, gain_idx, start, end, sfd_err, chip_err)
CLI:  zbrx_dec.py <fs_MHz> <capture.bin with .json(end)> ...     (captures of iqexp.py / zbrx_sniff.py --save)
"""
import array, itertools, json, math, operator, struct, sys

CHIPS = ["11011001110000110101001000101110", "11101101100111000011010100100010",
         "00101110110110011100001101010010", "00100010111011011001110000110101",
         "01010010001011101101100111000011", "00110101001000101110110110011100",
         "11000011010100100010111011011001", "10011100001101010010001011101101",
         "10001100100101100000011101111011", "10111000110010010110000001110111",
         "01111011100011001001011000000111", "01110111101110001100100101100000",
         "00000111011110111000110010010110", "01100000011101111011100011001001",
         "10010110000001110111101110001100", "11001001011000000111011110111000"]


def _msk(chips):
    """frequency sign per chip interval k=1..n-1: c[k]*c[k-1]*(+1 if k odd else -1) -> 1/0"""
    c = [1 if ch == "1" else -1 for ch in chips]
    return [1 if c[k] * c[k - 1] * (1 if k & 1 else -1) > 0 else 0 for k in range(1, len(c))]


def _toint(bits):
    v = 0
    for b in bits:
        v = (v << 1) | b
    return v


TMPL = [_toint(_msk(c)) for c in CHIPS]                       # 31 inner intervals of each symbol, MSB first
SYNC_BITS = _msk(CHIPS[0] + CHIPS[7] + CHIPS[10])             # 95 intervals: last preamble symbol + SFD (0xA7)
SYNC = _toint(SYNC_BITS)
PRE_BITS = _msk(CHIPS[0] + CHIPS[0])[31:63]                   # 32 intervals of a preamble symbol (incl. boundary)
SYNC_MAXERR = 14
M31, M95 = (1 << 31) - 1, (1 << 95) - 1

_CRC = []
for _i in range(256):
    _c = _i
    for _ in range(8):
        _c = (_c >> 1) ^ 0x8408 if _c & 1 else _c >> 1
    _CRC.append(_c)


def crc16(data):
    c = 0
    for b in data:
        c = (c >> 8) ^ _CRC[(c ^ b) & 0xFF]
    return c


def unpack(raw):
    """-> (I, Q) lists scaled x16 (gain index left in the low 4 bits: < 1 LSB), tags"""
    a = array.array("h")
    a.frombytes(raw[:len(raw) & ~3])
    if sys.byteorder != "little":
        a.byteswap()
    return a[1::2], a[0::2]


def _phase(I, Q):
    """cumulative phase, acc[n] = sum of increments up to sample n (acc[0] = 0)"""
    at = math.atan2
    d = [at(i0 * q1 - q0 * i1, i0 * i1 + q0 * q1) for i0, q0, i1, q1 in zip(I, Q, I[1:], Q[1:])]
    acc = [0.0]
    acc.extend(itertools.accumulate(d))
    return acc


def _chip_steps(acc, t0, sps, n0, nchips):
    """phase step of chips n0..n0+nchips-1 for timing phase t0 (samples)"""
    out = []
    n = len(acc) - 1
    if sps == int(sps) and t0 == int(t0):
        s = int(sps); b = int(t0) + n0 * s
        e = min(b + nchips * s, n - n % 1)
        pts = acc[b:e + 1:s]
        return list(map(operator.sub, pts[1:], pts[:-1]))
    prev = None
    for k in range(n0, n0 + nchips + 1):
        t = t0 + k * sps
        i = int(t)
        if i + 1 > n:
            break
        f = t - i
        v = acc[i] + f * (acc[i + 1] - acc[i]) if f else acc[i]
        if prev is not None:
            out.append(v - prev)
        prev = v
    return out


def _find_sync(steps, bias=0.0):
    """steps: chip phase steps. returns (best_err, index of the first SYNC interval) or None"""
    w = 0; best = None
    bc = int.bit_count if hasattr(int, "bit_count") else (lambda v: bin(v).count("1"))
    for j, s in enumerate(steps):
        w = ((w << 1) | (1 if s > bias else 0)) & M95
        if j >= 94:
            e = bc(w ^ SYNC)
            if e <= SYNC_MAXERR and (best is None or e < best[0]):
                best = (e, j - 94)
                if e <= 2:
                    break
    return best


def _decode_at(acc, fs, t0, i_sync, steps_head, amp_of, tags):
    """decode a frame whose SYNC pattern starts at chip interval i_sync (index into the chip grid of t0)"""
    sps = fs / 2.0
    bc = int.bit_count if hasattr(int, "bit_count") else (lambda v: bin(v).count("1"))
    # chip grid: step index j covers chips j..j+1 boundary -> interval number (j+1) relative to grid chip 0.
    # SYNC interval 0 is interval 1 of the last preamble symbol, so that symbol starts at chip c0 = i_sync - 1 + 0
    c_pre = i_sync - 1 + 1 - 1          # grid step index of the interval 0 (boundary) of the last preamble symbol
    # CFO from the last preamble symbol(s): mean(step - d*pi/2)
    hp = math.pi / 2
    k0 = max(0, c_pre - 32 * 6)
    k0 += (c_pre - k0) % 32             # whole symbols back
    seg = steps_head[k0 + 1:c_pre + 32]  # skip the first boundary interval
    exp = []
    while len(exp) < len(seg):
        exp.extend(PRE_BITS[1:] + PRE_BITS[:1])
    if seg:
        cfo = sum(s - (hp if b else -hp) for s, b in zip(seg, exp)) / len(seg)
    else:
        cfo = 0.0
    c_phr = c_pre + 96                   # step index of the boundary interval of the first PHR symbol
    need = 2 * 32
    st = _chip_steps(acc, t0, sps, c_phr, need + 2)
    if len(st) < need:
        return None

    def symbols(st, nsym):
        out = []; errs = 0
        for s in range(nsym):
            w = 0
            for v in st[32 * s + 1:32 * s + 32]:
                w = (w << 1) | (1 if v > cfo else 0)
            best = 99; bi = 0
            for i, t in enumerate(TMPL):
                e = bc(w ^ t)
                if e < best:
                    best = e; bi = i
            out.append(bi); errs += best
        return out, errs
    sy, e0 = symbols(st, 2)
    ln = (sy[0] | sy[1] << 4) & 0x7F
    nsym = 2 * ln
    st = _chip_steps(acc, t0, sps, c_phr + 64, nsym * 32 + 1)
    have = len(st) // 32
    sy, e1 = symbols(st, min(nsym, have))
    psdu = bytes(sy[i] | sy[i + 1] << 4 for i in range(0, len(sy) - 1, 2))
    complete = len(psdu) == ln
    ok = complete and ln >= 3 and crc16(psdu[:-2]) == (psdu[-2] | psdu[-1] << 8)
    s0 = int(t0 + (c_pre - 7 * 32) * sps); s1 = int(t0 + (c_phr + 64 + nsym * 32) * sps)
    a, g = amp_of(max(s0, 0), min(s1, len(acc) - 1))
    return dict(psdu=psdu, len=ln, fcs_ok=ok, complete=complete, cfo_khz=cfo / (2 * math.pi) * 2000.0,
                amp=a, gain_idx=g, start=s0, end=s1, chip_err=e0 + e1, nsym=len(sy) + 2)


def decode(raw, fs, max_frames=8):
    """find and decode all frames in a block of dump words"""
    I, Q = unpack(raw)
    n = len(I)
    sps = fs / 2.0
    if n < 12 * 32 * sps:
        return []
    acc = _phase(I, Q)

    def amp_of(s0, s1):
        step = max(1, (s1 - s0) // 200)
        idx = range(s0, s1, step)
        if not len(idx):
            return 0.0, -1
        a = sum(math.hypot(I[i], Q[i]) for i in idx) / len(idx) / 16.0
        tg = sorted(Q[i] & 15 for i in idx)
        return a, tg[len(tg) // 2]
    frames = []
    pos = 0                                   # first sample not yet consumed
    step_t = 0.5 if sps != int(sps) else 1.0
    phases = [i * step_t for i in range(int(round(sps / step_t)))]
    nch_total = int((n - 2) / sps) - 1
    all_steps = {}
    while len(frames) < max_frames:
        best = None
        for t0 in phases:
            if t0 not in all_steps:
                all_steps[t0] = _chip_steps(acc, t0, sps, 0, nch_total)
            st = all_steps[t0]
            c_from = int(max(0, (pos - t0) / sps))
            r = _find_sync(st[c_from:])
            if r and (best is None or r[0] < best[0] or (r[0] == best[0] and r[1] + c_from < best[2] - 40)):
                best = (r[0], t0, r[1] + c_from)
        if not best:
            break
        err, t0, isync = best
        # among timing phases that see the same sync (within 1 chip), prefer the one with the widest eye
        cands = []
        for t in phases:
            st = all_steps[t]
            lo = max(0, isync - 2)
            r = _find_sync(st[lo:lo + 95 + 4])
            if r:
                seg = st[lo + r[1]:lo + r[1] + 95]
                cands.append((r[0], -sum(abs(v) for v in seg), t, lo + r[1]))
        cands.sort()
        out = None
        for e, _, t, i_s in cands[:3]:
            f = _decode_at(acc, fs, t, i_s, all_steps[t], amp_of, None)
            if f:
                f["sfd_err"] = e
                if out is None or (f["fcs_ok"] and not out["fcs_ok"]):
                    out = f
                if f["fcs_ok"]:
                    break
        if out:
            frames.append(out)
            pos = max(out["end"], int(t0 + (isync + 95) * sps))
        else:
            pos = int(t0 + (isync + 95) * sps)
        if pos >= n - 12 * 32 * sps:
            break
    return frames


if __name__ == "__main__":
    if len(sys.argv) < 3:
        raise SystemExit(__doc__)
    fs = float(sys.argv[1]); tot = ok = 0
    import time
    for fn in sys.argv[2:]:
        raw = open(fn, "rb").read()
        try:
            e = json.load(open(fn + ".json"))["end"] & 0x7FFF
            raw = raw[4 * (e + 1):] + raw[:4 * (e + 1)]
        except (OSError, KeyError, ValueError):
            pass
        t = time.time()
        fr = decode(raw, fs)
        dt = time.time() - t
        tot += 1; ok += any(f["fcs_ok"] for f in fr)
        print(fn.split("/")[-1], "%.0f ms" % (dt * 1e3), "; ".join(
            "len %d fcs %s cfo %+.1f kHz amp %.0f g%d sfd_err %d chip_err %d @%d %s" % (
                f["len"], "ok" if f["fcs_ok"] else "BAD", f["cfo_khz"], f["amp"], f["gain_idx"], f["sfd_err"],
                f["chip_err"], f["start"], f["psdu"].hex()) for f in fr) or "no frame")
    print("captures %d, with a good frame %d" % (tot, ok))
