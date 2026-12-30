#!/usr/bin/env python3
"""Virtual air for rcpd.py --radio sim --air host:port: a UDP hub. Every datagram (4 octets node id, channel,
PSDU with FCS; an empty PSDU registers the node) is forwarded to all the other nodes that have been heard.
No timing, no collisions. Test hooks:
  --drop-nth N   drop every Nth frame that is not an ACK (deterministic loss: the sender has to retry)
  --drop-acks    drop all ACK frames (every acknowledged transmission ends in NO_ACK)
  -v             print the frames"""
import argparse, socket, sys, time

ap = argparse.ArgumentParser()
ap.add_argument("--listen", default="127.0.0.1:9990"); ap.add_argument("--drop-nth", type=int, default=0)
ap.add_argument("--drop-acks", action="store_true"); ap.add_argument("-v", "--verbose", action="store_true")
a = ap.parse_args()
host, port = a.listen.rsplit(":", 1)
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); s.bind((host, int(port)))
print("airhub: listening on %s" % a.listen, file=sys.stderr, flush=True)
nodes = {}; n = 0
while True:
    data, addr = s.recvfrom(2048)
    if len(data) < 5:
        continue
    nodes[addr] = data[:4]
    psdu = data[5:]
    if not psdu:
        continue
    ack = len(psdu) == 5 and psdu[0] & 7 == 2
    n += not ack
    drop = a.drop_acks if ack else bool(a.drop_nth and n % a.drop_nth == 0)
    if a.verbose:
        print("%.3f %s ch %d %s%s" % (time.time(), data[:4].hex(), data[4], psdu.hex(), "  DROPPED" if drop else ""), file=sys.stderr, flush=True)
    if drop:
        continue
    for other in list(nodes):
        if other != addr:
            try:
                s.sendto(data, other)
            except OSError:
                pass
