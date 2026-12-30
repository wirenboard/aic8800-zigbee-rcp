#!/bin/sh
# Bring an AIC8800D80 stick up as an 802.15.4 radio and serve it over TCP. Runs in the foreground; needs root.
# usage: aic8800-rcp.sh [rcpd.py options]        e.g. aic8800-rcp.sh --listen 127.0.0.1:9999 -v
set -eu
cd "$(dirname "$0")"
have() { grep -lx "$1" /sys/bus/usb/devices/*/idProduct 2>/dev/null | while read -r f; do
    grep -qx a69c "${f%idProduct}idVendor" && echo y; done | grep -q y; }
wait_for() { for _ in 1 2 3 4 5 6 7 8 9 10; do have "$1" && return 0; sleep 1; done; return 1; }

[ -f ../firmware/build/stub.bin ] || { echo "build the firmware first: make -C firmware"; exit 1; }
if have 5721; then                          # shows up as a disk with the Windows driver
    usb_modeswitch -KQ -v a69c -p 5721 || true
    wait_for 8d80 || { echo "the stick did not switch to its loader"; exit 1; }
fi
if have 8d80; then
    rm -f zbrx_state.json                   # registers saved before the power cycle
    python3 aicboot.py
    wait_for 8d81 || { echo "the RF test firmware did not start"; exit 1; }
    sleep 5                                 # it does not take commands right after it appears
fi
have 8d81 || { echo "no AIC8800D80 stick found"; exit 1; }
python3 rxdemod.py install
exec python3 rcpd.py --radio aic "$@"
