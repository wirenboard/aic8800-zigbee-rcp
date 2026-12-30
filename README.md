# aic8800-zigbee-rcp

[![CI](https://github.com/wirenboard/aic8800-zigbee-rcp/actions/workflows/ci.yml/badge.svg)](https://github.com/wirenboard/aic8800-zigbee-rcp/actions/workflows/ci.yml)
[![License: MIT](https://img.shields.io/badge/license-MIT-282828)](LICENSE)

Zigbee radio firmware for USB Wi-Fi sticks with the AICSemi AIC8800D80.

The chip can't do 802.15.4. But it has a debug recorder that dumps raw I/Q from the Wi-Fi receiver into RAM, and a
test-tone generator whose frequency can be changed on the fly. So we receive with the first and transmit with the second:
a Zigbee signal is a tone that hops 500 kHz up or down, and the firmware rewrites the tone's frequency two million times
a second.
The demodulator and the time-critical part of the MAC run on the Wi-Fi core, a Cortex-M4.

To the host it is a Spinel RCP, a radio co-processor as OpenThread defines it, on a TCP port. We use it with [zigbee2mqtt](https://www.zigbee2mqtt.io/) and
[zigbee-on-host](https://github.com/Nerivec/zigbee-on-host). While it runs, the stick does no Wi-Fi or Bluetooth.

![Architecture](docs/architecture.svg)

[How it works](docs/how-it-works.md) has the details and the things that went wrong, [TODO](docs/todo.md) is what's left to do.

## Status

| Feature | State | Notes |
|---|---|---|
| Receive and transmit, channels 11–26 | works | |
| ACK, address filter, CSMA-CA, retries | works | all on the chip |
| Joining of routers, end devices and sleepy devices | works | |
| zigbee2mqtt | works | joined so far: an IKEA STYRBAR remote, a Silicon Labs EFR32 with EmberZNet, a Trident T32CM11 with ZBOSS |
| Weak signals | poor | we estimate 10–15 dB worse than a real Zigbee chip |
| RSSI | poor | a rough guess, not calibrated |
| Energy scan | missing | |
| Enhanced ACK (Thread 1.2) | missing | |
| OpenThread | not tried on the air | runs against the simulated radio |

Some numbers:

| Test | Result |
|---|---|
| Nine minutes in a zigbee2mqtt network, test device sending | 4200 of 4200 messages delivered, 7 MAC retries in 8912 frames |
| Same Wi-Fi channel, busy about 88 % of the time: 100 reads and 100 switch commands | 200 of 200 answered, median 74–82 ms |
| ACK start after the end of a frame | 232 µs |

## Quick start

You'll need a Linux machine, Python 3, `make`, `gcc`, `arm-none-eabi-gcc`, `curl`, `usb_modeswitch` and an AIC8800D80 stick
(USB ID `a69c:5721`, `a69c:8d80` or `a69c:8d81`, chip revision U02 or U03). The vendor's Wi-Fi driver must not be
loaded for the stick.

```sh
git clone https://github.com/wirenboard/aic8800-zigbee-rcp && cd aic8800-zigbee-rcp

make -C firmware                  # build the code that runs on the chip
host/fetch-firmware.sh            # download the vendor's RF test firmware and check it
sudo host/aic8800-rcp.sh -v       # start the stick and serve it on 127.0.0.1:9999
```

Then point zigbee2mqtt at it:

```yaml
serial:
  port: tcp://127.0.0.1:9999
  adapter: zoh
```

A complete example is in [`examples/zigbee2mqtt`](examples/zigbee2mqtt/configuration.yaml).

To go back to Wi-Fi, stop the program and replug the stick. We don't write anything to its flash.

### Notes

There is no channel filter in the receiver: it hears 20 MHz around the Zigbee channel
([measured](docs/how-it-works.md#capture-bandwidth)), so nearby Wi-Fi hurts more than usual. Try channels 25 and 26 first.

Sleepy devices that poll often need source matching in the host. zigbee-on-host doesn't have it yet, our fork does, in the
[`feature/source-match`](https://github.com/wirenboard/zigbee-on-host/tree/feature/source-match) branch.

There is no authentication on the TCP port, so keep it on localhost or a network you trust.

## Try it without hardware

```sh
python3 host/rcpd.py --radio sim -v       # a simulated radio behind the same Spinel server
python3 tests/air_selftest.py             # two simulated radios: filter, ACK, retries

pip install numpy unicorn                 # run the real firmware on an emulated Cortex-M4
python3 tests/emu_rcp.py n=20 flags=0xF0000020 pskip=11 len=12-127 host=4-7 away=0.05 period=14
```

## Source tree

- [`firmware/`](firmware): the code on the chip (demodulator, preamble detector, modulator, MAC)
- [`host/`](host): USB access, loader, installer and the Spinel server, Python standard library only
- [`tests/`](tests): simulated air and the chip emulator

## Further reading

- [How it works](docs/how-it-works.md): the radio part in detail, and the things that went wrong
- [TODO](docs/todo.md): what's left to do

## Related work

- [open-aic8800](https://github.com/AlecDusheck/open-aic8800): an independent Thread radio for the same chip.
- [esp-sdr-zephyr](https://github.com/cyber-murmel/esp-sdr-zephyr): a software 802.15.4 modem on the ESP32-S3.

## License

[MIT](LICENSE). The vendor's firmware is not part of this repository; the script downloads it from a third-party mirror, and
its own terms apply.

Much of the code and text was written with AI assistants, though sadly we still had to think for ourselves all the time.

This project is not affiliated with AICSemi.
