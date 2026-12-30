# Zigbee on a Wi-Fi dongle

[![CI](https://github.com/wirenboard/aic8800-zigbee-rcp/actions/workflows/ci.yml/badge.svg)](https://github.com/wirenboard/aic8800-zigbee-rcp/actions/workflows/ci.yml)

**Turn a USB Wi-Fi stick with the AIC8800D80 chip into a working Zigbee coordinator radio. No soldering, no extra chip.**

[![License: MIT](https://img.shields.io/badge/license-MIT-282828)](LICENSE)
![Chip: AIC8800D80](https://img.shields.io/badge/chip-AIC8800D80-007EA7)
![Protocol: Spinel RCP](https://img.shields.io/badge/protocol-Spinel%20RCP-007EA7)

The AIC8800D80 has Wi-Fi and Bluetooth, but no 802.15.4 modem. This project adds one in software. Code that runs on the
chip's own Cortex-M4 decodes Zigbee frames from raw I/Q samples and transmits by steering the radio's test tone chip by chip.
The host sees an ordinary radio co-processor (RCP) that works with [zigbee2mqtt](https://www.zigbee2mqtt.io/) through
[zigbee-on-host](https://github.com/Nerivec/zigbee-on-host).

![Architecture](docs/architecture.svg)

While the stick is a Zigbee radio, its Wi-Fi and Bluetooth do not work.

## What works

| | |
|---|---|
| Receive, transmit, channels 11–26 | ✅ |
| Automatic ACK, address filter, CSMA-CA, retries | ✅ on the chip |
| Joining as a router, an end device and a sleepy device | ✅ |
| zigbee2mqtt | ✅ |
| OpenThread | 🧪 the host stack runs against the simulated radio, not tried on the air |
| Weak signals | ⚠️ an estimated 10–15 dB worse than a dedicated Zigbee chip |
| RSSI | ⚠️ rough, not calibrated |
| Energy scan, Thread 1.2 enhanced ACK | ❌ |

### Measured on the air

| Test | Result |
|---|---|
| Nine minutes in a zigbee2mqtt network, test device sending | 4200 of 4200 messages delivered, 7 MAC retries in 8912 frames |
| Same Wi-Fi channel, busy about 88 % of the time: 100 reads and 100 switch commands | 200 of 200 answered, median 74–82 ms |
| ACK start after the end of a frame | 232 µs |

Devices that joined: IKEA STYRBAR remote, Silicon Labs EFR32 with EmberZNet, Trident T32CM11 with ZBOSS.

## Quick start

You need a Linux machine, Python 3, `make`, `gcc`, `arm-none-eabi-gcc`, `curl`, `usb_modeswitch` and an AIC8800D80 stick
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

To go back to Wi-Fi, stop the program and replug the stick. Nothing is written to its flash.

### Tips

- **Choose the channel carefully.** The receiver has no channel filter, so nearby Wi-Fi hurts more than usual. Channels 25
  and 26 are often the quietest.
- **Sleepy devices** that poll often need source matching in the host. It is in the
  [`feature/source-match`](https://github.com/wirenboard/zigbee-on-host/tree/feature/source-match) branch of our
  zigbee-on-host fork.
- **The TCP port has no authentication.** Keep it on localhost or a trusted network.

## Try it without hardware

```sh
python3 host/rcpd.py --radio sim -v       # a simulated radio behind the same Spinel server
python3 tests/air_selftest.py             # two simulated radios: filter, ACK, retries

pip install numpy unicorn                 # run the real firmware on an emulated Cortex-M4
python3 tests/emu_rcp.py n=20 flags=0xF0000020 pskip=11 len=12-127 host=4-7 away=0.05 period=14
```

## Inside

| Path | |
|---|---|
| [`firmware/`](firmware) | the code on the chip: demodulator, preamble detector, modulator, MAC |
| [`host/`](host) | USB access, loader, installer and the Spinel server. Python standard library only |
| [`tests/`](tests) | simulated air and the chip emulator |
| [`docs/how-it-works.md`](docs/how-it-works.md) | the tricks and the reasons for them: capture bandwidth, finding a frame, ACK timing, transmitter |
| [`docs/todo.md`](docs/todo.md) | what is missing and what is known about it |

### What is next

The biggest open items, with details in [`docs/todo.md`](docs/todo.md):

- a channel filter in front of the frame search, for weak signals and busy bands;
- moving the radio code to the chip's unused third core;
- listening at the normal 160 MHz core clock instead of 240 MHz;
- sharing the stick with Wi-Fi and Bluetooth;
- Thread on the air.

## Related work

- [open-aic8800](https://github.com/AlecDusheck/open-aic8800): an independent Thread radio for the same chip.
- [esp-sdr-zephyr](https://github.com/cyber-murmel/esp-sdr-zephyr): a software 802.15.4 modem on the ESP32-S3.

## License

[MIT](LICENSE). The vendor's firmware is not part of this repository; the script downloads it from a third-party mirror, and
its own terms apply.

This project is not affiliated with AICSemi. Much of the code and text was written with AI assistants.
