# TODO

What is missing, why it matters and what is already known. Roughly in order of value. Nothing here is promised.

## Radio

### Filter before the search
The recording is about 20 MHz wide, and the search looks at every fourth sample. Everything 5 and 10 MHz away folds onto the
channel. This costs the most sensitivity.

- Averaging four samples has zeros exactly at 5 and 10 MHz. On recorded air it gave 9–12 dB for signals below the noise.
- A filter matched to the chip pulse adds up to 3 dB more. It is in the code behind `rcpd.py --wmf`.
- On the chip it made things worse: the filtering copy takes 4.4 µs of every 12.8 µs, and with hundreds of false hits a
  second the reader falls behind. It needs an assembly version of `zb_fe()`, or it should run only once the search has
  something to hold on to.
- The receive path seems to have two hardware notch filters. We could not make them act.

### Better preamble detector
`det.c` uses a longer window and a narrow-band test. On recordings, detector and averaging search together gave about 6 dB.
On the chip it received only a few frames of 200: it triggered on a narrow-band source nearby and missed strong frames,
and the fixes tried so far did not help. Do not use it yet; to work on it, build with `make LAYOUT=big`.

### Our own gain control
The AGC is tuned for Wi-Fi and reacts to all Wi-Fi in the 20 MHz. It runs a small program that can be replaced, and
a trivial one of our own has already run on the chip. A version that suits 802.15.4 is still to be written.

### RSSI, energy scan and transmit power
- RSSI is a guess from the gain index, in steps of about 5 dB. The modem has a power meter that may do better, but it
  measures 20 MHz, not one Zigbee channel.
- Energy scan is missing, so the host cannot choose a quiet channel by itself.
- The transmit power requested by the host is ignored. The chip always sends at one fixed setting.

## CPU

### Run on the second core
The chip has three Cortex-M4 cores: one for Wi-Fi, one for Bluetooth and one that the vendor's firmware leaves unused. The
spare core sees the same RAM, the I/Q ring and the radio registers. We have started it and used it to drain the ring at
20 Msps, but not for Zigbee.

- The MAC loop would no longer block the vendor's firmware, and the tricks with queued calls could go.
- The first core would be free for part of the work, for example the filter.
- To check: whether USB traffic still disturbs the transmit loop when it runs on another core. They share the RAM and the bus.

### Work without the overclock
The core listens at 240 MHz, while the vendor's firmware runs it at 160 MHz. We have not seen it fail, but there is no data on
the margin over temperature or between chips, and the core voltage is not raised.

- At 160 MHz the search needs about 34 instructions per sample and has 32 cycles, so it does not keep up as it is.
- Ways out: split the work between two cores, or search only a short window after the detector has fired.
- Transmission already runs at 160 MHz.

### Transmit while USB is busy
The transmit loop counts cycles, so the host has to stay silent. It could measure how late each chip is and correct the next
frequency word to bring the phase back. The silence and the 0.4 ms wait before each frame would then not be needed.

## Coexistence

### Zigbee and Wi-Fi together
Today it is one or the other: the stick runs the vendor's RF test firmware, which has no network functions. Both at once
needs the stub ported to the normal Wi-Fi firmware, and then the radio has to be shared.

- There is one synthesizer and one receive path for Wi-Fi, so the radio has to be divided in time. Wi-Fi can announce its
  absence to the access point, but Zigbee devices send whenever they like. Their retries would have to cover the gaps.
- If the Zigbee channel lies inside the Wi-Fi channel, the recorder might catch both without retuning. In the normal
  mode it writes four times faster, so the CPU budget is the problem. This is an idea, not tested.
- Transmission uses the Wi-Fi transmitter and always interrupts Wi-Fi.

### Zigbee and Bluetooth together
Bluetooth has its own core and radio path, but its radio does not work under the RF test firmware. The normal firmware already shares the air between
Wi-Fi and Bluetooth by time slots, and Zigbee would have to become a third user.

### Other radios nearby
There is no signal to tell a Wi-Fi radio in the same box that a Zigbee frame is coming in. Other vendors do this with PTA
wires. A software version in the host would be a start.

## Protocol

### Thread
OpenThread has only run against the simulated radio. Known gaps on the chip:

- frames of the 2015 version need an enhanced ACK; the chip answers them with an ordinary one, which is wrong;
- in a secured Data Request the command is not recognised, so the "data waiting" flag is not set;
- transmission at an exact time, which sleepy Thread devices need, is only as precise as USB, a few milliseconds.

### Source match
- The table holds 16 short addresses. Devices polling with a long address are always told that data is waiting.
- zigbee-on-host does not fill the table yet. Our fork does, in
  [`feature/source-match`](https://github.com/wirenboard/zigbee-on-host/tree/feature/source-match).

## Testing and packaging

- The loader and the start script were rewritten for this repository and have not been run on a real stick since.
- Runs longer than about ten minutes and networks with many devices.
- Behaviour over temperature, and more than one stick model.
- The SDIO version of the chip. It needs another build of the vendor's firmware, with other addresses.
- A systemd unit and a package, so that the stick comes up by itself after a reboot.
