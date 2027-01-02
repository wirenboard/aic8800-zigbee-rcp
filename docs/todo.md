# TODO

## Channel filter

The sync search takes every fourth sample of a 20 MHz wide recording, so everything 5 and 10 MHz away folds onto the
channel. We lose more sensitivity here than anywhere else.

The mean of four samples has its zeros at 5 and 10 MHz; the [spectra](how-it-works.md#capture-bandwidth) show what it does
to a neighbour. On recorded air it gained 9–12 dB for signals below the noise, and a filter matched to the chip pulse up
to 3 dB more. Both are in the code (`rcpd.py --wmf`), but on the chip they made reception worse.

One reason was a bug: the assembly `zb_fe()` ignored the matched filter, while the decoder still corrected for its delay and
started 0.8 chip off. In the emulator no frame got through. That is fixed: the small layout, which has no room for the
filter, now uses the plain mean, the others have the filter. It has not been on a stick since. The other reason remains:
filter and search together are slower than the air, and the reader falls behind. So `--wmf` still loses more than it gains.

There also seem to be two hardware notch filters in the receive path. We couldn't get them to do anything.

## Soft-decision decoder

In `make LAYOUT=soft`, which has never run on a stick:

- `zbacq.c` finds the preamble, the timing and the carrier offset by adding up whole symbols, and then looks for the SFD.
- `zbsoft.c` decodes by correlating whole symbols instead of deciding every chip.
- `core2.c` runs the search on the [spare core](#spare-core), on everything that is recorded (`rcpd.py --core2`).

On synthetic noise half of the frames get through at about 5 dB less signal than with the old search and the soft decoder.
In the emulator the whole firmware receives 30 of 32 frames at -2 dB and 53 of 104 at -4 dB in the 2 MHz of the channel,
40 octets each, with the ACK in time. The small layout gets none at 6 dB.

`--wmf` without `--core2` does the search on the first core. That works in the emulator at 1.3 cycles per instruction and
fails at 1.6. With the spare core 1.6 is no problem and about 2 is the limit.

Next: list decoding (on the bench another 1 dB), a filter for narrow emitters inside the channel, and the sum of a frame
and its retransmission.

## Preamble detector

`det.c` (`make LAYOUT=big`) has a longer window and a narrow-band test. Together with the filter it gained about 6 dB on
recordings. On the chip it received a few frames out of 200, and we still don't know why. Don't use it yet.

## AGC

The gain control is made for Wi-Fi and reacts to anything in the 20 MHz. It runs a small loadable program. We got a trivial
one of our own to run; one that suits 802.15.4 still has to be written.

## RSSI, energy scan, transmit power

- RSSI is derived from the gain index, in steps of about 5 dB. The modem has a power meter, but it measures 20 MHz.
- No energy scan.
- The transmit power set by the host is ignored.

## Spare core

The chip has three Cortex-M4 cores: Wi-Fi, Bluetooth and one that the vendor's firmware does not use. The third one sees the
same RAM and radio registers. We have started it and read the ring with it at 20 Msps. `core2.c` searches for preambles with
it, so far only in the emulator. What has to be checked on a stick: that it starts from there, how much the two cores slow
each other down when both read RAM, and that bit 6 of `0x40500128` puts it back into reset (taken over from the Bluetooth
core). If it does not start or stops, the first core does the search.

With the MAC loop there, the vendor's firmware could keep running normally, and the first core would have time for the filter.
It is not clear whether USB traffic would still disturb the transmit loop, since the cores share the RAM.

## Running at 160 MHz

We listen at 240 MHz; the vendor's firmware runs the core at 160 MHz. It has not failed on us, but we know nothing about the margin
over temperature or between chips, and we do not raise the core voltage.

The current version has not been tried at 160 MHz. On paper it is tight: 34 instructions per sample in the search, with 32
cycles available. The search only runs after a detector hit, so some lag may be acceptable. Using two cores would also help.

## USB during transmission

The transmit loop counts cycles and needs silence on USB. It could instead check a timer on every chip and correct the next
frequency word for the delay.

## Coexistence with Wi-Fi and Bluetooth

At the moment the stick does either Zigbee or Wi-Fi, because the RF test firmware has no network functions. Doing both means
porting our code to the normal firmware and sharing one synthesizer and one receive path.

Time slots are the obvious way. Wi-Fi can tell the access point that it will be away, but Zigbee devices send when they
like, and their retries would have to cover the gaps. If the Zigbee channel lies inside the Wi-Fi channel, the recorder might
see both without retuning, at four times the sample rate. We have not tried this. Transmitting always interrupts Wi-Fi.

Bluetooth has its own core and radio path, but its radio does not work under the RF test firmware. In the normal firmware
it seems to share time slots with Wi-Fi, judging by the code, and Zigbee would be a third user.

There is also no way to tell another Wi-Fi radio in the same box that a frame is coming in (PTA).

## Thread

- Frames of the 2015 version need an enhanced ACK. The chip sends an ordinary one, which is wrong.
- A secured Data Request is not recognised, so frame pending is not set.
- Transmission at a given time is only as exact as USB, a few milliseconds.

## Source match

- 16 short addresses. Devices that poll with a long address are always told that data is waiting.
- zigbee-on-host does not fill the table, [our fork](https://github.com/wirenboard/zigbee-on-host/tree/feature/source-match) does.

## Testing

- `aicboot.py` and `aic8800-rcp.sh` were rewritten for this repository and have not been run on a stick since.
- Runs of hours, many devices, temperature, other stick models.
- The SDIO version of the chip needs another firmware build with other addresses.
- systemd unit and package.
