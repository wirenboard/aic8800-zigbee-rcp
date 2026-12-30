# How it works

The AIC8800D80 is a Wi-Fi 6 / Bluetooth chip. It has no 802.15.4 modem, and its Wi-Fi modem cannot be taught another
modulation. But the Wi-Fi radio has two debug features: a recorder that writes raw I/Q samples to RAM, and a test-tone
generator with a frequency register. A modem needs little more than that, and the rest is code on the chip's own Cortex-M4.

The numbers below were measured on a stick, except where the text says otherwise. Open problems are in [todo.md](todo.md).

- [The recorder: speed, bandwidth, ring size](#the-recorder)
- [Reading the ring while it is being written](#reading-the-ring-while-it-is-being-written)
- [Finding a frame](#finding-a-frame)
- [Demodulating](#demodulating)
- [Acknowledging in time](#acknowledging-in-time)
- [Transmitting](#transmitting)
- [Talking to the host](#talking-to-the-host)
- [Where the code lives](#where-the-code-lives)

## The recorder

The recorder copies the output of the receive path to RAM without the CPU. Each sample is one 32-bit word: 12 bits of I,
12 bits of Q, and the current AGC gain index in the low 4 bits.

### Why the ring is 128 KB

This is a property of the hardware, not a choice made here. The write index counts 32768 words and then wraps:
32768 × 4 bytes = 128 KB, always at `0x100000–0x11FFFF`. We found no register for the base address or the length.
The ring is split into two banks of 64 KB, and that split matters later.

Since the size is fixed, the only way to get a longer recording is to write more slowly.

### Slowing the radio down

An 802.15.4 frame lasts from 0.35 ms (an ACK) to 4.26 ms (127 octets). The normal mode of the recorder is far too fast:

| Receiver mode | New samples | Ring holds |
|---|---|---|
| Normal, 20 MHz Wi-Fi | 80 Msps, each written twice | 0.2 ms |
| 5 MHz mode, slowest clean setting | 5 Msps | 6.55 ms |
| 5 MHz mode, single words | 20 Msps | 1.64 ms |
| **5 MHz mode, each sample twice (used here)** | **20 Msps** | **0.82 ms** |

The trick is the receiver's narrow 5 MHz mode. It divides every clock after the ADC by four, including the recorder's.

5 Msps looks ideal, since the longest frame fits in the ring. The first version worked that way, but there are two problems:

1. **5 Msps is made by dropping three samples of four, with no filter in front.** Noise and signals from 5 and 10 MHz away
   then land on top of the Zigbee channel. In recordings, averaging four samples instead of picking one lowered the idle
   noise by 4.5 dB.
2. **The ACK would be late.** A bank can be read only after the recorder has left it, and at 5 Msps that takes up to 3.3 ms.

So the recorder runs at 20 Msps. Writing each sample twice wastes half of the ring on purpose: a bank then lasts only
0.41 ms, and the CPU gets each piece of the frame sooner. The frame no longer fits in the ring, so it has to be decoded
while it is still on the air.

Rates in between, such as 4 Msps, are not usable. The divider accepts them, but the recorder then replaces 3–10 % of the
words with copies of later ones.

### The 5 MHz mode does not filter

The name suggests that the receiver becomes 5 MHz wide. It does not. A test signal 5 or 10 MHz away from the channel
arrives at full strength at all five receive tap points we tried. The recording is about 20 MHz wide, and a Zigbee channel
takes 2 MHz of it. This has consequences all over the design:

- nearby Wi-Fi reaches the samples and also moves the gain, because the AGC reacts to everything in those 20 MHz;
- gain and signal level say little about whether a Zigbee frame is present;
- any filtering has to be done in software, with 12 CPU cycles available per sample.

This is the main reason why the sensitivity is worse than that of a real Zigbee chip.

## Reading the ring while it is being written

A bank that belongs to the recorder reads as a constant, so at first sight the ring can be read only after a stop. But two
bits of the control register (`0x40342004`, bits 8 and 9) say which banks the recorder owns, and they can be changed while
it runs. The CPU gives the recorder the bank it is about to enter and reads the other one. Around the boundary the recorder
owns both, so no sample is lost.

The write position cannot be read while the recorder runs either. It does not have to be: the recorder and a free-running
timer (`0x4032011C`) use the same clock, so the position follows from the time since the start, three ticks per sample.
After a stop request the recorder writes for another 32 µs, about 640 samples, and the code has to allow for that.

## Finding a frame

Searching all samples for a frame start all the time is too expensive, so something cheap must first say "look here".

**What did not work: the gain.** A strong frame makes the AGC lower the gain, which is easy to see. That works in a quiet
room. Among many Wi-Fi networks the gain moves 60–100 times a second for other reasons, and weak frames do not move it at
all.

**What works: the preamble repeats.** An 802.15.4 preamble is the same 16 µs symbol eight times. The code multiplies each
sample by the conjugate of the one 16 µs earlier and adds up the products over 64 µs. For a preamble the sum is close to
the signal energy, at any level and with any carrier offset. For noise and most other signals it is about 0.15 of it.
The threshold is 0.69 and has to hold for 16 µs.

**Where the samples come from.** The ring is no use here, since the bank being written is unreadable. But register
`0x40342238` shows the sample that is on the receive path at this moment. The loop adds up four readings in a row as a
crude low-pass filter, and does so every 2.67 µs, six times per symbol.

**What happens on a hit.** The recorder is not restarted, because that would cost 32 µs of preamble. The code works out
where in the ring the preamble began and starts the demodulator there.

False hits remain: an unmodulated carrier also repeats after 16 µs, and so can the 16 µs symbols of Wi-Fi 6.
Each one occupies the receiver for less than a millisecond.

## Demodulating

**The modulation is simpler than its name.** O-QPSK with half-sine pulses is the same signal as MSK: during every 0.5 µs
chip the phase turns by 90°, forwards or back. The receiver needs no carrier recovery. It compares the phase at two points
one chip apart, and the sign of the turn is the chip. This is one multiply instruction on two packed samples.

**Search.** The search runs on a 5 Msps copy, that is, on every fourth sample. It looks for the last preamble symbol
together with the start-of-frame byte, 95 chips in all, and accepts up to 18 wrong ones. Several sampling phases are tried
in parallel.

**Decoding.** After that the frame is decoded from the full 20 Msps recording. Each chip uses the four samples around its
boundary, and each group of 32 chips becomes the nearest of the 16 symbols. From time to time the decoder also checks the
timing one sample earlier and later and follows the better one. Without this, long frames from a sender with a different
crystal fall apart: 80 ppm over 4 ms is more than half a chip.

**Speed.** The inner loops are hand-written Cortex-M4 DSP assembly (`zbfast.S`). It brought the search from 131 to 34
instructions per sample. At 5 Msps the CPU has 32 cycles per sample at its normal 160 MHz and 48 at 240 MHz, which is why
the core runs at 240 MHz while it listens. One bit selects a 480 MHz source instead of 320 MHz in front of a divider by two.

## Acknowledging in time

This was the hardest part. The standard asks for the ACK 192 µs after the end of the frame, and the sender gives up
after 864 µs. The host is behind USB and milliseconds away, so the chip has to do it alone.

![Timing of a received frame and its ACK](ack-timing.svg)

1. The first bank is decoded while the rest of the frame is still on the air.
2. The length byte tells when the frame ends. At that moment the recorder is stopped, which makes the rest of the ring
   readable at once. Waiting for the end of the bank would take up to 0.41 ms more.
3. Only the tail is left to decode. Then come the checksum, the address filter and the ACK.

The ACK starts 232 µs after the frame. That is 40 µs late on purpose: with exactly 192 µs, a Silicon Labs receiver missed
about every tenth one.

The ACK to a Data Request also says whether there is something waiting for the device. The chip looks this up in a table of
16 short addresses, which the host fills. Without the table every sleepy device is told "yes" and keeps its receiver
on for nothing.

## Transmitting

**One register write per chip.** Since a chip is a phase turn at constant speed, it is also a tone: 500 kHz above the
carrier for 0.5 µs, or 500 kHz below. The test-tone generator has a frequency word (`0x4034206C`), and its phase stays
continuous when the word changes. So the CPU writes "above" or "below" two million times a second, and the result is a
valid 802.15.4 signal.

**No timer, just counted cycles.** The loop in `tx.S` has no branches that depend on the data and takes exactly 80 cycles
per chip. Interrupts are off for the whole frame, up to 4.3 ms.

**The core slows down to 160 MHz.** At 240 MHz a receiver got only 50–75 % of the same frames, at 160 MHz all of them. We do
not know why.

**The host must keep quiet on USB.** Bus traffic steals cycles from the loop and stretches the frame by about 1 %, and
half of the frames are lost. The daemon therefore sends nothing between a transmit request and its result.

**Fast switching.** The vendor's own test command takes 600 ms to turn the transmitter on, because of its long delays.
Three register writes do the same, and the first chip can follow at once.

Before a frame from the host, the chip does CSMA-CA with random backoff. The channel counts as busy when the gain is clearly
below its idle level. If no ACK comes, the chip repeats the frame by itself.

## Talking to the host

The vendor's RF test firmware keeps running: it brings up the radio and handles USB. Our code, the stub, is hooked in front of
one of its debug commands, and the MAC loop runs inside that command. While it runs, the firmware cannot serve other
commands, but it still queues them. The loop watches the queue and returns when the host has sent something.

Early versions lost frames here. After each frame the host needed 1.5–5 ms to fetch it and start the next call, and the
chip was deaf in between. Now the next call is always waiting in the queue and starts about 0.05 ms after the previous one.
The recorder keeps running across the gap.

The daemon `rcpd.py` turns this into Spinel, the protocol of OpenThread radio co-processors, over TCP.

## Where the code lives

Nothing is written to flash or fuses. The firmware is loaded into RAM and the stub is placed next to it. The addresses
are valid for one build of that firmware only, so the loader checks its SHA-256. A power cycle brings the stick back as it
was.

| RAM | Use |
|---|---|
| `0x100000–0x11FFFF` | I/Q ring |
| `0x120000–0x1654C5` | vendor RF test firmware |
| `0x19A000–0x19DFFF` | MAC state and event log |
| `0x1DA000–0x1DEFFF` | the stub, its control block and the output buffer |

`tests/emu_rcp.py` runs the built stub on an emulated Cortex-M4 with a model of the recorder, the timer, the AGC and the
host, and feeds it synthetic frames. It reports lost frames and the ACK timing.
