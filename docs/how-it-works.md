# How it works

The Wi-Fi modem in the AIC8800D80 is fixed hardware and cannot demodulate 802.15.4. What we use instead are two debug
features of the radio: a recorder that writes I/Q samples to RAM and a test-tone generator with a frequency register. The
rest is code on the Cortex-M4 that normally runs the Wi-Fi firmware.

Numbers were measured on a stick unless another source is named.

## The I/Q recorder

The recorder copies the output of the receive path to RAM without the CPU. A sample is one 32-bit word: 12 bits of I, 12 bits
of Q and the current AGC gain index in the low 4 bits.

It writes into a ring of 128 KB at `0x100000`. The size comes from the hardware: the write index counts 32768 words and
wraps. We found no register for the base address or the length. The ring consists of two 64 KB banks, which becomes
important below.

### Capture rate

In normal 20 MHz Wi-Fi operation the receiver produces 80 Msps and the recorder writes every sample twice, so the ring holds
0.2 ms. An 802.15.4 frame takes 0.35 ms (an ACK) to 4.26 ms (127 octets).

The receiver also has a 5 MHz mode, which divides all clocks after the ADC by four, the recorder's included:

| Recorder setting in 5 MHz mode | Ring | Bank |
|---|---|---|
| 5 Msps | 6.55 ms | 3.3 ms |
| 20 Msps | 1.64 ms | 0.82 ms |
| 20 Msps, every sample twice | 0.82 ms | 0.41 ms |

We started with 5 Msps because the longest frame fits into the ring. It received well at short range, but we had to give it
up for two reasons. The recorder gets to 5 Msps by dropping three samples of four without filtering, so noise and signals
from 5 and 10 MHz away fold onto the channel. In our recordings, averaging the four samples instead lowered the idle noise by
4.5 dB. The other reason is the ACK: a bank can only be read once the recorder has left it, and 3.3 ms is far too long to wait.

The current code uses the last row. Half of the ring is wasted on copies, but a bank is over after 0.41 ms. Long frames no longer
fit and are decoded while they are still coming in.

4 Msps would give exactly two samples per chip, and the divider accepts it. The recorder then overwrites 3–10 % of the
words with copies of later ones, so we stayed away from it.

### Capture bandwidth

The 5 MHz mode does not make the receiver 5 MHz wide. We put a test signal 5 and 10 MHz off the channel, and it came
through at full strength at all five points of the receive path where the recorder can be attached. So we record about
20 MHz of spectrum to get a 2 MHz signal.

This is the main reason why the sensitivity is poor. All Wi-Fi within those 20 MHz ends up in the samples and also drives the
AGC. A filter would have to run in software, and at 20 Msps a 240 MHz core has 12 cycles per sample.

### Tuning

Zigbee channels (2405, 2410 … 2480 MHz) lie between the Wi-Fi channels, and the vendor's firmware only tunes to the latter. It
computes the frequency as `5 * channel + 2407`. We change the 2407 in the RAM copy of the firmware, which gives 1 MHz steps
and keeps the firmware's own calibration.

## Reading the ring while it is written

The bank the recorder is writing to reads as a constant. At first we thought the whole ring was unreadable until the
recorder stops. It turned out that bits 8 and 9 of the control register `0x40342004` say which banks belong to the recorder,
and that they can be changed on the run. So the recorder gets the bank it is about to enter, and the CPU reads the
other one. Around the boundary the recorder owns both.

The write pointer is not readable during recording either. We compute it: the recorder and the free-running timer
`0x4032011C` share a clock, and one sample is three ticks. After a stop request the recorder goes on for another 32 µs.

## Finding a frame

The full sync search is too slow to run on everything, so a cheaper test has to start it.

The first version watched the AGC gain, which drops when a strong frame begins. It worked in the lab and failed at a trade fair.
With dozens of Wi-Fi networks around, the gain drops 60–100 times a second for other reasons, and a weak frame does not move
it at all.

Now we look for the preamble, which is one 16 µs symbol sent eight times. Each sample is multiplied by the conjugate of the
sample 16 µs before, and the products are summed over 64 µs. For a preamble the sum comes close to the signal energy,
whatever the level and the carrier offset. Noise and most other signals give about 0.15 of it. We trigger at 0.69, held for 16 µs.

The samples for this do not come from the ring, because the current bank is unreadable. Register `0x40342238` shows the
sample that is in the receive path right now. The loop adds four reads in a row, as a crude low-pass, every 2.67 µs.

On a hit the recorder keeps running; a restart would cost 32 µs of preamble. We compute where in the ring the preamble began and
start the demodulator there.

An unmodulated carrier passes the test too. Wi-Fi 6 symbols can also be 16 µs long and sometimes trigger it. A false hit
keeps the receiver busy for a bit under a millisecond.

## Demodulator

O-QPSK with half-sine pulses can be received as MSK: in every 0.5 µs chip the phase turns by 90° one way or the other. We take
two samples one chip apart, and the sign of the phase difference is the chip. That is one DSP instruction on packed I/Q, and
no carrier recovery is needed.

The sync search runs on every fourth sample. It looks for the last preamble symbol plus the start-of-frame byte, 95 chips, and
accepts up to 18 errors. After sync the frame is decoded from the full 20 Msps data, with four samples around each
chip boundary, and every 32 chips are matched to the nearest of the 16 symbols.

The decoder also follows the sender's clock by comparing its timing with one sample earlier and later. At 80 ppm the clocks drift
by more than half a chip over a long frame, and before we added this, such frames were lost.

The inner loops are Cortex-M4 assembly (`zbfast.S`). In the emulator the search went from 131 to 34 instructions per
sample. At 5 Msps the core has 32 cycles per sample at its usual 160 MHz and 48 at 240 MHz, so we run it at 240 MHz during
reception. That takes one bit, which selects a 480 MHz source instead of 320 MHz in front of a divider by two.

## ACK

An ACK is due 192 µs after the end of the frame, and the sender stops waiting after 864 µs. USB and the host take
milliseconds, so the chip has to answer by itself.

![Timing of a received frame and its ACK](ack-timing.svg)

The first bank is decoded while the frame is still coming in. The length byte tells us when the frame will end, and at that
moment we stop the recorder. This makes the rest of the ring readable immediately; otherwise we could wait up to 0.41 ms for
the bank to finish. Then the tail is decoded, the checksum and the address are checked and the ACK is sent.

It starts at 232 µs. At exactly 192 µs a Silicon Labs EFR32 missed about one ACK in ten. We did not find out why, and 40 µs more
fixed it.

The ACK to a Data Request also tells a sleepy device whether a message is waiting. The chip keeps a table of 16 short
addresses for this, filled by the host. If the host does not use the table, the answer is always yes, and the device
stays awake for nothing.

## Transmitter

Seen as MSK, a chip is a tone 500 kHz above or below the carrier for 0.5 µs. The tone generator has a frequency word in
`0x4034206C` and keeps its phase when the word changes. We rewrite the word once per chip, two million times a second.

The loop in `tx.S` is timed by counting cycles: 80 per chip, the same for any data. Interrupts are off for the whole frame, up to
4.3 ms. USB traffic still slows the loop down. It made a frame about 1 % longer, and the receiver lost half of them, so the
daemon sends nothing to the chip while it transmits.

For transmission the core goes back to 160 MHz. At 240 MHz a test receiver got only 50–75 % of the frames, at 160 MHz all of
them. We do not know the reason.

The vendor's test command needs 600 ms to switch the transmitter on, nearly all of it delays. We write the three registers
directly, and the first chip can follow at once.

The transmitter ignores its gain index until a separate manual-gain bit is set, and the tone generator has an amplitude field
of its own. We had both wrong at first and were about 19 dB too quiet. We have not measured the absolute power.

Frames from the host go out with CSMA-CA. The channel counts as busy when the AGC gain is clearly below its idle level.
Without an ACK the chip repeats the frame.

## Talking to the host

The vendor's RF test firmware stays in charge of USB and of setting up the radio. Our code is hooked into one of its debug
commands, and the whole MAC loop runs inside that command. The firmware cannot execute anything else in the meantime but
still queues what arrives. The loop watches the queue and returns when the host has sent something.

Until the host had fetched a frame and started the loop again, 1.5–5 ms passed, and the chip was deaf. The daemon now
always keeps the next start command in the queue. The gap is about 0.05 ms, and the recorder runs through it.

`rcpd.py` on the host translates between this and Spinel over TCP.

## Memory map

Nothing is written to flash or fuses; after a power cycle the stick is a Wi-Fi stick again. The addresses are only valid for
one build of the vendor's firmware, so the loader checks its SHA-256.

| RAM | Use |
|---|---|
| `0x100000–0x11FFFF` | I/Q ring |
| `0x120000–0x1654C5` | vendor RF test firmware |
| `0x19A000–0x19DFFF` | MAC state and event log |
| `0x1DA000–0x1DEFFF` | our code, its control block and the output buffer |

## Emulator

`tests/emu_rcp.py` runs the built firmware on an emulated Cortex-M4 with models of the recorder, the timer, the AGC and the host.
It feeds in synthetic frames and reports lost frames and ACK timing.
