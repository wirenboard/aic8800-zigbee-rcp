# How it works

The Wi-Fi modem in the AIC8800D80 is fixed hardware and won't demodulate 802.15.4. Luckily the radio has two debug
features we can use instead: a recorder that writes I/Q samples to RAM and a test-tone generator with a frequency register. The
rest is code on the Cortex-M4 that normally runs the Wi-Fi firmware.

In short: the recorder writes the receiver's output into a ring in RAM at 20 Msps. A cheap test on live samples waits for
an 802.15.4 preamble. When it fires, the demodulator reads the frame out of the ring while the rest of it is still on the
air, and the ACK is sent by rewriting the tone generator's frequency once per chip. Almost every step of this needed a
workaround, and the sections below go through them in that order.

The numbers come from a real stick unless we say otherwise. The plots are drawn from recordings made with the recorder
itself; a second 802.15.4 radio, a Silicon Labs EFR32, was the test sender.

## The I/Q recorder

The recorder copies the output of the receive path to RAM without the CPU. A sample is one 32-bit word: 12 bits of I, 12 bits
of Q and the current AGC gain index in the low 4 bits.

It writes into a ring of 128 KB at `0x100000`. The size comes from the hardware: the write index counts 32768 words and
wraps. We found no register for the base address or the length. The ring consists of two 64 KB halves, which we call
banks. They become important below, because the CPU can only read a bank that the recorder is not using.

### Capture rate

In normal 20 MHz Wi-Fi operation the receiver produces 80 Msps and the recorder writes every sample twice, so the ring holds
0.2 ms. An 802.15.4 frame takes 0.35 ms (an ACK) to 4.26 ms (127 octets), so that is not enough to hold even the shortest one.

The receiver also has a 5 MHz mode, which divides all clocks after the ADC by four, the recorder's included. The receive
path then produces 20 Msps, and the recorder can keep all of them or every fourth:

| Recorder setting in 5 MHz mode | Ring | Bank |
|---|---|---|
| 5 Msps | 6.55 ms | 3.3 ms |
| 20 Msps | 1.64 ms | 0.82 ms |
| 20 Msps, every sample twice | 0.82 ms | 0.41 ms |

We started with 5 Msps because the longest frame fits into the ring. It received well at short range, but we had to give it
up for two reasons. The recorder gets to 5 Msps by dropping three samples of four without filtering, so noise and signals
from 5 and 10 MHz away fold onto the channel (the next section has a picture of this). In our recordings, averaging the
four samples instead lowered the idle noise by 4.5 dB. The other reason is the ACK: a bank can only be read once the
recorder has left it, and 3.3 ms is far too long to wait.

The current code uses the last row. Writing every sample twice looks like a waste of half the ring, and it is, but here a
small ring is what we want: a bank is over after 0.41 ms, so the CPU is never further behind the air than that. Long frames
no longer fit and are decoded while they are still coming in.

4 Msps would give exactly two samples per chip, and the divider accepts it. The recorder then overwrites 3–10 % of the
words with copies of later ones, so no.

### Capture bandwidth

We expected the 5 MHz mode to make the receiver 5 MHz wide. It doesn't: only the clocks get slower. To check, we let the
test sender transmit a continuous 802.15.4 signal on the channel the stick was tuned to, then 5 MHz above it, then 10 MHz
above it, and recorded each case.

![Spectra of the three recordings. At 20 Msps the test signal shows at its own place, on the channel, 5 MHz above and 10 MHz above, at about the same level. At 5 Msps all three lie on the channel. With the mean of four samples the two neighbours are 12 and 17 dB below the signal on the channel.](capture-bandwidth.svg)

Top: the 20 Msps recordings. The neighbours are recorded as strong as the signal on the channel; the one 10 MHz away sits
on the edge of the recorded band and shows at both ends. The narrow lines stay where they are when the sender moves, so
they are not part of its signal. Bottom left: the same three cases with the recorder set to 5 Msps. Every fourth sample
of a 20 MHz wide signal is a 5 MHz wide mess, and all three signals now lie on the channel. Bottom right is computed from
the top recordings: the mean of four samples, which has its zeros at 5 and 10 MHz, leaves the neighbours 12 and 17 dB
below the signal on the channel. The levels are relative, 0 dB is the signal on the channel, and the AGC was running: the
gain index was 5, 5 and 7 for the three cases.

We got the same result at all five points of the receive path where the recorder can be attached, so there is no channel
filter anywhere before them, analogue or digital. We record about 20 MHz of spectrum to get a 2 MHz signal, where a real
802.15.4 receiver would have filtered to the channel first.

This is the main reason why the sensitivity is poor, and it costs twice. All Wi-Fi within those 20 MHz ends up in the
samples: with nobody transmitting, only 5–6 % of the noise power in a 20 Msps recording lies within 1.25 MHz of the
channel centre. And the AGC, which sits in the same wide path, turns the gain down for a neighbour just as it does for our signal. In the test
above the gain index went from 13–15 to 5–7 in all three cases.

A filter has to run in software, and at 20 Msps a 240 MHz core has 12 cycles per sample. The sync search still takes every
fourth sample, like the bottom left plot. The mean of four is in the code but too slow on the chip so far, see
[TODO](todo.md#channel-filter).

### Tuning

Zigbee channels (2405, 2410 … 2480 MHz) lie between the Wi-Fi channels, and the vendor's firmware only tunes to the latter. It
computes the frequency as `5 * channel + 2407`. We change the 2407 in the RAM copy of the firmware, which gives 1 MHz steps
and keeps the firmware's own calibration.

## Reading the ring while it is written

The bank the recorder is writing to reads as a constant. At first we thought the whole ring was unreadable until the
recorder stops, which would have made this project a sniffer at best. It turned out that bits 8 and 9 of the control
register `0x40342004` say which banks belong to the recorder, and that they can be changed on the run. A bank that is not
the recorder's reads normally. The recorder writes nothing into it, though, so it has to be handed over before the recorder
gets there.

![Sketch of the ring ownership over time. The recorder alternates between the two banks every 0.41 ms. Each bank's bit is set from 40 µs before the recorder enters the bank until 40 µs after it has left it. The CPU reads a bank while its bit is clear.](ring-banks.svg)

So the recorder gets the bank it is about to enter, and the CPU reads the other one. For 40 µs on either side of the
boundary the recorder owns both. We filled the ring with a marker and switched ownership up to a hundred times; no marker
survived, so nothing is lost at the switch.

The write pointer can't be read during recording either, so we compute it: the recorder and the free-running timer
`0x4032011C` share a clock, and one sample is three ticks. The pointer is 643 samples ahead of what the timer says, which
looks like the length of the recorder's pipeline: after a stop request the recorder goes on for exactly that long, 32 µs.

## Finding a frame

The full sync search is too slow to run on everything, so a cheaper test has to start it.

The first version watched the AGC gain, which drops when a strong frame begins. It worked in the lab and failed at a trade fair.
With dozens of Wi-Fi networks around, the gain drops 60–100 times a second for other reasons, and a weak frame does not move
it at all.

Now we look for the preamble, which is one 16 µs symbol sent eight times. Each sample is multiplied by the conjugate of the
sample 16 µs before, and the products are summed over 64 µs. In a preamble every product has the same phase, so the sum
comes close to the signal energy, whatever the level and the carrier offset. Noise and most other signals give about
0.15 of it. We trigger at 0.69, held for 16 µs.

The samples for this do not come from the ring, because the current bank is unreadable. Register `0x40342238` shows the
sample that is in the receive path right now. The loop adds four reads in a row, as a crude low-pass, every 2.67 µs. That
is six samples per symbol, and 24 products in the window.

![A recorded frame of 23 octets: the amplitude, the AGC gain index and the preamble test over 1.64 ms. The gain index drops from 13 to 9 when the frame starts. The test rises above the threshold of 0.69 during the preamble and once more in the payload.](frame-detector.svg)

One ring with a strong frame in it, recorded in a busy band. The amplitude and the gain index are as recorded. The
amplitude is what is left after the AGC, which is why the frame looks no bigger than what is around it: the gain is four
steps lower while it lasts. The bottom trace is the test, computed afterwards from this recording with the arithmetic of
the firmware; the chip itself works on live samples that we can't record at the same time. The test crosses the threshold
during the preamble. It also gets close to 1 once more inside the frame, where the payload happens to repeat one symbol
four times. That does no harm, because by then the demodulator has the frame and nobody is asking the detector.

On a hit the recorder keeps running; a restart would cost 32 µs of preamble. We compute where in the ring the preamble began and
start the demodulator there.

An unmodulated carrier passes the test too, since it repeats with any period. Wi-Fi 6 symbols can also be 16 µs long and
sometimes trigger it. A false hit keeps the receiver busy for a bit under a millisecond. In a crowded hall we counted
50–100 of them a second.

## Demodulator

802.15.4 calls its modulation O-QPSK with half-sine pulses. The same signal can be read as MSK, which is much easier to
handle here: in every 0.5 µs chip the phase turns by 90° one way or the other, and nothing else happens.

![One preamble symbol from a recorded frame. I and Q are half-sine shaped. The phase goes up or down by about 90 degrees in each of the 32 chips, and the direction of each step is shown as a row of plus and minus signs.](chips.svg)

One symbol of the preamble from the frame above, 16 µs or 32 chips, ten samples per chip. The carrier offset between the
two radios, 18.5 kHz here, is taken out for the plot. The steps are not exactly 90°, and they don't have to be. The bottom
row is all the receiver needs to get out of this, and all the transmitter has to put in.

We take two samples one chip apart, and the sign of the phase difference is the chip. That is one DSP instruction on packed
I/Q. No carrier recovery is needed: an offset of 18.5 kHz adds 3° to every step, and a step of 87° or 93° has the same
sign.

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

It starts at 232 µs. At exactly 192 µs a Silicon Labs EFR32 missed about one ACK in ten. We never found out why, but 40 µs more
fixed it.

The ACK to a Data Request also tells a sleepy device whether a message is waiting. The chip keeps a table of 16 short
addresses for this, filled by the host. If the host does not use the table, the answer is always yes, and the device
stays awake for nothing.

## Transmitter

Seen as MSK, a chip is a tone 500 kHz above or below the carrier for 0.5 µs: a quarter of a turn in half a microsecond.
That is the plus and minus row of the picture above. The tone generator has a frequency word in `0x4034206C` and keeps its
phase when the word changes, which we checked by recording its output with the recorder. We rewrite the word once per chip,
two million times a second.

In the 5 MHz mode the tone generator's clock is four times slower as well, so the word for 500 kHz is four times the one
for the 20 MHz mode. With the smaller word our own receiver decoded the frames and the EFR32 didn't get a single one.

The loop in `tx.S` is timed by counting cycles: 80 per chip, the same for any data. Interrupts are off for the whole frame, up to
4.3 ms. USB traffic still slows the loop down. It made a frame about 1 % longer, and the receiver lost half of them, so the
daemon sends nothing to the chip while it transmits.

For transmission the core goes back to 160 MHz. At 240 MHz a test receiver got only 50–75 % of the frames, at 160 MHz all of
them. No idea why.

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

The experimental layouts put the code at `0x165800–0x16FFFF` instead. In the soft one the spare core keeps its copy of the
samples and its stack at `0x1DA000`.

## Emulator

`tests/emu_rcp.py` runs the built firmware on an emulated Cortex-M4 with models of the recorder, the timer, the AGC and the host.
It feeds in synthetic frames and reports lost frames and ACK timing.
