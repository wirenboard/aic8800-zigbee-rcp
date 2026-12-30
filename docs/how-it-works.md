# How it works

The AIC8800D80 is a Wi-Fi 6 / Bluetooth chip. It has no 802.15.4 modem. This project builds one in software from two
debug features of its Wi-Fi radio and runs it on the chip's own Cortex-M4.

## Receive

The Wi-Fi receive path can record raw I/Q samples into a RAM ring (128 KB at `0x100000`, 12 + 12 bits per sample).

- **Continuous capture.** The ring is two banks, and the CPU can read the bank the recorder does not own. The ownership is
  swapped at every bank boundary, so nothing is lost between captures.
- **Preamble detector.** The register `0x40342238` returns the sample that is on the receive path right now. A loop
  correlates it with the one 16 µs earlier: an 802.15.4 preamble is one 16 µs symbol repeated eight times, so the
  ratio is close to 1 at any level and carrier offset. Noise, Wi-Fi and BLE give about 0.15.
- **Demodulator.** O-QPSK with half-sine pulses is MSK: every chip turns the phase by a quarter turn, forwards or back.
  The decoder searches for the start-of-frame pattern, follows the transmitter's clock and picks the closest of 16 symbols.
  The inner loops are hand-written Cortex-M4 DSP assembly (`zbfast.S`), and the core runs at 240 MHz while it listens.

## Transmit

The transmitter's test-tone generator has a frequency word (`0x4034206C`). An MSK chip is a tone 500 kHz above or below the
carrier for 500 ns, so the CPU rewrites that word once per chip in a loop with a constant cycle count (`tx.S`). The core
drops to 160 MHz for this. The host keeps quiet on USB meanwhile: bus traffic stretches the loop.

## MAC

`rcp.c` does everything that has a deadline:

- address filter and FCS check;
- acknowledgements, sent 232 µs after the end of the frame (the standard asks for 192 µs; a real receiver missed some at
  exactly 192);
- frame pending in the ACK to a Data Request, from a table of 16 short addresses;
- CSMA-CA, retries and the wait for an ACK.

The daemon `rcpd.py` speaks Spinel, the protocol of OpenThread radio co-processors, over TCP.

## Where the code lives

Nothing is written to flash or fuses. The vendor's RF test firmware is loaded into RAM, and the stub is placed next to it
and hooked in front of one debug command handler. The addresses are valid for one build of that firmware only, so the loader
checks its SHA-256. A power cycle brings the stick back as it was.

| RAM | Use |
|---|---|
| `0x100000–0x11FFFF` | I/Q ring |
| `0x120000–0x1654C5` | vendor RF test firmware |
| `0x19A000–0x19DFFF` | MAC state and event log |
| `0x1DA000–0x1DEFFF` | the stub, its control block and the output buffer |

## Emulator

`tests/emu_rcp.py` runs the built stub on an emulated Cortex-M4 with a model of the recorder, the timer, the AGC and the
host, and feeds it synthetic frames. It reports lost frames and the ACK timing.
