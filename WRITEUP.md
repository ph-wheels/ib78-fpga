# Reverse engineering the Sencore IB78 and replacing it with an FPGA

This write-up describes how the Sencore IB78 interface board was analysed,
from the firmware and the board wiring to logic-analyzer captures, and how
it was replaced by an iCE40 FPGA on an Alhambra II board.

The IB78 sits between a Sencore instrument and a computer's serial port.
On the computer side it has an 8250-type UART. On the instrument side it
is an Intel 8243 I/O expander on the instrument's MCS-48 bus. In between,
an 8051-family microcontroller runs the firmware.

## 1. The starting point: the 8243

The 8243 is a 4-bit I/O expander for the MCS-48 family. The processor
drives four lines (P20–P23) and a strobe (PROG); the 8243 provides four
4-bit ports, P4–P7.

| Phase | P20–P23 | Meaning |
|---|---|---|
| PROG falls | command nibble | P21:P20 = port (P4..P7), P23:P22 = operation |
| PROG low | data | READ: the 8243 drives the port value; WRITE/OR/AND: the processor drives data |
| PROG rises | – | WRITE/OR/AND: data is written to (or ORed/ANDed into) the port |

| P23:P22 | Operation |
|---|---|
| 00 | READ |
| 01 | WRITE |
| 10 | OR |
| 11 | AND |

A first Verilog model of the 8243 (clocked directly on PROG, like the real
chip) and a testbench came out of this step; see `tools/8243_model`.

## 2. A protocol decoder for the logic analyzer

To watch the bus, a protocol decoder was written for DSView (DreamSourceLab
DSLogic analyzers), which uses its own version of the sigrok decoder
library. It decodes every PROG cycle into READ/WRITE/OR/AND, port and data,
and tracks the port values for OR and AND. See `tools/dsview_decoder`.

DSView differs from standard sigrok in one way that matters. It reuses a
single tuple object for the pin values returned by `self.wait()`, and
updating it fails if the decoder still holds a reference. The first version
of the decoder therefore stopped with:

    SystemError: <method 'wait' ...> returned a result with an error set

Copying the values out immediately (`pins = list(self.wait(...))`) fixed it.

## 3. The firmware

The ROM dump was disassembled, and the disassembly read routine by routine.

### Compiled, not hand-written

The code shows the marks of an unoptimising compiler: every variable stored
and immediately loaded again, R0 and DPTR reloaded before every access, tests
that can never be true, and an unreachable `RET` after a jump. Multi-way
branches are jump tables of `LJMP`s. A small delay routine and the reset code
are the only parts that look hand-written.

Several details point to Intel's PL/M-51 rather than C:

- Loops include their end value and guard against the counter wrapping past
  255. That is how PL/M compiles `DO I = 0 TO n`; C loops are usually
  written `i < n`.
- There is no C startup code (clearing RAM, copying initial values).
- The interrupt entry saves registers, selects register bank 0 and calls a
  separate body routine.
- The routines come first in the ROM and the main program last, which is the
  order of a PL/M module.

The firmware was reconstructed as readable PL/M-51 source for study. That
reconstruction is derived from Sencore's code and is not published here.

### Memory map

| Address | Read | Write |
|---|---|---|
| 7FEFh | format DIP switches | – |
| 7FF7h | baud and test switches | output latch |
| 7FF8h–7FFEh | 8250/16450 UART, 1.8432 MHz clock | |

The UART registers follow the standard layout: data/divisor at 7FF8h, line
control at 7FFBh, modem control at 7FFCh, line status at 7FFDh and modem
status at 7FFEh. The baud divisors written by the firmware (0180h for 300
baud down to 06h for 19200) confirm the 1.8432 MHz clock.

### What the firmware does

- **Serial to instrument:** characters from the computer are collected in a
  30-byte line buffer by the UART interrupt. A line ends with CR or LF (an LF
  is added after a CR). Backspace edits the line; a leading space is
  ignored, and empty or one-character lines are dropped. While the line is passed
  to the instrument, the computer is held off with XOFF/XON or by dropping
  DTR/RTS.
- **Instrument to serial:** after the computer has sent something (or after
  a DC2 character, until an SI), the board accepts a line from the
  instrument and sends it to the computer.
- **Switches:** data bits, stop bits, parity, echo and handshake mode on one
  bank; baud rate (300–19200) and a test switch on the other.
- **Test mode:** at power-up it prints its settings in every format; at run
  time it repeats a "SENCORE MODEL IB78" banner.
- **Quirks:** a status test that can never be true, a "+++" check that
  compares the same character twice, and one variable shared by the
  interrupt and the main program.

The firmware never drives P20–P23 or PROG. So the 8051 is not the processor
that talks to the 8243.

## 4. Tracing the board

An ohmmeter answered where the 8243 fits. Its control side (P20–P23, PROG)
goes to the instrument; its four ports are wired to the 8051:

| 8243 port | Connected to | Direction |
|---|---|---|
| P4 | 8051 P1.0–P1.3 | data byte, low nibble |
| P5 | 8051 P1.4–P1.7 | data byte, high nibble |
| P6.0, P6.2, P6.3 | output latch (A3 + /WR) | IB78 → instrument handshake |
| P7.0–P7.2 | 8051 P3.3–P3.5 | instrument → IB78 handshake |

CS# of the 8243 is tied to ground.

The address decoding uses A3 and A4 (active low): A4 + /RD reads the format
switches, A3 + /RD the baud and test switches, A3 + /WR writes the latch.
Tracing each switch to the data bus confirmed the bit assignments read from
the firmware exactly.

So the 8243 is the instrument's one-byte mailbox into the IB78.

## 5. Logic-analyzer captures

The analyzer recorded PROG, P20–P23, A3, A4, /RD and /WR.

### Probe order

Decoded as labelled, the first captures made no sense: 255 writes in a row
to P4, and AND operations on P6, which the latch drives. With P20–P23
reversed, everything fit the firmware. The probes had been placed in pin
order on the 8243 (pins 8–11 are P23–P20).

### Bus timing (10 MHz sampling)

| Quantity | Measured |
|---|---|
| PROG low | 1.7 µs |
| shortest time between cycles | 5 µs |
| command valid before PROG falls | ≥ 0.3 µs |
| command held after PROG falls | 0.2–0.3 µs |
| write data valid before PROG rises | ≥ 0.9 µs |
| write data held after PROG rises | ≥ 0.2 µs |
| 8243 starts driving a READ result | ~0.6 µs after PROG falls |

At 2 MHz sampling the command nibble (about 0.6 µs on the bus) is sometimes
missed. Taking whichever sample next to the falling edge differs from the
value before it recovered 99.2% of commands, checked against the 10 MHz
capture.

The 8051 side matched the firmware too: every 83 µs the main loop reads the
UART interrupt register, writes the latch, reads the format switches once
and the baud/test switches three times.

### The instrument's side of the protocol

Idle, about every 84 ms the instrument:

1. reads P6 (idle value 1101: all latch bits high, P6.1 unconnected),
2. reads P4 and P5,
3. pulls P7.0 low ("ready to receive"),
4. polls P6 255 times, every 17.5 µs (about 4.4 ms), for a byte,
5. releases P7.0.

Sending `test` and then `ALM` from the computer showed both directions:

| Pin | Meaning |
|---|---|
| P6.0 | IB78 strobe: byte for the instrument on P4/P5 |
| P6.2 | IB78 ready to accept a line (low) |
| P6.3 | IB78 acknowledge of a byte from the instrument |
| P7.0 | instrument ready to accept a line (low) |
| P7.1 | instrument acknowledge of a byte from the IB78 |
| P7.2 | instrument strobe: byte for the IB78 on P4/P5 |

**IB78 → instrument:** the IB78 puts the byte on P4/P5 and pulls P6.0 low.
The instrument reads P5 (high nibble) and P4 (low nibble) and pulls P7.1
low. The IB78 releases P6.0, then the instrument releases P7.1. About
2.75 ms per byte, almost all of it the IB78's software delays.

**Instrument → IB78:** only while P6.2 is low. The instrument writes P4 and
P5 and pulls P7.2 low. The IB78 reads the byte and pulls P6.3 low. The
instrument releases P7.2, then the IB78 releases P6.3. About 0.11 ms per
byte.

The captures showed `test` CR LF answered by `ERR 06` and `ALM` CR LF by
`NFC  0000.`, each padded with spaces and ended with CR LF.

## 6. The FPGA replacement

### Approach

Two options were considered: run the original firmware on a soft 8051 core
with a UART core around it, or implement the behaviour directly in Verilog.
With USB as the only host connection (no RS-232, no DSR, no switches), the
direct approach is simpler. The instrument only ever sees an 8243, so the
8051, its ports and the latch become internal signals.

| Block | Function |
|---|---|
| `i8243_slave` | samples PROG and P20–P23 at 48 MHz; four internal ports |
| `inst_side` | the IB78 handshakes above, both directions |
| `host_rx` | characters from the computer into command lines |
| `ib78_core` | 512-byte buffers, XON/XOFF and CTS flow control, serial output |
| `ib78_top` | Alhambra II: PLL 12 → 48 MHz, pins, LEDs |

### Design decisions from the measurements

- **48 MHz sampling.** The command is held only 0.2 µs after PROG falls,
  just over two cycles of the board's 12 MHz clock. The iCE40's PLL runs the
  logic at 48 MHz. PROG and P20–P23 pass through identical synchronizers, so
  values stay aligned.
- **Drive delay.** On a READ the instrument keeps driving the command for
  0.3 µs after PROG falls. The FPGA waits 0.5 µs before driving, as the real
  8243 does, and releases the bus the instant PROG rises.
- **Flow control.** The instrument opens its receive window only every
  ~84 ms and takes ~145 ms to answer. The FPGA sends XOFF when 256 bytes
  are waiting and XON at 64, and drives CTS the same way.
- **One reply per command.** The IB78 accepted instrument output only after
  the computer had sent something. With buffering, several commands can be
  queued, so each line sent to the instrument now allows one reply line back.
  DC2/SI still switch continuous listening on and off.

### Verification

- **Real waveform:** 200 ms of the 10 MHz capture (789 bus cycles) replayed
  into the 8243 logic; every cycle decodes the same as the capture analysis.
- **Whole system:** an instrument model with the measured timing and
  handshakes, and a computer model at 115200 baud that obeys XON/XOFF and,
  like a USB serial chip, may still send 16 characters after an XOFF. Tests:
  ALM → NFC; line editing; 30 commands sent while the instrument is busy
  (one XOFF, one XON, buffer peak 274 of 512 bytes, everything intact); an
  XOFF from the computer pausing the output.
- Simulation found two bugs before hardware: the serial output lost every
  second character, and the FPGA would have driven P20–P23 while the
  instrument was still driving its command.

Synthesis: 1055 of 7680 logic cells, 2 block RAMs, timing met at 48 MHz
(about 78 MHz possible).

### Result

Built with Apio and loaded onto the Alhambra II, it worked on the first
attempt with the instrument. Bytes go to the instrument in about 0.1 ms
instead of 2.75 ms.

## 7. Talking to the LC102 from a PC

A Python program (`app/`) runs the LC102's capacitor tests through the new
interface. Getting it reliable showed how the instrument behaves on the
serial side:

- **It repeats its last line.** After a command, the LC102 keeps sending its
  current status (`NFC  0000.`, `CPO  0000.`) or latest reading
  (`CAP00090.6E-06G`) for as long as it is allowed to send.
- **This is why the IB78 rationed replies.** The original board accepted
  instrument output only after the computer had sent something. The FPGA
  copies that by allowing one reply line per line sent, but then the
  repeats use up the allowance and genuine replies arrive one command late.
  The program therefore switches the FPGA's "always listen" mode on (DC2)
  during a test sequence and off (SI) afterwards, so the stream stops.
- **Old lines must be dropped before each command.** Copies of the previous
  status pile up; only a line arriving after the command can count as its
  reply.
- **Settings are answered in groups.** NFC arrives in bursts about every
  2–3 seconds rather than once per setting, so the program matches test
  results by name and treats an ERR that arrives late as an answer to the
  previous command.
- **Timing.** Settings need about 2 s, a capacitance measurement about 1 s,
  leakage current about 4 s, leakage resistance about 12 s, dielectric
  absorption about 6 s and ESR about 2 s. After the leakage-resistance and
  dielectric-absorption tests the LC102 needs about 5 s before it accepts
  the next setting. A full run of all five tests takes about a minute.
- **Result format.** The value follows the test name directly, with a
  G or B flag at the end (probably good/bad). A value of 8888 with no flag,
  seen for leakage resistance, probably means out of range.

Replacing fixed 1.5 s pauses with waiting for these replies, and reading
the port in a background thread, made a full run take about a minute
instead of a frozen window for 45 seconds plus measuring time, with results
shown as they arrive.

## 8. Open points

- **Level translation.** The Alhambra II header is 5V tolerant through
  200 Ω series resistors, which is fine for testing. A permanent build
  should add a translator, for example a 74CBTD3384 bus switch for P20–P23
  and a 74LVC buffer for PROG.
- **Other boards.** Most FPGA development boards do not connect a USB serial
  channel to FPGA pins; the Alhambra II does, including RTS and CTS.
