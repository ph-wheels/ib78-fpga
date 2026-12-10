# IB78 replacement on the Alhambra II (iCE40HX4K)

Replaces the Sencore IB78 interface with an FPGA that talks to the
instrument through the 8243 bus (P20–P23, PROG) and to the PC through the
Alhambra II's USB serial port. Seen from the instrument it is an 8243 with
the IB78's handshake behind it.

## Wiring

| Alhambra II header pin | FPGA pin | Signal | 8243 socket pin |
|---|---|---|---|
| D0 | 2 | PROG | 7 |
| D1 | 1 | P20 | 11 |
| D2 | 4 | P21 | 10 |
| D3 | 3 | P22 | 9 |
| D4 | 8 | P23 | 8 |
| D5 | 7 | P2_DIR: direction output for the 74LVC245 version; otherwise leave unconnected | – |
| GND | | GND | 12 |

Four more header pins are diagnostic outputs for a logic analyzer:

| Header pin | FPGA pin | Signal | Decode as |
|---|---|---|---|
| D6 | 10 | MON_RX: copy of the serial line PC → FPGA | UART 115200 8N1 |
| D7 | 9 | MON_TX: copy of the serial line FPGA → PC | UART 115200 8N1 |
| D8 | 20 | MON_TO_INST: each byte sent to the instrument | UART 230400 8N1 |
| D9 | 19 | MON_FROM_INST: each byte received from the instrument | UART 230400 8N1 |

All four are 3.3V outputs; set the analyzer's threshold for 3.3V logic.
D8 and D9 run at 230400 baud so they always keep up with the instrument
bus; sampling at 2 MHz or faster is enough to decode them.

Do **not** connect the 8243 socket's VCC (pin 24) to the FPGA board.

A simple way to connect: take the 8243 out of its socket on the IB78 and
wire the socket's pins 7–12 to the Alhambra II header. Everything else on
the IB78 then has no connection to the instrument.

**Level translation for a permanent build.** Two versions, both powered
from the Alhambra II's 3.3 V (the instrument connector has no 5 V):

1. `ib78_level_shifter.svg`: one SN74CB3T3384 bus switch between the
   instrument bus and header pins D0–D4. No direction control; D5 stays
   unconnected. The 8-switch SN74CB3T3245 works the same way.

   ![Bus switch version](ib78_level_shifter.svg)

2. `ib78_lvc245.svg`: a 74LVC245A for P20–P23 and a 74LVC1G125 for PROG,
   for when the bus switches are hard to get. D5 (P2_DIR) sets the 245's
   direction: high exactly while the FPGA drives P20–P23.

   ![74LVC245 version](ib78_lvc245.svg)

The FPGA's CS# input is gone: CS# is tied to GND at the 8243, and D5 is
now the P2_DIR output.

**Voltage levels.** The Alhambra II header pins are 5V tolerant through
200 Ω series resistors; the iCE40 itself is rated to 3.6 V on its pins.
That is fine for testing. For a permanent build put a level translator
between the instrument and the FPGA (for example a 74CBTD3384 bus switch,
or a 74LVC245 whose direction is set by the FPGA).

## PC side

Terminal settings: **115200 baud, 8N1**, flow control **XON/XOFF**
(RTS/CTS also works: the FPGA drives CTS). Turn on local echo in the
terminal (the FPGA does not echo, see `ECHO` below).

- Type a command and press Enter; CR, LF or CR LF all end a line.
- The instrument receives the line followed by CR LF.
- Backspace and Delete edit the line before it is sent; leading spaces
  and empty lines are ignored; lines are limited to 120 characters.
- Each line sent allows one reply line back from the instrument.
  Ctrl-R (DC2) lets the instrument send at any time; Ctrl-O (SI) turns
  that off again. These two characters are not passed to the instrument.

## LEDs

| LED | Meaning |
|---|---|
| 0 | byte sent to the instrument |
| 1 | byte received from the instrument |
| 2 | PC held off (XOFF sent, CTS high) |
| 3 | ready for output from the instrument |
| 7 | heartbeat (FPGA running) |

## Building

The folder `rtl/` is an Apio project (Apio is the build tool that
IceStudio uses). IceStudio keeps its own copy of Apio internally, so to
use the `apio` command in a terminal, install Apio separately first:

    cd rtl
    apio build
    apio upload

Or with the open-source tools directly:

    yosys -p "read_verilog rtl/*.v; synth_ice40 -top ib78_top -json ib78.json"
    nextpnr-ice40 --hx4k --package tq144 --json ib78.json \
                  --pcf rtl/ib78_alhambra2.pcf --asc ib78.asc --freq 48
    icepack ib78.asc ib78.bin
    iceprog ib78.bin

A ready-made bitstream is in `build/ib78.bin`.

Result: 1317 of 7680 logic cells (17 %), 4 block RAMs, timing met with
the clock at 48 MHz (about 86 MHz possible).

## Settings (parameters of `ib78_top`)

| Parameter | Default | Meaning |
|---|---|---|
| `BAUD` | 115200 | serial speed |
| `ECHO` | 0 | 1 = the FPGA echoes what you type |
| `ALWAYS_LISTEN` | 0 | 1 = accept instrument output at any time |
| `USE_RTS` | 0 | 1 = stop sending to the PC when it raises RTS |

## Files

| File | Contents |
|---|---|
| `rtl/i8243_slave.v` | 8243 bus logic, 48 MHz sampling of PROG and P20–P23 |
| `rtl/inst_side.v` | the IB78 handshake with the instrument, both directions |
| `rtl/host_rx.v` | characters from the PC to command lines |
| `rtl/ib78_core.v` | buffers, flow control, serial output |
| `rtl/uart.v`, `rtl/fifo.v` | 8N1 UART, FIFOs |
| `rtl/mon_tx.v` | diagnostic serial outputs for the instrument traffic |
| `rtl/ib78_top.v` | Alhambra II top level: PLL 12→48 MHz, pins, LEDs |
| `rtl/ib78_alhambra2.pcf` | pin assignments |
| `sim/tb_replay.v` | feeds the real logic-analyzer waveform into the 8243 logic |
| `sim/tb_system.v` | whole design against an instrument model and a PC model |

## How it was checked

- **Real bus waveform:** 200 ms of the 10 MHz capture (789 bus cycles)
  replayed into the 8243 logic; every cycle decodes the same as the
  analysis of the capture.
- **Whole system:** an instrument model with the measured bus timing and
  handshakes, and a PC model at 115200 baud that obeys XON/XOFF (and,
  like a USB serial chip, may still send 16 characters after an XOFF):
  - `ALM` CR LF → instrument gets `ALM` CR LF, PC gets the `NFC` line
  - leading spaces and backspace handled
  - 30 lines sent back to back while the instrument is busy for 40 ms:
    one XOFF, one XON, buffer peak 274 of 512 bytes, all lines and
    replies intact
  - an XOFF from the PC pauses the reply
  - the diagnostic outputs D8 and D9 carry exactly the bytes the
    instrument received and sent
  - no bus contention: the FPGA only drives P20–P23 from 0.5 µs after
    PROG falls until PROG rises, as the real 8243 does

## Differences from the original IB78

- Fixed 115200 8N1 over USB; no DIP switches, banner, self-test, RS-232
  or DSR.
- About 0.1 ms per byte to the instrument instead of 2.75 ms (the IB78's
  own delays are gone; the instrument's handshake still sets the pace).
- Buffers of 512 bytes instead of 30, so several commands can be queued;
  each still gets its reply.
- One-character lines are sent (the IB78 dropped lines shorter than two
  characters); NUL and bytes above 7Fh are ignored instead of discarding
  the line.
- The instrument's 0FEh status request is passed to the PC as a
  character; the IB78 answered it itself.
