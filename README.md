# IB78 FPGA replacement

An FPGA replacement for the Sencore IB78 interface board, which connects a
Sencore instrument (used here with an LC102) to a computer. It runs on an Alhambra II board
(Lattice iCE40HX4K) and connects to the computer over USB.

Seen from the instrument, the FPGA behaves like the IB78: an Intel 8243
I/O expander on the instrument's bus, with the IB78's handshake behind it.

This is an independent project. It is not affiliated with or endorsed by
Sencore. "Sencore" and "IB78" are used only to say what this works with.

## Contents

| Folder | Contents |
|---|---|
| `fpga/` | Verilog design, pin file, ready-made bitstream, testbenches; see `fpga/README.md` for wiring, building and use |
| `app/` | Python program that runs the LC102's capacitor tests through the interface |
| `tools/8243_model/` | simple Verilog model of the 8243 with a testbench |
| `tools/dsview_decoder/` | 8243 protocol decoder for DSView (DSLogic analyzers) |
| `WRITEUP.md` | how the IB78 was reverse engineered and the replacement designed |

## Quick start

1. Wire PROG and P20–P23 from the instrument's 8243 bus to header pins
   D0–D4 of the Alhambra II, plus ground (details in `fpga/README.md`).
2. Load `fpga/build/ib78.bin`, or build it yourself with Apio
   (`cd fpga/rtl`, then `apio build` and `apio upload`).
3. Open the USB serial port at 115200 baud, 8N1, with XON/XOFF flow control
   and local echo, and type commands for the instrument.

## Licence

MIT (see `LICENSE`), except `tools/dsview_decoder`, which is GPL v2 or
later like other DSView and sigrok decoders.

The program in `app/` uses FreeSimpleGUI (LGPL v3 or later) and pyserial
(BSD), which are installed separately with pip and not included here.

## Acknowledgements

A completely redesigned is now available.
This was made possible largely thanks with help of Claude) — a real game-changer for the codebase.

Have fun building!