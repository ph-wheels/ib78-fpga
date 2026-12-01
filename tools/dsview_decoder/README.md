# 8243 protocol decoder for DSView

Decodes the Intel 8243 I/O expander bus (PROG and P20–P23, optional CS#)
into READ / WRITE / OR / AND cycles with port and data. It also tracks the
port values, so OR and AND show their result.

## Installing

1. Close DSView.
2. Copy the `i8243` folder into DSView's `decoders` folder, next to folders
   such as `i2c` and `spi`. On Windows this is usually
   `C:\Program Files\DSView\decoders`.
3. Start DSView; the decoder is listed as **8243**.

Tested with DSView 1.3.2.

## Channels

Assign PROG, P20, P21, P22 and P23, and CS# if it is connected. The 8243's
pins 8–11 are P23–P20, so check the order if the decode looks wrong.

Sample at 10 MHz or faster for reliable decoding. The command nibble is on
the bus for only about 0.6 µs, so at 2 MHz roughly 1% of commands may be
misread.

## Licence

GNU General Public License, version 2 or later (see `COPYING`).
