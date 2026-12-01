##
## Intel 8243 protocol decoder for DSView / sigrok.
##
## This program is free software; you can redistribute it and/or modify
## it under the terms of the GNU General Public License as published by
## the Free Software Foundation; either version 2 of the License, or
## (at your option) any later version.
##

'''
Intel 8243 I/O expander bus decoder.

The MCS-48 (or an 8051 emulating it with GPIO) talks to the 8243 over
PROG and the 4-bit bus P20..P23:

 - PROG falling edge: the 8243 latches a command nibble.
     P21:P20 = port (00=P4, 01=P5, 10=P6, 11=P7)
     P23:P22 = operation (00=READ, 01=WRITE, 10=OR, 11=AND)
 - PROG low phase: for READ, the 8243 drives the port value onto P20..P23.
 - PROG rising edge: for WRITE/OR/AND, the data nibble is latched.

CS# is optional. If it is connected, cycles with CS# high are shown as ignored.
'''

from .pd import Decoder
