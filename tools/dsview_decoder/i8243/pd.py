##
## Intel 8243 protocol decoder for DSView / sigrok.
##
## This program is free software; you can redistribute it and/or modify
## it under the terms of the GNU General Public License as published by
## the Free Software Foundation; either version 2 of the License, or
## (at your option) any later version.
##

import sigrokdecode as srd

OPS   = ['READ', 'WRITE', 'OR', 'AND']
MNEM  = ['MOVD A,P{p}', 'MOVD P{p},A', 'ORLD P{p},A', 'ANLD P{p},A']

# Channel indices
PROG, P20, P21, P22, P23, CS = range(6)

# Annotation classes
A_CMD, A_DATA, A_READ, A_WRITE, A_WARN = range(5)


def nib_str(v):
    return '0x%X (%s)' % (v, format(v, '04b'))


class Decoder(srd.Decoder):
    api_version = 3
    id = 'i8243'
    name = '8243'
    longname = 'Intel 8243 I/O expander'
    desc = 'MCS-48 to 8243 port expander bus (PROG + P20-P23).'
    license = 'gplv2+'
    inputs = ['logic']
    outputs = []
    tags = ['Embedded/industrial']
    channels = (
        {'id': 'prog', 'name': 'PROG', 'desc': 'PROG strobe'},
        {'id': 'p20',  'name': 'P20',  'desc': 'Bus bit 0'},
        {'id': 'p21',  'name': 'P21',  'desc': 'Bus bit 1'},
        {'id': 'p22',  'name': 'P22',  'desc': 'Bus bit 2'},
        {'id': 'p23',  'name': 'P23',  'desc': 'Bus bit 3'},
    )
    optional_channels = (
        {'id': 'cs', 'name': 'CS#', 'desc': 'Chip select (active low)'},
    )
    options = (
        {'id': 'track', 'desc': 'Track port latch values',
         'default': 'yes', 'values': ('yes', 'no')},
    )
    annotations = (
        ('cmd',   'Command'),
        ('data',  'Data'),
        ('read',  'Read transaction'),
        ('write', 'Write transaction'),
        ('warn',  'Warning'),
    )
    annotation_rows = (
        ('fields',       'Fields',       (A_CMD, A_DATA)),
        ('transactions', 'Transactions', (A_READ, A_WRITE)),
        ('warnings',     'Warnings',     (A_WARN,)),
    )

    def __init__(self):
        self.reset()

    def reset(self):
        self.latch = [None, None, None, None]   # known value of P4..P7 latches

    def start(self):
        self.out_ann = self.register(srd.OUTPUT_ANN)

    def put_ann(self, ss, es, cls, texts):
        if es <= ss:
            es = ss + 1
        self.put(ss, es, self.out_ann, [cls, texts])

    @staticmethod
    def nibble(pins):
        return (pins[P20] & 1) | ((pins[P21] & 1) << 1) | \
               ((pins[P22] & 1) << 2) | ((pins[P23] & 1) << 3)

    def decode(self):
        has_cs = self.has_channel(CS)
        track = self.options['track'] == 'yes'

        conds = [{PROG: 'e'}, {P20: 'e'}, {P21: 'e'}, {P22: 'e'}, {P23: 'e'}]
        if has_cs:
            conds.append({CS: 'e'})

        # Start in a known state: PROG high.
        # DSView reuses one tuple object for every wait() result and fails
        # if the decoder still holds a reference to it, so copy it at once.
        pins = list(self.wait({PROG: 'h'}))
        prog = 1
        bus = self.nibble(pins)
        cs = pins[CS] if has_cs else 0
        last_change = self.samplenum

        in_cycle = False
        fall = 0
        op = port = 0
        selected = True

        while True:
            pins = list(self.wait(conds))
            s = self.samplenum
            new_prog = pins[PROG]

            # 'bus' and 'cs' still hold the values seen just *before* this
            # sample, which is what the 8243 latches at an edge.
            if prog == 1 and new_prog == 0:
                # ---- PROG falling edge: command phase ----
                fall = s
                op, port = bus >> 2, bus & 3
                selected = (not has_cs) or cs == 0
                pn = port + 4
                self.put_ann(last_change, fall, A_CMD, [
                    '%s P%d (%s)' % (OPS[op], pn, MNEM[op].format(p=pn)),
                    '%s P%d' % (OPS[op], pn),
                    '%s%d' % (OPS[op][0], pn),
                ])
                in_cycle = True

            elif prog == 0 and new_prog == 1 and in_cycle:
                # ---- PROG rising edge: data phase ----
                rise = s
                data = bus
                pn = port + 4
                self.put_ann(max(last_change, fall), rise, A_DATA,
                             [nib_str(data), '0x%X' % data])

                if not selected:
                    self.put_ann(fall, rise, A_WARN,
                                 ['Ignored: CS# high', 'CS# high', '!CS'])
                elif op == 0:
                    self.put_ann(fall, rise, A_READ, [
                        'Read P%d = %s (port now input)' % (pn, nib_str(data)),
                        'P%d -> 0x%X' % (pn, data),
                        'R%d' % pn,
                    ])
                else:
                    old = self.latch[port]
                    if op == 1:
                        new = data
                        long_t = 'Write P%d = %s' % (pn, nib_str(data))
                    else:
                        sym = '|' if op == 2 else '&'
                        if old is None:
                            new = None
                        else:
                            new = (old | data) if op == 2 else (old & data)
                        res = '?' if new is None else '0x%X' % new
                        long_t = '%s P%d %s= 0x%X -> %s' % (
                            OPS[op], pn, sym, data, res)
                    if track:
                        self.latch[port] = new
                    short = 'P%d <- %s' % (pn, '?' if new is None else '0x%X' % new)
                    self.put_ann(fall, rise, A_WRITE,
                                 [long_t if track else '%s P%d 0x%X' % (OPS[op], pn, data),
                                  short, 'W%d' % pn])
                in_cycle = False

            # Update the "previous" state.
            nb = self.nibble(pins)
            if nb != bus:
                bus = nb
                last_change = s
            if has_cs:
                cs = pins[CS]
            prog = new_prog
