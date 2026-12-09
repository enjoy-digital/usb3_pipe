#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2019-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""USB3 scrambling: Gen 1 (USB 3.2 6.3.1.3, Appendix B) symbol level LFSR, Scrambler/Descrambler and
Gen 2 (6.3.2.3) LFSR/Gen2Scrambler.
"""

from migen import *

from litex.gen import *

from litex.soc.interconnect import stream

from usb3_pipe.common import COM, SKP, SUB

# LFSR helpers (Appendix B) ------------------------------------------------------------------------

def lfsr_advance(state):
    """Advance the X^16 + X^5 + X^4 + X^3 + 1 LFSR by one serial shift.

    state is a list of 16 masks: each bit of the LFSR is the XOR of the bits of a reference state
    selected by its mask.
    """
    msb = state[15]
    new = [msb] + state[:15]
    for i in [3, 4, 5]:
        new[i] ^= msb
    return new

# Gen 1 LFSR seeds (6.3.1.3, Gen 1x2 Lane 1: 6.13.5).
LFSR_SEED_LANE0 = 0xffff
LFSR_SEED_LANE1 = 0x8000

def lfsr_shift(lfsr, shifts):
    """LFSR state (integer) after shifts serial shifts."""
    for _ in range(shifts):
        msb  = (lfsr >> 15) & 0x1
        lfsr = (lfsr << 1) & 0xffff
        if msb:
            lfsr ^= 0x0039
    return lfsr

def lfsr_value(lfsr):
    """Scrambling value (integer) of a symbol from the LFSR state: D15 on each of the 8 shifts."""
    return sum((((lfsr_shift(lfsr, n) >> 15) & 0x1) << n) for n in range(8))

def lfsr_after_ts(seed=LFSR_SEED_LANE0):
    """LFSR state after a TS1/TS2 Ordered Set: initialized to seed after the COMs and advanced on
    the 12 following Symbols (TX scrambler start state, scrambling starts after the last TS2)."""
    lfsr = seed
    for _ in range(12*8):
        msb  = (lfsr >> 15) & 0x1
        lfsr = (lfsr << 1) & 0xffff
        if msb:
            lfsr ^= 0x0039
    return lfsr

def lfsr_xor(signal, mask):
    bits = [signal[i] for i in range(len(signal)) if (mask >> i) & 0x1]
    return Reduce("XOR", bits) if bits else 0

# Scrambler Unit (Appendix B) ----------------------------------------------------------------------

@ResetInserter()
@CEInserter()
class ScramblerUnit(LiteXModule):
    """Scrambler Unit

    This module generates the scrambling values of the 4 symbols of a USB3 link word (X^16 + X^5 +
    X^4 + X^3 + 1 polynom). The LFSR advances 8 serial shifts on each symbol except SKP and is
    initialized after each COM, including in the middle of a word (USB 3.2 6.3.1.3).

    with_skp=False: no SKP symbols in the stream (TX before the SKP insertion, RX after the SKP
    removal): the LFSR state of each symbol is computed directly from the current state (or is a
    constant after a COM) instead of symbol after symbol (logic depth). with_com=False: no COM
    symbols either (TX: the Training Sequences are not scrambled).
    """
    def __init__(self, reset=LFSR_SEED_LANE0, seed=LFSR_SEED_LANE0, with_skp=True, with_com=True):
        self.skp   = Signal(4)  # i: SKP symbol on lane i.
        self.com   = Signal(4)  # i: COM symbol on lane i.
        self.value = Signal(32) # o: Scrambling value of lane i: value[8*i:8*(i+1)].

        # # #

        if not with_skp:
            self.add_direct(reset, seed, with_com)
            return

        cur   = Signal(16, reset=reset)
        state = cur
        for i in range(4):
            # Symbol i value: LFSR output (D15) on each of its 8 serial shifts.
            masks = [1 << n for n in range(16)]
            for n in range(8):
                self.comb += self.value[8*i + n].eq(lfsr_xor(state, masks[15]))
                masks = lfsr_advance(masks)

            # LFSR state after symbol i.
            new = Signal(16)
            self.comb += [
                If(self.com[i],
                    new.eq(seed)
                ).Elif(self.skp[i],
                    new.eq(state)
                ).Else(
                    new.eq(Cat(*[lfsr_xor(state, mask) for mask in masks]))
                )
            ]
            state = new
        self.sync += cur.eq(state)

    def add_direct(self, reset, seed, with_com):
        def advance(masks, shifts):
            for _ in range(shifts):
                masks = lfsr_advance(masks)
            return masks

        cur = Signal(16, reset=reset)
        ref = [1 << n for n in range(16)] # LFSR bits as masks over cur.
        for i in range(4):
            # Symbol i value: from cur advanced i symbols or, after a COM on symbol j < i, constant
            # (seed advanced i - 1 - j symbols).
            value = Signal(8)
            self.comb += [value[n].eq(lfsr_xor(cur, advance(ref, 8*i + n)[15])) for n in range(8)]
            if with_com:
                for j in range(i):
                    self.comb += If(self.com[j],
                        value.eq(lfsr_value(lfsr_shift(seed, 8*(i - 1 - j))))
                    )
            self.comb += self.value[8*i:8*(i+1)].eq(value)
        # Next state: cur advanced 4 symbols or, after the last COM on symbol j, constant.
        new = Signal(16)
        self.comb += new.eq(Cat(*[lfsr_xor(cur, mask) for mask in advance(ref, 32)]))
        if with_com:
            for j in range(4):
                self.comb += If(self.com[j], new.eq(lfsr_shift(seed, 8*(3 - j))))
        self.sync += cur.eq(new)

# Scrambler (Appendix B) ---------------------------------------------------------------------------

class Scrambler(LiteXModule):
    """Scrambler

    This module scrambles the TX data/ctrl stream. K codes shall not be scrambled, the LFSR does not
    advance on SKP and is initialized after COM (with_skp/with_com: see ScramblerUnit).

    com_errors (RX): a K28.4 (decode error substitution) right after a COM, in a COM run of up to 4
    Symbols, is taken as a COM for the LFSR initialization: the last COM Symbols of a TS1/TS2
    received with errors (seen on a Gen 1x2 Acorn Mini lane: COM COM K28.4 K28.4 on the last TS2)
    otherwise initialize the LFSR on the last intact COM and advance it on the K28.4 Symbols: the
    descrambler stays 1-3 Symbols off until the next COM, none in U0 (the Logical Idle never
    descrambled, the partner left U0 on its PENDING_HP_TIMER, Recovery loop).
    """
    def __init__(self, reset=lfsr_after_ts(LFSR_SEED_LANE0), seed=LFSR_SEED_LANE0, with_skp=True,
        with_com=True, com_errors=False):
        self.enable = Signal(reset=1)
        self.sink   =   sink = stream.Endpoint([("data", 32), ("ctrl", 4)])
        self.source = source = stream.Endpoint([("data", 32), ("ctrl", 4)])

        # # #

        self.unit = unit = ScramblerUnit(
            reset    = reset,
            seed     = seed,
            with_skp = with_skp,
            with_com = with_com)
        self.comb += unit.ce.eq(sink.valid & sink.ready)
        self.comb += sink.connect(source)
        is_k = lambda i, v: sink.ctrl[i] & (sink.data[8*i:8*(i+1)] == v.value)
        if com_errors:
            # COM run length (0-4) at the end of the previous word, then Symbol by Symbol.
            run    = Signal(3)
            run_in = run
            for i in range(4):
                com    = Signal()
                run_i  = Signal(3)
                self.comb += [
                    com.eq(is_k(i, COM) | (is_k(i, SUB) & (run_in != 0) & (run_in < 4))),
                    unit.com[i].eq(com),
                    If(com,
                        run_i.eq(Mux(run_in < 4, run_in + 1, 4))
                    ).Else(
                        run_i.eq(0)
                    ),
                ]
                run_in = run_i
            self.sync += If(unit.ce, run.eq(run_in))
        else:
            for i in range(4):
                self.comb += unit.com[i].eq(is_k(i, COM))
        for i in range(4):
            self.comb += [
                unit.skp[i].eq(is_k(i, SKP)),
                If(~self.enable | sink.ctrl[i], # K codes shall not be scrambled.
                    source.data[8*i:8*(i+1)].eq(sink.data[8*i:8*(i+1)])
                ).Else(
                    source.data[8*i:8*(i+1)].eq(sink.data[8*i:8*(i+1)] ^ unit.value[8*i:8*(i+1)])
                )
            ]

# Descrambler (Scrambler + Auto-Synchronization) (Appendix B) --------------------------------------

class Descrambler(LiteXModule):
    """Descrambler

    This module descrambles the RX data/ctrl stream. K codes shall not be scrambled. The descrambler
    automatically synchronizes itself to the incoming stream: the LFSR is initialized after each
    received COM (and after a K28.4 continuing a COM run: see Scrambler com_errors).
    """
    def __init__(self, reset=LFSR_SEED_LANE0, seed=LFSR_SEED_LANE0, with_skp=True):
        self.enable = Signal(reset=1)
        self.sink   =   sink = stream.Endpoint([("data", 32), ("ctrl", 4)])
        self.source = source = stream.Endpoint([("data", 32), ("ctrl", 4)])

        # # #

        self.scrambler = scrambler = Scrambler(reset=reset, seed=seed, with_skp=with_skp,
            com_errors=True)
        self.comb += scrambler.enable.eq(self.enable)

        # Descramble data
        self.comb += [
            sink.connect(scrambler.sink),
            scrambler.source.connect(source)
        ]

# Gen 2 LFSR helpers (6.3.2.3) ---------------------------------------------------------------------

# G(X) = X^23 + X^21 + X^16 + X^8 + X^5 + X^2 + 1, seed 1DBFBCh. The LFSR is the Galois structure of
# Figure 6-12: D0 <- D22, D2/D5/D8/D16/D21 <- D(n-1) ^ D22, Data Out = Data In ^ D22.
GEN2_LFSR_SEED   = 0x1dbfbc
GEN2_LFSR_SEED_1 = 0x0607bb   # Lane 1 (Gen 2x2, 6.13.5).
GEN2_LFSR_TAPS   = (1 << 21) | (1 << 16) | (1 << 8) | (1 << 5) | (1 << 2) | (1 << 0)

def gen2_lfsr_advance(state):
    """Advance the Gen 2 LFSR by one bit (state: list of 23 masks over a reference state)."""
    msb = state[22]
    new = [0] + state[:22]
    for i in range(23):
        if (GEN2_LFSR_TAPS >> i) & 0x1:
            new[i] ^= msb
    return new

# Gen 2 Scrambler (6.3.2.3) ------------------------------------------------------------------------

class Gen2Scrambler(LiteXModule):
    """Gen 2 scrambler on nbytes bytes per cycle (byte 0 first).

    Per byte: advance[i] (the LFSR advances 8 bits) and scramble[i] (the byte is XORed with the LFSR
    output, only meaningful when advancing). init re-initializes the LFSR to the seed (SYNC Ordered
    Set).

    per_byte_advance=False: advance is a single bit for all the bytes (blocks: all advance or none),
    the keys/next state are computed directly from the current state (logic depth).
    """
    def __init__(self, nbytes=4, seed=GEN2_LFSR_SEED, per_byte_advance=True):
        self.ce       = Signal()          # i
        self.init     = Signal()          # i
        self.advance  = Signal(nbytes if per_byte_advance else 1) # i
        self.scramble = Signal(nbytes)    # i
        self.i        = Signal(8*nbytes)  # i
        self.o        = Signal(8*nbytes)  # o
        self.state    = Signal(23)        # o: Current LFSR state (SKP Ordered Set LFSR Symbols).

        # # #

        cur   = Signal(23, reset=seed)
        state = cur
        masks = [1 << n for n in range(23)]
        self.comb += self.state.eq(cur)
        for b in range(nbytes):
            advance = self.advance[b] if per_byte_advance else self.advance
            if per_byte_advance:
                masks = [1 << n for n in range(23)]
            key   = Signal(8)
            for n in range(8):
                self.comb += key[n].eq(lfsr_xor(state, masks[22]))
                masks = gen2_lfsr_advance(masks)
            self.comb += If(advance & self.scramble[b],
                self.o[8*b:8*(b+1)].eq(self.i[8*b:8*(b+1)] ^ key)
            ).Else(
                self.o[8*b:8*(b+1)].eq(self.i[8*b:8*(b+1)])
            )
            if per_byte_advance:
                new = Signal(23)
                self.comb += If(advance,
                    new.eq(Cat(*[lfsr_xor(state, mask) for mask in masks]))
                ).Else(
                    new.eq(state)
                )
                state = new
        if not per_byte_advance:
            state = Signal(23)
            self.comb += If(self.advance,
                state.eq(Cat(*[lfsr_xor(cur, mask) for mask in masks]))
            ).Else(
                state.eq(cur)
            )
        self.sync += [
            If(self.init,
                cur.eq(seed)
            ).Elif(self.ce,
                cur.eq(state)
            )
        ]
