#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""Host Link Layer (USB3LinkLayer role="host") test designs and helpers (Migen simulations, no PHY).

- USB3LinkCable: two PHY stand-ins back to back, their LTSSM states sequenced together (Polling, U0,
  Recovery, Hot Reset) and bit errors injected in the Header Packets.
- HostLinkDUT: Host Link Layer <-> Device Link Layer or Device Core.
- LinkPort: Protocol Layer side of a Link Layer (Header Packets/DPPs sent and received).
- Upstream Port LMPs, for the tests with a Python partner (test/model/host.py PyHost).
"""

from collections import deque

from migen import *

from litex.gen import *

from usb3_core.host_model import *
from usb3_core.link       import USB3LinkLayer

from test.model.device import BulkLoopbackDUT, PairsPHY

# Upstream Port LMPs (8.4.5, 8.4.7) ----------------------------------------------------------------

def lmp_port_capability_upstream(seq, speed=1, direction=0b10):
    return header_packet((LMP_SUB_PORT_CAP << 5) | (speed << 9), 4 | (direction << 16), 0, seq)

def lmp_port_configuration_response(seq, accepted=1):
    return header_packet((LMP_SUB_PORT_CFG_RESP << 5) | (accepted << 9), 0, 0, seq)

# USB3 Link Cable ----------------------------------------------------------------------------------

class USB3LinkCable(LiteXModule):
    """Two PHYStandIns back to back (Logical Idle received when the partner sends nothing).

    Both LTSSMs change state together: Polling.Idle then U0 at startup, Recovery when directed by a
    Link Layer (directed_recovery) or requested. The words sent out of U0 are lost.

    - recovery_req/hot_reset_req/polling_req: i, pulses in U0.
    - corrupt[n]: i, pulse: bit error (DW2) in the next Header Packet sent by phys[n].
    """
    def __init__(self, phys, polling=16, recovery=512):
        self.recovery_req  = Signal()
        self.hot_reset_req = Signal()
        self.polling_req   = Signal()
        self.corrupt       = [Signal(name=f"corrupt{n}") for n in range(2)]

        # # #

        # LTSSMs.
        count = Signal(16)
        def wait(cycles):
            return [
                NextValue(count, count + 1),
                If(count == (cycles - 1),
                    NextValue(count, 0),
                    NextState("U0")
                )
            ]
        def status(name):
            return [getattr(phy, name).eq(1) for phy in phys]
        self.fsm = fsm = FSM(reset_state="POLLING")
        fsm.act("POLLING",   *status("polling_idle"), *wait(polling))
        fsm.act("RECOVERY",  *status("recovery"),     *wait(recovery))
        fsm.act("HOT-RESET", *status("hot_reset"),    *wait(recovery))
        fsm.act("U0",
            *status("u0"),
            If(self.polling_req,
                NextState("POLLING")
            ).Elif(self.hot_reset_req,
                NextState("HOT-RESET")
            ).Elif(self.recovery_req | phys[0].directed_recovery | phys[1].directed_recovery,
                NextState("RECOVERY")
            )
        )

        # Words.
        for n in range(2):
            tx, rx = phys[n].sink, phys[1 - n].source
            armed = Signal()
            word  = Signal(2) # Header Packet words after HPSTART.
            error = Signal()
            self.sync += [
                If(self.corrupt[n], armed.eq(1)),
                If(tx.valid,
                    If(word != 0, word.eq(word + 1)),
                    If(armed & (tx.ctrl == 0b1111) & (tx.data == 0xfbfbfbf7),
                        armed.eq(0),
                        word.eq(1)
                    )
                )
            ]
            self.comb += [
                error.eq(word == 3),
                tx.ready.eq(1),
                rx.valid.eq(1),
                If(tx.valid & fsm.ongoing("U0"),
                    rx.data.eq(tx.data ^ (error << 8)),
                    rx.ctrl.eq(tx.ctrl),
                )
            ]

# DUT ----------------------------------------------------------------------------------------------

class HostLinkDUT(LiteXModule):
    """Host Link Layer <-> Device Link Layer (dev), or USB3 Device Core with a Bulk loopback
    (with_core, dev: its Link Layer), on 32-bit words or 64-bit words pairs (link_words=2)."""
    def __init__(self, link_words=1, with_core=False, sys_clk_freq=125e6):
        self.host_phy = host_phy = PHYStandIn()
        def link_phy(phy):
            return phy if link_words == 1 else PairsPHY(phy, self, link_words)
        self.host = USB3LinkLayer(link_phy(host_phy), sys_clk_freq, role="host")
        if with_core:
            self.device = BulkLoopbackDUT(link_words=link_words)
            self.core   = self.device.core
            self.dev    = self.core.link
            dev_phy     = self.device.phy
        else:
            dev_phy  = PHYStandIn()
            self.dev = USB3LinkLayer(link_phy(dev_phy), sys_clk_freq)
        self.dev_phy = dev_phy
        self.cable   = USB3LinkCable([host_phy, dev_phy])

# Protocol Layer Side ------------------------------------------------------------------------------

class LinkPort:
    """Protocol Layer side of a Link Layer: queued Header Packets (and their DPPs) sent, received
    ones recorded, with the words sent on the PHY, their cycles and the cycles of the U0 entries."""
    def __init__(self, link, phy):
        self.link    = link
        self.phy     = phy
        self.hp_tx   = deque() # (dw0, dw1, dw2, dpp).
        self.dpp_tx  = deque() # Payloads.
        self.hps     = []      # Received Header Packets: (dw0, dw1, dw2).
        self.dpps    = []      # Received DPPs: (payload, ok).
        self.words   = []      # Words sent on the PHY.
        self.cycles  = []      # Cycles of the words.
        self.u0_at   = []      # Cycles of the U0 entries.
        self.cycle   = 0

    def send(self, dw0, dw1, dw2=0, payload=None):
        self.hp_tx.append((dw0, dw1, dw2, payload is not None))
        if payload is not None:
            self.dpp_tx.append(list(payload))

    def packets(self):
        """Packets sent on the PHY (see decode_packets), without the one being sent."""
        packets = decode_packets(self.words + [(0, 0)]*5)
        return packets if (not packets or packets[-1][-1]) else packets[:-1]

    def link_commands(self):
        return [p[1] for p in self.packets() if p[0] == "LC"]

    def header_packets(self):
        """Header Packets sent on the PHY: (dw0, dw1, dw2, seq)."""
        return [p[1:5] for p in self.packets() if p[0] == "HP"]

    def lmps(self):
        """Subtypes of the LMPs sent on the PHY."""
        return [(dw0 >> 5) & 0xf for dw0, *_ in self.header_packets() if (dw0 & 0x1f) == 0]

    def generators(self):
        return [self.hp_driver(), self.dpp_driver(), self.rx_monitor(), self.phy_monitor()]

    def hp_driver(self):
        yield "passive"
        tx = self.link.tx_hp
        while True:
            if not self.hp_tx:
                yield
                continue
            dw0, dw1, dw2, dpp = self.hp_tx.popleft()
            yield tx.valid.eq(1)
            yield tx.dw0.eq(dw0)
            yield tx.dw1.eq(dw1)
            yield tx.dw2.eq(dw2)
            yield tx.dpp.eq(dpp)
            yield
            while not (yield tx.ready):
                yield
            yield tx.valid.eq(0)

    def dpp_driver(self):
        yield "passive"
        tx     = self.link.tx_dpp
        nbytes = self.link.data_width//8
        while True:
            if not self.dpp_tx:
                yield
                continue
            payload = self.dpp_tx.popleft()
            words   = [payload[i:i + nbytes] for i in range(0, len(payload), nbytes)] or [[]]
            for i, word in enumerate(words):
                yield tx.valid.eq(1)
                yield tx.data.eq(int.from_bytes(bytes(word), "little"))
                yield tx.bytes.eq(len(word))
                yield tx.first.eq(i == 0)
                yield tx.last.eq(i == (len(words) - 1))
                yield
                while not (yield tx.ready):
                    yield
            yield tx.valid.eq(0)

    def rx_monitor(self):
        yield "passive"
        link    = self.link
        payload = []
        yield link.rx_hp.ready.eq(1)
        while True:
            yield
            if (yield link.rx_hp.valid):
                self.hps.append(((yield link.rx_hp.dw0), (yield link.rx_hp.dw1),
                    (yield link.rx_hp.dw2)))
            if (yield link.rx_dpp.valid):
                data   = (yield link.rx_dpp.data)
                nbytes = (yield link.rx_dpp.bytes)
                payload += list(data.to_bytes(link.data_width//8, "little"))[:nbytes]
            if (yield link.rx_dpp_done):
                self.dpps.append((payload, (yield link.rx_dpp_ok)))
                payload = []

    def phy_monitor(self):
        yield "passive"
        phy  = self.phy
        u0_d = 0
        while True:
            yield
            self.cycle += 1
            u0 = (yield phy.u0)
            if u0 and not u0_d:
                self.u0_at.append(self.cycle)
            u0_d = u0
            if (yield phy.sink.valid) and (yield phy.sink.ready):
                self.words.append(((yield phy.sink.data), (yield phy.sink.ctrl)))
                self.cycles.append(self.cycle)

# Simulation Helpers -------------------------------------------------------------------------------

def wait_for(cond, timeout=20000):
    """Wait cond (generator function returning a value, or plain function), returns the cycles."""
    for cycle in range(timeout):
        r = cond()
        if hasattr(r, "send"):
            r = yield from r
        if r:
            return cycle
        yield
    raise TimeoutError("wait_for timeout")

def pulse(signal):
    yield signal.eq(1)
    yield
    yield signal.eq(0)
    yield

def idle(cycles):
    for _ in range(cycles):
        yield
