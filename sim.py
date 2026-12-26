#!/usr/bin/env python3

#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2019-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""USB3-PIPE Verilator simulation (doc/manual/13_simulation.md, ./sim.py --help).

Two USB3PHYs connected through SerDes models (USB3SerDesModel: 8b/10b, LFPS, polarity, RX word
shift, ppm offset/SSC, SKP insertion):
- Host: scripted Link/Protocol Layer model (usb3_core.host_model: link initialization,
  enumeration, Bulk transfers), or the Link Layer of the USB3 Core as a Downstream Port
  (--host-link: port configuration, SETUP DP acknowledged by the Device).
- Device: USB3 Device Core with a Bulk loopback (--no-core: PRBS Link-Layer stand-ins on both
  sides).

Options: Gen 1x1 (default), Gen 2x1 (--gen2-capable/--gen2, --link-words 2|4, raw words width),
Gen 1x2 (--lanes 2), Device LTSSM/Link Layer/Core at half the PIPE frequency (--dev-pipe-cd), Link
Power Management, Recovery and bursts scenarios of the Host model, VCD trace (--trace).

Build in build/sim; run by test/test_phy.py and test/test_sim_host.py (pytest marker sim).
"""

import os
import argparse

from migen import *
from migen.genlib.cdc import MultiReg

from litex.gen import *
from litex.gen.genlib.misc import WaitTimer

from litex.build.generic_platform import *
from litex.build.io import CRG
from litex.build.sim import SimPlatform
from litex.build.sim.config import SimConfig

from litex.soc.interconnect         import stream
from litex.soc.integration.soc_core import *
from litex.soc.integration.builder  import *

from litex.soc.cores.code_8b10b import Encoder, Decoder

from usb3_pipe.common   import SKP
from usb3_pipe.datapath import TXDatapath, RXDatapath, RXErrorMonitor
from usb3_pipe.phy      import USB3PHY, USB3PHYX2Link
from usb3_pipe.framing  import WordsToPairs, PairsToWords
from usb3_pipe.serdes   import USB3SerDes
from usb3_pipe.prbs     import PRBSPacketGenerator, PRBSPacketChecker
from usb3_core.host_model import USB3HostModel, enumeration_script, pm_flag
from usb3_core.host_model import PM_REQ_U1, PM_REQ_U2, PM_LAU, PM_EXIT_U1, PM_EXIT_U2, PM_RECOVERY
from usb3_core.host_model import setup_packet
from usb3_core.common      import endpoint_layout, dph_dw1, TYPE_DP, TYPE_TP, TP_SUB_ACK
from usb3_core.link        import USB3LinkLayer
from usb3_core.device      import USB3DeviceCore
from usb3_core.bulk        import USB3BulkIN, USB3BulkOUT
from usb3_core.descriptors import bulk_descriptors

# IOs ----------------------------------------------------------------------------------------------

_io = [
    ("sys_clk", 0, Pins(1)),
    ("sys_rst", 0, Pins(1))
]

# Platform -----------------------------------------------------------------------------------------

class Platform(SimPlatform):
    default_clk_name = "sys_clk"

    def __init__(self):
        SimPlatform.__init__(self, "SIM", _io)

# Simulation Serializer/Deserializer Model ---------------------------------------------------------

class USB3SerDesModel(USB3SerDes):
    """SerDes model (USB3SerDes interface): 8b/10b, TX pattern/LFPS, polarity and RX word shift
    emulation.

    The RX side (decoders, word aligner, SKP remover) runs in `rx_clock_domain`: the partner's TX
    clock, as recovered by the CDR of a real transceiver. The RX datapath's CDC then moves the data
    to the local sys clock domain.
    """
    def __init__(self, phy_dw=20, rx_word_shift=0, rx_clock_domain="sys", gen2_capable=False,
        gen2_dw=None, rx_reset_quiet=0):
        assert phy_dw in [20, 40]
        assert (not gen2_capable) or (phy_dw == 40)
        gen2_dw = phy_dw if gen2_dw is None else gen2_dw
        line_dw = max(phy_dw, gen2_dw) # Line words (Gen 1 symbols on the phy_dw LSBs).
        USB3SerDes.__init__(self)
        # Model specific: line words, pattern width, SKP insertion (rx_reset not modelled).
        self.tx         = stream.Endpoint([("data", line_dw)])
        self.rx         = stream.Endpoint([("data", line_dw)])
        self.tx_pattern = Signal(phy_dw) # i
        self.tx_skp     = Signal()       # i: Insert a SKP Ordered Set (2 symbols) on TX.

        # Gen 2 (raw words, same word rate as Gen 1 in the model: the 10Gbps line rate is not
        # modelled, the words carry 128b/132b blocks instead of 8b/10b symbols).
        self.gen2_capable    = gen2_capable
        self.gen2_data_width = gen2_dw         # Raw words width (USB3PHY Gen2PIPE).
        self.gen2_tx_data    = Signal(gen2_dw) # i
        self.gen2_rx_data    = Signal(gen2_dw) # o (rx clock domain).

        # # #

        nwords = phy_dw//10
        assert 0 <= rx_word_shift <= nwords

        # Control.
        self.comb += self.ready.eq(self.enable) # Ready when enabled

        # Datapath.
        tx_datapath = TXDatapath(phy_dw=nwords*8)
        rx_datapath = RXDatapath(phy_dw=nwords*8, clock_domain=rx_clock_domain)
        self.submodules += tx_datapath, rx_datapath
        self.rx_datapath = rx_datapath     # USB3SerDes.add_rx_skp_checker.
        self.rx_cd       = rx_clock_domain
        self.comb += [
            self.sink.connect(tx_datapath.sink),
            tx_datapath.skp_enable.eq(self.tx_skp_enable),
            rx_datapath.source.connect(self.source)
        ]
        # Word aligner always enabled, as on the hardware SerDes (USB3SerDes: rx_align only drives the
        # transceiver comma alignment): the alignment also moves in the states without rx_align (ex:
        # Recovery.Idle, a lane shifted after the partner's last TS2).

        # 8b10b Encoders/Decoders.
        encoder  = Encoder(nwords, True)
        decoders = [ClockDomainsRenamer(rx_clock_domain)(Decoder(True)) for _ in range(nwords)]
        self.submodules += encoder, decoders
        self.comb += rx_datapath.sink.valid.eq(1)
        for i in range(nwords):
            self.comb += [
                rx_datapath.sink.ctrl[i].eq(decoders[i].k),
                rx_datapath.sink.data[8*i:8*(i+1)].eq(decoders[i].d),
            ]

        # TX symbols with SKP Ordered Set insertion (as transmitted by a host: a single SKP Ordered
        # Set (2 symbols) shifts the partner's received words by 2 symbols). With 4 symbols per
        # word, the stream is then shifted by 2 symbols (2 symbols carried to the next word) until
        # the next insertion, the TX datapath being held for one word every 2 insertions.
        skp_insert = Signal()
        shifted    = Signal()
        carry_d    = Signal(16)
        carry_k    = Signal(2)
        tx_d       = Signal(8*nwords)
        tx_k       = Signal(nwords)
        skp_d      = Replicate(Constant(SKP.value, 8), 2)
        src        = tx_datapath.source
        self.sync += If(self.tx_skp, skp_insert.eq(1)).Elif(skp_insert, skp_insert.eq(0))
        if nwords == 2:
            self.comb += [
                src.ready.eq(~skp_insert),
                If(skp_insert,
                    tx_d.eq(skp_d), tx_k.eq(0b11)
                ).Else(
                    tx_d.eq(src.data), tx_k.eq(src.ctrl)
                )
            ]
        else:
            self.comb += [
                If(~shifted,
                    src.ready.eq(1),
                    If(skp_insert,
                        tx_d.eq(Cat(skp_d, src.data[:16])),
                        tx_k.eq(Cat(Constant(0b11, 2), src.ctrl[:2]))
                    ).Else(
                        tx_d.eq(src.data), tx_k.eq(src.ctrl)
                    )
                ).Else(
                    src.ready.eq(~skp_insert),
                    If(skp_insert,
                        tx_d.eq(Cat(carry_d, skp_d)), tx_k.eq(Cat(carry_k, Constant(0b11, 2)))
                    ).Else(
                        tx_d.eq(Cat(carry_d, src.data[:16])), tx_k.eq(Cat(carry_k, src.ctrl[:2]))
                    )
                )
            ]
            self.sync += [
                If(src.ready,
                    carry_d.eq(src.data[16:]),
                    carry_k.eq(src.ctrl[2:]),
                ),
                If(skp_insert, shifted.eq(~shifted)),
            ]
        for i in range(nwords):
            self.comb += [
                encoder.k[i].eq(tx_k[i]),
                encoder.d[i].eq(tx_d[8*i:8*(i+1)]),
            ]

        # Pattern/Polarity/Shift emulation.
        tx_data     = Signal(line_dw)
        rx_data     = Signal(line_dw)
        rx_data_sr  = Signal(2*phy_dw)
        rx_polarity = Signal()
        self.specials += MultiReg(self.rx_polarity, rx_polarity, rx_clock_domain)
        self.comb += [
            If(self.tx_lfps | (self.tx_pattern != 0),
                tx_data.eq(self.tx_pattern)
            ).Elif(self.gen2_tx_enable,
                tx_data.eq(self.gen2_tx_data)
            ).Else(
                tx_data.eq(Cat(*[encoder.output[i] for i in range(nwords)])),
            ),
            If(self.tx_polarity,
                self.tx.data.eq(~tx_data)
            ).Else(
                self.tx.data.eq(tx_data)
            )
        ]
        self.comb += [
            If(rx_polarity,
                rx_data.eq(~self.rx.data)
            ).Else(
                rx_data.eq(self.rx.data)
            )
        ]
        self.comb += self.gen2_rx_data.eq(rx_data[:gen2_dw])
        sync_rx = getattr(self.sync, rx_clock_domain)
        # Previous word in LSBs.
        sync_rx += rx_data_sr.eq(Cat(rx_data_sr[phy_dw:], rx_data[:phy_dw]))
        # RX symbol offset (rx_word_shift), moved by 2 Symbols on rx_slip (rx clock domain pulse):
        # 2 Symbols dropped (or repeated past the last offset), as a 16-bit transceiver word lost
        # by a lane (sim.py --lane-slip).
        self.rx_slip = Signal()
        rx_offset    = Signal(max=nwords + 1, reset=rx_word_shift)
        sync_rx += If(self.rx_slip,
            rx_offset.eq(Mux(rx_offset + 2 <= nwords, rx_offset + 2, rx_offset - 2)))
        for i in range(nwords):
            self.comb += Case(rx_offset, {s: decoders[i].input.eq(rx_data_sr[10*(s+i):10*(s+i+1)])
                for s in range(nwords + 1)})

        # RX decode errors. rx_reset_quiet: no decode errors for rx_reset_quiet rx cycles after a RX
        # reset (rx_reset), as the Artix7 GTP that decoded no errors for a while after each RX reset
        # while receiving a Warm Reset LFPS (two Acorn Minis).
        quiet = Signal()
        if rx_reset_quiet:
            rx_reset = Signal()
            qcount   = Signal(max=rx_reset_quiet + 1)
            self.specials += MultiReg(self.rx_reset, rx_reset, rx_clock_domain)
            sync_rx += If(rx_reset,
                qcount.eq(rx_reset_quiet)
            ).Elif(qcount != 0,
                qcount.eq(qcount - 1)
            )
            self.comb += quiet.eq(qcount != 0)
        monitored = []
        for decoder in decoders:
            m = Record([("invalid", 1)])
            self.comb += m.invalid.eq(decoder.invalid & ~quiet)
            monitored.append(m)
        self.rx_error_monitor = RXErrorMonitor(monitored, clock_domain=rx_clock_domain)
        self.gen2_rx_errors   = Signal() # i
        self.comb += [
            self.rx_errors.eq(Mux(self.rate_10g, self.gen2_rx_errors,
                self.rx_error_monitor.errors) | self.rx_errors_hold),
            self.rx_decode_errors.eq(Mux(self.rate_10g, self.gen2_rx_errors,
                self.rx_error_monitor.errors)),
        ]

    def connect(self, serdes):
        self.comb += [
            self.tx.connect(serdes.rx),
            serdes.tx.connect(self.rx),
        ]
        self.specials   += MultiReg(serdes.tx_idle, self.rx_idle)
        serdes.specials += MultiReg(self.tx_idle, serdes.rx_idle)

# Clock Generator (NCO) ----------------------------------------------------------------------------

class NCOClockGenerator(LiteXModule):
    """Clock domain generated from the sys clock by a 32-bit phase accumulator (sim only).

    The generated clock runs at ratio x the sys clock frequency (with 1 sys clock cycle of jitter).
    `ppm` offsets its frequency and `ssc` adds a 0/-5000ppm triangular down-spread at 31.5kHz
    (USB 3.2 6.5.4) relative to `nominal_freq`.
    """
    def __init__(self, cd, ratio=0.25, ppm=0, ssc=False, nominal_freq=133e6):
        phase  = Signal(32)
        inc    = int(2**32*ratio*(1 + ppm*1e-6))
        offset = Signal(32)

        if ssc:
            ssc_max    = int(2**32*ratio*5000e-6)
            half_ticks = int(nominal_freq/31.5e3/2/ratio)
            ssc_step   = max(1, ssc_max//half_ticks)
            ssc_up     = Signal(reset=1)
            self.sync += [
                If(ssc_up,
                    offset.eq(offset + ssc_step),
                    If(offset >= ssc_max - ssc_step, ssc_up.eq(0))
                ).Else(
                    offset.eq(offset - ssc_step),
                    If(offset <= ssc_step, ssc_up.eq(1))
                )
            ]

        self.sync += phase.eq(phase + inc - offset)
        self.comb += [
            cd.clk.eq(phase[31]),
            cd.rst.eq(ResetSignal("sys")),
        ]

# USB3 Host Link Test ------------------------------------------------------------------------------

class USB3HostLinkTest(LiteXModule):
    """Protocol Layer stand-in of the Host Link Layer (USB3LinkLayer role="host"): once the port is
    configured, SETUP DP of a GET_DESCRIPTOR(Device) sent to EP0 (address 0), done when the Device
    has acknowledged it (ACK TP) and the link was then idle for idle_cycles (LDN/LUP)."""
    def __init__(self, link, idle_cycles, timeout=2**16):
        self.enable = Signal() # i: U0, restarted when deasserted.
        self.done   = Signal() # o
        self.error  = Signal() # o: Port configuration error or timeout.

        # # #

        setup = int.from_bytes(bytes(setup_packet(0x80, 0x06, 0x0100, 0, 18)), "little")
        count = Signal() # 32-bit words: second word of the SETUP DPP.
        self.timer      = timer      = WaitTimer(timeout)
        self.idle_timer = idle_timer = WaitTimer(idle_cycles)
        self.comb += link.rx_hp.ready.eq(1)
        ack = Signal()
        self.comb += ack.eq(link.rx_hp.valid & (link.rx_hp.dw0[0:5] == TYPE_TP) &
            (link.rx_hp.dw1[0:4] == TP_SUB_ACK) & (link.rx_hp.dw1[8:12] == 0))
        self.fsm = fsm = ResetInserter()(FSM(reset_state="CONFIG"))
        self.comb += [
            fsm.reset.eq(~self.enable & ~self.done & ~self.error),
            timer.wait.eq(self.enable & ~self.done & ~fsm.ongoing("IDLE")),
        ]
        fsm.act("CONFIG",
            If(link.port_config_error | timer.done,
                NextState("ERROR")
            ).Elif(link.port_configured & link.ready,
                NextState("SETUP")
            )
        )
        fsm.act("SETUP",
            link.tx_hp.valid.eq(1),
            link.tx_hp.dw0.eq(TYPE_DP),
            link.tx_hp.dw1.eq(dph_dw1(seq=0, ept=0, direction=0, length=8, setup=1)),
            link.tx_hp.dpp.eq(1),
            NextValue(count, 0),
            If(link.tx_hp.ready, NextState("DPP"))
        )
        fsm.act("DPP",
            link.tx_dpp.valid.eq(1),
            link.tx_dpp.first.eq(count == 0),
            [
                link.tx_dpp.data.eq(Mux(count, setup >> 32, setup & 0xffffffff)),
                link.tx_dpp.bytes.eq(4),
                link.tx_dpp.last.eq(count),
            ] if link.data_width == 32 else [
                link.tx_dpp.data.eq(setup),
                link.tx_dpp.bytes.eq(8),
                link.tx_dpp.last.eq(1),
            ],
            If(link.tx_dpp.ready,
                NextValue(count, 1),
                If(link.tx_dpp.last, NextState("ACK"))
            )
        )
        fsm.act("ACK",
            If(ack,
                NextState("IDLE")
            ).Elif(timer.done,
                NextState("ERROR")
            )
        )
        fsm.act("IDLE",
            idle_timer.wait.eq(1),
            If(idle_timer.done, NextState("DONE"))
        )
        fsm.act("DONE",  self.done.eq(1))
        fsm.act("ERROR", self.error.eq(1))

        # Logs: port configuration, received Header Packets, sent/received Link Commands.
        configured_d = Signal()
        error_d      = Signal()
        done_d       = Signal()
        self.sync += [
            configured_d.eq(link.port_configured),
            error_d.eq(link.port_config_error),
            done_d.eq(self.done),
            If(link.port_configured   & ~configured_d, Display("HOST_LINK port configured")),
            If(link.port_config_error & ~error_d,      Display("HOST_LINK port config error")),
            If(link.rx_hp.valid,
                Display("HOST_LINK rx_hp %08x %08x %08x",
                    link.rx_hp.dw0, link.rx_hp.dw1, link.rx_hp.dw2)),
            If(self.done & ~done_d,
                Display("HOST_LINK lbad %d retry %d recovery %d",
                    link.rx_lbad, link.tx_retry, link.recovery_req)),
        ]
        for name, valid, info in [("tx", link.dbg_tx_lc, link.dbg_tx_lc_sel),
                                  ("rx", link.dbg_rx_lc, link.dbg_rx_lc_info)]:
            lc_info = Signal(11)
            self.comb += lc_info.eq(info)
            self.sync += If(self.enable & valid, Display(f"HOST_LINK {name}_lc %03x", lc_info))

# USB3PIPESim --------------------------------------------------------------------------------------

class USB3PIPESim(SoCMini):
    """Host <-> Device USB3 PHY simulation.

    - with_core:     USB3 Device Core on the Device and scripted Host Link/Protocol Layer model
                     (link initialization, enumeration control transfers, received packets displayed
                     as "HOST_RX"), else PRBS Link-Layer stand-ins with the payload checked on both
                     sides in U0.
    - host_skp:      SKP Ordered Sets inserted by the Host between packets (with_core).
    - host_latency:  Host latency (cycles) between the SETUP ACK and the Data stage request.
    - host_status_gap: Host gap (cycles) between the Data stage ACK TP and the STATUS TP.
    - host_link:     Host Link Layer of the USB3 Core (USB3LinkLayer role="host") on the Host PHY
                     instead of the scripted model (with_core, Gen 1x1): port configuration, then a
                     SETUP DP acknowledged by the Device (USB3HostLinkTest). link_words also applies
                     to the Host.
    - host_pm:       Host LGO_U1/LGO_U2 requests after the enumeration (with_core).
    - host_lpm:      Device Core with LPM, Host U1/U2 entries/exits after the enumeration
                     (with_core).
    - rx_word_shift: RX shift (in 10-bit symbols) of the SerDes models.
    - ppm/ssc:       Host/Device in separate clock domains, the Device clock offset by ppm and/or
                     with SSC. Each SerDes model receives in the partner's (recovered) clock domain.
    - prbs_words:    Words to check on both sides before ending the simulation (without core).
    - prbs_gap_bits: Gaps of 0 to 2**prbs_gap_bits - 1 cycles (Logical Idle) between the PRBS packets.

    Gen 1x2 (lanes=2, PRBS stand-ins on 64-bit link words, see doc/notes/gen2-x2-roadmap.md): the
    PHYs train to U0 through the SuperSpeedPlus Polling (SCD1/SCD2, LBPM), with lane-to-lane skew,
    per lane polarity (Host Lane 1 TX inverted) and SKP Ordered Sets differences:
    - lane_delays:      Lane 0/1 delays (words of 4 symbols) from Host to Device (lanes skew).
    - lane1_word_shift: Lane 1 RX word shift (symbols) of the Device SerDes model.
    - lane_skp:         Extra SKP Ordered Sets (2 Symbols) on the Host Lane 1 then Lane 0 every
                        lane_skp cycles in U0 (per lane SKP differences, 0 = disabled, >= 4096 for
                        the model).
    - lanes_crossed:    Host Lane i on the Device SerDes 1 - i (flipped USB Type-C plug): the Device
                        detects the Configuration Lane (lane_swap) from the Host Polling.LFPS.
    - lanes_tx_inverted: All the lanes TX inverted on both PHYs (as the LiteX Acorn Baseboard Mini SFP
                        lanes: the four RX polarities flipped in Polling.Active).
    - dev_mode:         Device x2 (Gen 1x2), x1 (two lanes, not x2 capable: Gen 1x1 negotiated, single
                        lane fallback on Lane 0) or ss (Gen 1x1 SuperSpeed Device on Lane 0, no
                        SuperSpeedPlus Polling: SuperSpeed fallback of the Host).
    - dev_x2_disable:   Device Gen 1x2 capability disabled at runtime (x2_enable = 0): Gen 1x1
                        negotiated with a Device PHY built x2 capable.
    - with_core:        Host script/Device Core on the USB3PHYX2Link of the PHYs (words pairs, 64-bit
                        Device endpoints): SuperSpeedPlus at Gen 1x2 (dev_mode x2), SuperSpeed at
                        Gen 1x1 on Lane 0 (dev_mode x1, or ss: Device USB3PHY(lanes=1)), enumeration
                        and Bulk transfers (no extra lane SKP).
    - lanes_tx_shift:   Gen 1x2 TX packets of the Host and Device delayed by 1-7 symbols (with_core:
                        packets at any symbol position, on Lane 1 with an odd shift, 6.13.4).

    gen2_capable (lanes=1): Host and Device advertise Gen 2x1 in the SuperSpeedPlus Polling
    (SCD1/SCD2, LBPM), Gen 2 negotiated (training continues at Gen 1 speed).

    dev_u1u2=False (lanes=1): Device USB3PHY without U1/U2 (LGO_U1/LGO_U2 rejected).

    dev_ss (lanes=1, gen2_capable): SuperSpeed Device (Device USB3PHY not SuperSpeedPlus capable:
    no SCD/LBPM), SuperSpeed fallback of the Gen 2 capable Host (7.5.4.3.1).

    dev_pipe_cd (lanes=1, Gen 1/Gen 2): Device USB3PHY with its USB3PIPE/SerDes model in the sys
    clock domain and its LTSSM/Link interface/Core at half the frequency (USB3PHY pipe_cd, as on
    FPGAs where the Core can't run at 125MHz), with 64-bit Link Layer words (link_words=2, or
    128-bit: link_words=4 at Gen 2 with wide raw words). With lanes=2 (PRBS stand-ins): the Device
    lanes logic (and PRBS stand-ins) in the sys clock domain, its LTSSM (and USB3PHYX2Link Link
    side/Core with with_core) at half the frequency.

    gen2 (lanes=1, gen2_capable): SerDes models with Gen 2 raw words, the training continues at
    Gen 2 (Gen2PIPE: TSEQ/TS1/TS2 128b/132b blocks, SDS/Logical Idle) to U0, Link Layer packets
    with the Gen 2 framing in the Data Blocks, SuperSpeedPlus Link Layer (Host script and Device
    Core: 4-bit Header Sequence Numbers, Type 1/Type 2 credits, Transfer Types).
    """
    def __init__(self, phy_dw=None, timer_scale=1, with_core=True, rx_word_shift=0, ppm=0,
        ssc=False, prbs_words=2**16, max_cycles=2**24, host_skp=True, host_latency=256,
        host_status_gap=64, host_pm=False, host_lpm=False, host_itp=False, lanes=1,
        lane_delays=(0, 1), lane1_word_shift=2, lane_skp=4096, prbs_gap_bits=4, dev_mode="x2",
        lanes_crossed=False, lanes_tx_shift=0, lanes_tx_inverted=False, dev_x2_disable=False, gen2_capable=False,
        gen2=False, link_words=1, dev_pipe_cd=False, dev_u1u2=True, dev_ss=False,
        gen2_data_width=None, host_recovery=False, host_hot_reset=0,
        host_burst_out=0, host_burst_len=64, host_burst_stream=0, dev_loopback_depth=512,
        host_lbad_test=False, host_burst_duplex=0, host_burst_duplex_skp=False,
        host_recovery_mid=False, host_recovery_cut=False, dev_link_ppm=None, lane_skp_error=None,
        lane_slip=None, host_warm_reset=None, rx_reset_quiet=0, host_link=False):
        assert lanes in [1, 2]
        assert (not host_link) or (with_core and (lanes == 1) and (not gen2_capable))
        assert (link_words == 1) or (lanes == 1)
        assert (not gen2) or ((lanes == 1) and gen2_capable)
        assert dev_mode in ["x2", "x1", "ss"]
        assert (lanes == 2) or (dev_mode == "x2")
        assert (not lanes_tx_shift) or (with_core and (lanes == 2))
        if with_core and (lanes == 2):
            # Gen 1x2 PHYs with the Host script/Device Core on their USB3PHYX2Link (words pairs):
            # SuperSpeedPlus at Gen 1x2 (dev_mode x2), SuperSpeed at Gen 1x1 on Lane 0 (x1/ss). No
            # extra lane SKP Ordered Sets (the Host script SKP Ordered Sets on Lane 0 in Gen 1x1 only).
            lane_skp = 0
        # Gen 1x2 negotiated: Device x2 capable (dev_mode x2), not disabled at runtime.
        x2_link = (dev_mode == "x2") and not dev_x2_disable
        ssp_x2 = with_core and (lanes == 2) and x2_link # SuperSpeedPlus at Gen 1x2.
        x1 = (lanes == 2) and not x2_link # Gen 1x1 negotiated by the Gen 1x2 Host.
        assert (not dev_ss) or ((lanes == 1) and gen2_capable and (not gen2))
        sys_clk_freq = int(133e6)
        # SerDes models data width: 4 symbols per clock with the core (full PIPE rate, as on
        # hardware) and with 2 lanes, 2 with the PRBS stand-ins.
        if phy_dw is None:
            phy_dw = 40 if (with_core or lanes > 1) else 20

        # Platform.
        platform = Platform()
        self.comb += platform.trace.eq(1)

        # SoC Mini.
        SoCMini.__init__(self, platform, clk_freq=sys_clk_freq)

        # Clock Domains.
        self.crg = CRG(platform.request("sys_clk"))
        if (ppm != 0) or ssc:
            self.cd_host  = ClockDomain()
            self.cd_dev   = ClockDomain()
            self.host_crg = NCOClockGenerator(self.cd_host)
            self.dev_crg  = NCOClockGenerator(self.cd_dev, ppm=ppm, ssc=ssc)
            cds = {"host": "host", "dev": "dev"}
        else:
            cds = {"host": "sys", "dev": "sys"}
        ltssm_cds = dict(cds) # LTSSM/Link clock domains.
        if dev_pipe_cd:
            # Device LTSSM/Link Layer/Core at the Device frequency/2 (dev_link_ppm: from its own
            # phase accumulator with a frequency offset, asynchronous to the Device clock as on
            # hardware: clock domain crossings phases drifting).
            self.cd_dev_link = ClockDomain()
            if dev_link_ppm is not None:
                ratio = 0.5 if cds["dev"] == "sys" else 0.125
                self.dev_link_crg = NCOClockGenerator(self.cd_dev_link,
                    ratio = ratio,
                    ppm   = dev_link_ppm)
            else:
                dev_link_clk = Signal()
                getattr(self.sync, cds["dev"]).__iadd__(dev_link_clk.eq(~dev_link_clk))
                self.comb += [
                    self.cd_dev_link.clk.eq(dev_link_clk),
                    self.cd_dev_link.rst.eq(ResetSignal("sys")),
                ]
            ltssm_cds["dev"] = "dev_link"
            # Words pairs (or quads: --link-words 4, Gen 2 wide words).
            if lanes == 1:
                link_words = max(link_words, 2)

        # USB3 Host (Host = Downstream Port) / Device (Device = Upstream Port).
        phys     = {}
        ltssms   = {}
        serdeses = {}
        checkers = {}
        for name, role, partner in [("host", "host", "dev"), ("dev", "device", "host")]:
            renamer = ClockDomainsRenamer({"sys": cds[name], "tx": cds[name], "rx": cds[partner]})
            ss_dev  = (name == "dev") and (dev_mode == "ss") # Gen 1x1 SuperSpeed Device (Lane 0).
            lanes_n = 1 if ss_dev else lanes
            serdes  = [renamer(USB3SerDesModel(
                phy_dw          = phy_dw,
                rx_word_shift   = lane1_word_shift if (name, lane) == ("dev", 1) else rx_word_shift,
                rx_clock_domain = "rx",
                gen2_capable    = gen2,
                gen2_dw         = gen2_data_width,
                rx_reset_quiet  = rx_reset_quiet)) for lane in range(lanes_n)]
            pipe_cd = "usb3" if (dev_pipe_cd and name == "dev") else None
            if pipe_cd is not None:
                renamer = ClockDomainsRenamer({"sys": ltssm_cds[name], "usb3": cds[name],
                    "tx": cds[name], "rx": cds[partner]})
            link_clk_freq = sys_clk_freq if pipe_cd is None else sys_clk_freq//2
            phy     = renamer(USB3PHY(
                serdes               = serdes[0] if lanes_n == 1 else serdes,
                sys_clk_freq         = link_clk_freq,
                role                 = role,
                timer_scale          = timer_scale,
                with_endianness_swap = (lanes_n == 1) and ((lanes == 1) or with_core),
                lanes                = lanes_n,
                x2_capable           = not ((name == "dev") and (dev_mode == "x1")),
                gen2_capable         = gen2_capable and not (dev_ss and name == "dev"),
                link_words           = link_words if (name == "dev") or host_link else 1,
                pipe_cd              = pipe_cd,
                pipe_clk_freq        = sys_clk_freq,
                with_u1u2            = dev_u1u2 or (name == "host")))
            if lanes_n == 1:
                self.add_module(name=f"{name}_usb3_serdes", module=serdes[0])
            else:
                for lane in range(lanes_n):
                    self.add_module(name=f"{name}_usb3_serdes{lane}", module=serdes[lane])
            self.add_module(name=f"{name}_usb3_phy",    module=phy)
            # Link Layer (Host script/Device Core) on a Gen 1x2 PHY: words pairs (USB3PHYX2Link), the
            # Host script RX buffer for Device bursts (DPPs at two words per cycle, the script takes one).
            link_phy = phy
            if with_core and (lanes_n == 2):
                link_phy = renamer(USB3PHYX2Link(phy,
                    rx_buffer_depth = {"host": 4096, "dev": 512 if pipe_cd else 64}[name],
                    tx_symbol_shift = 0 if pipe_cd else lanes_tx_shift))
                self.add_module(name=f"{name}_usb3_phy_x2", module=link_phy)
            ltssm = phy.ltssm
            if lanes_n == 1:
                # Inverse TX polarity to test RX auto-polarity.
                self.comb += serdes[0].tx_polarity.eq(1)
            else:
                if lanes_tx_inverted:
                    self.comb += [s.tx_polarity.eq(1) for s in serdes]
                else:
                    self.comb += serdes[1].tx_polarity.eq(name == "host") # Per lane polarity (6.13.7).

            if host_link and (name == "host"):
                # Host Link Layer (Downstream Port).
                self.host_usb3_link = host_usb3_link = renamer(USB3LinkLayer(link_phy,
                    sys_clk_freq = link_clk_freq,
                    role         = "host"))
                self.host_model = host_model = renamer(USB3HostLinkTest(host_usb3_link,
                    idle_cycles = int(25e-6*link_clk_freq)))
                self.host_pm_recovery = Signal() # No script directed Recovery.
                self.comb += host_model.enable.eq(ltssm.u0)
            elif with_core and (name == "host"):
                # Scripted host Link/Protocol Layer (link initialization, enumeration).
                # Gen 2: no Gen 1 SKP Ordered Sets/packets offsets in the script (Gen 2 SKP Ordered
                # Sets by the Gen2TX, packets re-aligned by the Gen 2 framing).
                host_model = renamer(USB3HostModel(enumeration_script(
                    skp              = host_skp and not (gen2 or ssp_x2),
                    latency          = host_latency,
                    status_gap       = host_status_gap,
                    pm               = host_pm,
                    lpm              = host_lpm,
                    ssp              = gen2 or ssp_x2,
                    itp              = host_itp,
                    burst_out        = host_burst_out,
                    burst_len        = host_burst_len,
                    burst_stream     = host_burst_stream,
                    lbad_test        = host_lbad_test,
                    burst_duplex     = host_burst_duplex,
                    burst_duplex_skp = host_burst_duplex_skp,
                    recovery_mid     = host_recovery_mid,
                    recovery_cut     = host_recovery_cut).steps))
                self.add_module(name="host_model", module=host_model)
                host_sink, host_source = link_phy.sink, link_phy.source
                if getattr(link_phy, "link_words", 1) == 2:
                    # Script words <-> words pairs.
                    host_pairs = renamer(WordsToPairs())
                    host_words = renamer(PairsToWords())
                    self.add_module(name="host_pairs", module=host_pairs)
                    self.add_module(name="host_words", module=host_words)
                    self.comb += [
                        host_pairs.source.connect(link_phy.sink),
                        link_phy.source.connect(host_words.sink),
                    ]
                    host_sink, host_source = host_pairs.sink, host_words.source
                # Script running in U0, kept running through U1/U2 and the Recovery to U0 that
                # follows.
                host_ux = Signal()
                sync    = getattr(self.sync, cds[name])
                sync   += If(ltssm.u1 | ltssm.u2, host_ux.eq(1)).Elif(ltssm.u0, host_ux.eq(0))
                # Script directed Recovery (PM_RECOVERY): kept running until back in U0.
                host_rec      = Signal()
                host_rec_left = Signal()
                sync += [
                    If(pm_flag(host_model.pm, PM_RECOVERY),
                        host_rec.eq(1),
                        host_rec_left.eq(0),
                    ).Elif(host_rec & ~ltssm.u0,
                        host_rec_left.eq(1),
                    ).Elif(host_rec & host_rec_left & ltssm.u0,
                        host_rec.eq(0),
                    ),
                ]
                self.host_pm_recovery = pm_flag(host_model.pm, PM_RECOVERY)
                self.comb += [
                    host_source.connect(host_model.sink),
                    host_model.source.connect(host_sink),
                    host_model.enable.eq(ltssm.u0 | ltssm.u1 | ltssm.u2 | host_ux | host_rec |
                        # Script done: not restarted by the Recovery.
                        (host_model.done & int(bool(host_recovery or host_hot_reset)))),
                    host_model.u0.eq(ltssm.u0),
                    ltssm.req_u1.eq(pm_flag(host_model.pm, PM_REQ_U1)),
                    ltssm.req_u2.eq(pm_flag(host_model.pm, PM_REQ_U2)),
                    ltssm.lau.eq(pm_flag(host_model.pm, PM_LAU)),
                    ltssm.exit_u1_req.eq(pm_flag(host_model.pm, PM_EXIT_U1)),
                    ltssm.exit_u2_req.eq(pm_flag(host_model.pm, PM_EXIT_U2)),
                    serdes[0].tx_skp.eq(host_model.skp),
                ]
            elif with_core:
                # USB3 Device Core, Bulk loopback: EP2 OUT -> EP1 IN.
                dw   = 32*getattr(link_phy, "link_words", link_words)
                core = renamer(USB3DeviceCore(link_phy, link_clk_freq,
                    descriptors = bulk_descriptors(max_burst=8),
                    endpoints   = [
                        USB3BulkIN(ept=1,  max_burst=8, data_width=dw),
                        USB3BulkOUT(ept=2, max_burst=8, data_width=dw)],
                    with_lpm    = host_lpm))
                self.add_module(name=f"{name}_usb3_core", module=core)
                loopback = renamer(stream.SyncFIFO(endpoint_layout(dw), dev_loopback_depth,
                    buffered=True))
                self.add_module(name=f"{name}_loopback", module=loopback)
                self.comb += [
                    core.endpoints[1].source.connect(loopback.sink),
                    loopback.source.connect(core.endpoints[0].sink),
                ]
            else:
                # Gen 1x1 negotiated by a Gen 1x2 PHY: 32-bit words on its Lane 0 interface.
                width = 32 if x1 else 32*lanes
                sink, source = (phy.sink_x1, phy.source_x1) if (x1 and lanes_n == 2) else (phy.sink, phy.source)
                # Gen 1x2 lanes in pipe_cd: the PRBS stand-ins on the lanes interface (pipe_cd).
                prbs_renamer = renamer
                prbs_enable  = ltssm.u0
                if (pipe_cd is not None) and (lanes_n == 2):
                    prbs_renamer = ClockDomainsRenamer({"sys": cds[name]})
                    prbs_enable  = Signal()
                    self.specials += MultiReg(ltssm.u0, prbs_enable, cds[name])
                generator = prbs_renamer(PRBSPacketGenerator(
                    data_width = width,
                    gap_bits   = prbs_gap_bits))
                checker   = prbs_renamer(PRBSPacketChecker(data_width=width))
                self.add_module(name=f"{name}_prbs_generator", module=generator)
                self.add_module(name=f"{name}_prbs_checker",   module=checker)
                self.comb += [
                    generator.enable.eq(prbs_enable),
                    generator.source.connect(sink),
                    checker.enable.eq(prbs_enable),
                    source.connect(checker.sink),
                ]
                checkers[name] = checker

            # LTSSM lower-layer inputs: no PM activity (link activity from the native core).
            if not (with_core and ((name == "dev") or host_link)):
                self.comb += ltssm.link_activity.eq(1)

            phys[name]     = phy
            ltssms[name]   = ltssm
            serdeses[name] = serdes

        # Connect Host <--> Device.
        if lanes == 1:
            serdeses["host"][0].connect(serdeses["dev"][0])
        else:
            self.add_lanes_connection(serdeses, phys, cds, lane_delays, lane_skp, lanes_crossed,
                lane_skp_error)

        # Simulation Timer.
        timer = Signal(32)
        self.sync += timer.eq(timer + 1)

        # Device Gen 1x2 capability disabled at runtime (x2_enable = 0: Gen 1x1 negotiated with a
        # PHY built Gen 1x2 capable, as the USB3LanesDebug x2_enable control).
        if dev_x2_disable:
            self.comb += phys["dev"].x2_enable.eq(0)

        # Simulation Status.
        for name, ltssm in ltssms.items():
            fsm  = ltssm.fsm
            sync = getattr(self.sync, ltssm_cds[name])
            for state, value in fsm.encoding.items():
                sync += [
                    If(fsm.next_state != fsm.state,
                        If(fsm.next_state == value,
                            Display("[%08d] {} entering {} state".format(
                                {"host": "HOST", "dev": "DEV "}[name], state), timer)
                        )
                    )
                ]
            if hasattr(phys[name], "ssp"):
                self.add_ssp_status(phys[name], name, sync, timer)
            if len(phys[name].pipes) > 1:
                self.add_lanes_status(phys[name], name, sync, timer)
        if lane_slip is not None:
            self.add_lane_slip(serdeses, cds, timer, lane_slip)

        # Host directed Warm Reset (BH_PORT_RESET, as a host port reset) at host_warm_reset.
        if host_warm_reset is not None:
            assert ltssm_cds["host"] == "sys"
            self.comb += phys["host"].ltssm.warm_reset_req.eq(
                (timer >= host_warm_reset) & (timer < host_warm_reset + 16))
            self.sync += If(timer == host_warm_reset,
                Display("[%08d] HOST WARM RESET REQUEST", timer))

        # Simulation End.
        done   = Signal()
        report = Signal()
        if with_core:
            # Host script done (or error), then 2^10 cycles.
            end_timer = WaitTimer(2**10)
            self.submodules += end_timer
            script_end = Signal()
            self.comb += [
                script_end.eq(host_model.done | host_model.error),
                end_timer.wait.eq(script_end),
                done.eq(end_timer.done),
            ]
            # Host directed Recovery: requested by the Host Link Layer with host_link (it drives the
            # LTSSM's directed_recovery).
            host_directed_recovery = phys["host"].ltssm.directed_recovery
            if host_link:
                host_directed_recovery = self.host_usb3_link.dbg_recovery_request
            if (not host_recovery) and (not host_hot_reset) and hasattr(self, "host_pm_recovery"):
                # Script directed Recovery (PM_RECOVERY).
                self.sync += host_directed_recovery.eq(self.host_pm_recovery)
            if host_hot_reset:
                # Host directed to host_hot_reset Hot Resets from U0 once the script is done, each one
                # requested at the U0 entry after the previous one (as a host resetting its port
                # again right after the link came back: the HotReset.Active entries skewed by the
                # Recovery), request held until the Hot Reset or a Polling.Idle.
                host_ltssm = phys["host"].ltssm
                dev_u0     = Signal()
                requesting = Signal()
                hot_reset  = Signal()
                resets     = Signal(8)
                self.specials += MultiReg(phys["dev"].ltssm.u0, dev_u0)
                self.sync += [
                    host_directed_recovery.eq(self.host_pm_recovery),
                    hot_reset.eq(host_ltssm.hot_reset),
                    If(host_model.done & ~requesting & host_ltssm.u0 & (resets < int(host_hot_reset)) &
                        ~host_ltssm.hot_reset,
                        Display("HOST directed to Hot Reset"),
                        requesting.eq(1),
                    ).Elif(requesting & (host_ltssm.hot_reset | host_ltssm.polling_idle),
                        requesting.eq(0),
                    ),
                    If(host_ltssm.hot_reset & ~hot_reset, resets.eq(resets + 1)),
                ]
                # End once both sides are in U0 after the last Hot Reset (the Device Link Layer then
                # requests Recoveries on PENDING_HP_TIMER: the finished host model does not run the
                # Link initialization again after the Hot Reset).
                self.comb += [
                    host_ltssm.hot_reset_req.eq(requesting),
                    end_timer.wait.eq(host_model.error |
                        ((resets >= int(host_hot_reset)) & ~requesting & host_ltssm.u0 & dev_u0)),
                ]
            if host_recovery:
                # Host directed to Recovery from U0 once the script is done, end once both sides are
                # back in U0.
                host_ltssm = phys["host"].ltssm
                dev_u0     = Signal()
                recovered  = Signal()
                requested  = Signal()
                self.specials += MultiReg(phys["dev"].ltssm.u0, dev_u0)
                self.sync += [
                    host_directed_recovery.eq(self.host_pm_recovery),
                    If(host_model.done & ~requested & host_ltssm.u0,
                        Display("HOST directed to Recovery"),
                        host_directed_recovery.eq(1),
                        requested.eq(1),
                    ),
                    If(requested & host_ltssm.recovery, recovered.eq(1)),
                ]
                self.comb += end_timer.wait.eq(host_model.error |
                    (recovered & host_ltssm.u0 & dev_u0))
            # Device Recovery triggers in U0: TS1 received (LTSSM), Link Layer request (cause).
            dev_ltssm = phys["dev"].ltssm
            dev_link  = self.dev_usb3_core.link
            dev_sync  = getattr(self.sync, ltssm_cds["dev"])
            dev_cause = Signal(len(dev_link.dbg_recovery_cause))
            self.comb += dev_cause.eq(dev_link.dbg_recovery_cause)
            dev_sync += [
                If(dev_ltssm.u0 & dev_ltssm.ts_rx_ts1,
                    Display("[%08d] DEV  TS1 received in U0", timer)),
                If(dev_link.dbg_recovery,
                    Display("[%08d] DEV  Link Layer Recovery request (cause %x)", timer,
                        dev_cause)),
            ]
            # Device Header Packets received by the Link Layer (type, Header Sequence Number,
            # checks).
            dev_rx_hp_info = Signal(len(dev_link.dbg_rx_hp_info))
            rx_hp_type, rx_hp_seq = Signal(5), Signal(4)
            rx_hp_ok, rx_hp_accept, rx_hp_seqer = Signal(), Signal(), Signal()
            self.comb += [
                dev_rx_hp_info.eq(dev_link.dbg_rx_hp_info),
                rx_hp_type.eq(dev_rx_hp_info[0:5]),
                rx_hp_seq.eq(dev_rx_hp_info[9:13]),
                rx_hp_ok.eq(dev_rx_hp_info[13]),
                rx_hp_accept.eq(dev_rx_hp_info[14]),
                rx_hp_seqer.eq(dev_rx_hp_info[15]),
            ]
            dev_sync += If(dev_link.dbg_rx_hp,
                Display("[%08d] DEV_HPRX type %x seq %d ok %d accept %d seqer %d", timer,
                    rx_hp_type, rx_hp_seq, rx_hp_ok, rx_hp_accept, rx_hp_seqer))
            tx_hp_seq, tx_hp_type, tx_hp_retry = Signal(4), Signal(5), Signal()
            self.comb += [
                tx_hp_seq.eq(dev_link.dbg_tx_hp_info[0:4]),
                tx_hp_type.eq(dev_link.dbg_tx_hp_info[4:9]),
                tx_hp_retry.eq(dev_link.dbg_tx_hp_info[9]),
            ]
            dev_sync += If(dev_link.dbg_tx_hp,
                Display("[%08d] DEV_HPTXS type %x seq %d retry %d", timer, tx_hp_type, tx_hp_seq,
                    tx_hp_retry))
            rx_lc_info, ack_seq_dbg = Signal(11), Signal(4)
            self.comb += [
                rx_lc_info.eq(dev_link.dbg_rx_lc_info),
                ack_seq_dbg.eq(dev_link.dbg_state[4:8]),
            ]
            dev_sync += If(dev_link.dbg_rx_lc,
                Display("[%08d] DEV_LCRX info %x ack_seq %d", timer, rx_lc_info, ack_seq_dbg))
            # Device Header Packets sent by the Link Layer (host model clock cycles, as HOST_*
            # logs).
            dev_tx_hp_t = Signal()
            dev_sync += If(dev_link.dbg_tx_hp, dev_tx_hp_t.eq(~dev_tx_hp_t))
            dev_tx_hp_s = Signal()
            dev_tx_hp_d = Signal()
            host_cycles = Signal(32)
            self.specials += MultiReg(dev_tx_hp_t, dev_tx_hp_s)
            self.sync += [
                host_cycles.eq(host_cycles + 1),
                dev_tx_hp_d.eq(dev_tx_hp_s),
                If(dev_tx_hp_s != dev_tx_hp_d, Display("DEV_HPTX %d", host_cycles)),
            ]
            self.sync += If(done & ~report,
                If(host_model.error,
                    Display("HOST script error")
                ).Else(
                    Display("HOST script done")
                )
            )
        else:
            # prbs_words checked on both sides.
            self.comb += done.eq(
                (checkers["host"].words >= prbs_words) &
                (checkers["dev"].words  >= prbs_words))
            for name, checker in checkers.items():
                fmt  = "{} PRBS: %d words, %d packets, %d errors".format(name.upper())
                args = [checker.words, checker.packets, checker.errors]
                if lanes > 1:
                    x2 = Signal() # (SuperSpeed Device: 0).
                    self.comb += x2.eq(getattr(phys[name], "x2", 0))
                    fmt  += ", x2: %d"
                    args += [x2]
                self.sync += If((done | (timer >= max_cycles)) & ~report,
                    Display(fmt, *args)
                )
        self.sync += [
            If(done | (timer >= max_cycles),
                report.eq(1),
                If(~done & ~report, Display("[%08d] Simulation timeout", timer))
            ),
            If(report, Finish())
        ]

    def add_lanes_connection(self, serdeses, phys, cds, lane_delays, lane_skp, lanes_crossed=False,
        lane_skp_error=None):
        """Gen 1x2 Host <--> Device lanes connection (Host -> Device lanes delayed), Host Lane i on the
        Device SerDes 1 - i with lanes_crossed (flipped USB Type-C plug).

        lane_skp_error: (cycles, direction, lane): one SKP Symbol error on Host Lane lane (direction
        "h2d": Host -> Device, "d2h": Device -> Host), see add_lane_skp_error."""
        def tx_data(name, lane, tx):
            # Line word of tx, with the SKP Symbol error on the selected lane/direction.
            if lane_skp_error is not None:
                cycles, direction, error_lane = lane_skp_error
                if (name, lane) == ({"h2d": "host", "d2h": "dev"}[direction], error_lane):
                    return self.add_lane_skp_error(tx, cds[name], phys["host"].u0, cycles)
            return tx.data

        self.lane_timer = Signal(32)
        self.sync += self.lane_timer.eq(self.lane_timer + 1)
        for lane in range(2):
            h = serdeses["host"][lane]
            if lane >= len(serdeses["dev"]):
                # Gen 1x1 SuperSpeed Device: no Lane 1 (Host Lane 1 RX in electrical idle).
                self.comb += h.rx_idle.eq(1)
                continue
            d = serdeses["dev"][lane ^ int(lanes_crossed)]
            self.comb += [
                d.tx.connect(h.rx, omit={"data"}),
                h.rx.data.eq(tx_data("dev", lane, d.tx)),
            ]
            h_tx = tx_data("host", lane, h.tx)
            n = lane_delays[lane]
            if n > 0:
                delay = [Signal(len(h.tx.data)) for _ in range(n)]
                sync  = getattr(self.sync, cds["host"])
                sync += delay[0].eq(h_tx)
                for i in range(1, n):
                    sync += delay[i].eq(delay[i-1])
                self.comb += d.rx.data.eq(delay[-1])
            else:
                self.comb += [
                    h.tx.connect(d.rx, omit={"data"}),
                    d.rx.data.eq(h_tx),
                ]
            self.specials += MultiReg(h.tx_idle, d.rx_idle)
            self.specials += MultiReg(d.tx_idle, h.rx_idle)

        # Extra SKP Ordered Sets on a single Host lane at a time -----------------------------------
        # Each lane receives SKP Ordered Sets not present on the other lane (lane-to-lane skew
        # varying by 2 Symbols, per lane SKP removal). The SerDes model holds its TX datapath for
        # the inserted SKP Ordered Sets (1 word every 2 insertions, absorbed by the TX CDC FIFO):
        # they are inserted alternately on Lane 1 and Lane 0 and rarely enough for the TX CDC FIFOs
        # not to fill (the lanes TX must stay in lockstep).
        if lane_skp:
            skp_timer = Signal(32)
            sync = getattr(self.sync, cds["host"])
            sync += [
                serdeses["host"][0].tx_skp.eq(0),
                serdeses["host"][1].tx_skp.eq(0),
                If(phys["host"].u0,
                    skp_timer.eq(skp_timer + 1),
                    If(skp_timer == (lane_skp//2 - 1),
                        serdeses["host"][1].tx_skp.eq(1),
                    ),
                    If(skp_timer == (lane_skp - 1),
                        skp_timer.eq(0),
                        serdeses["host"][0].tx_skp.eq(1),
                    )
                )
            ]

    def add_ssp_status(self, phy, name, sync, timer):
        """SuperSpeedPlus Polling states (with negotiated x2/gen2)."""
        label = {"host": "HOST", "dev": "DEV "}[name]
        phy.ssp.finalize() # Elaborate the FSM to expose its encoding.
        ssp = phy.ssp.fsm
        for state, value in ssp.encoding.items():
            sync += If((ssp.next_state != ssp.state) & (ssp.next_state == value),
                Display("[%08d] {} SSP entering {} state (x2: %d, gen2: %d)".format(label, state),
                    timer, phy.ssp.x2, phy.ssp.gen2)
            )

    def add_lane_slip(self, serdeses, cds, timer, lane_slip):
        """lane_slip: (cycle, lane[, cycle, lane...]): 2 Symbols dropped by the Host lane SerDes RX at
        each cycle (a 16-bit transceiver word lost, 0 ppm: one clock domain)."""
        assert cds["host"] == cds["dev"] == "sys", "--lane-slip: 0 ppm only."
        slips = list(zip(lane_slip[0::2], lane_slip[1::2]))
        for lane in sorted(set(lane for _, lane in slips)):
            cycles = [cycle for cycle, l in slips if l == lane]
            self.comb += serdeses["host"][lane].rx_slip.eq(
                Reduce("OR", [timer == cycle for cycle in cycles]))
        for cycle, lane in slips:
            self.sync += If(timer == cycle,
                Display("[%08d] HOST LANE %d RX SLIP (2 Symbols dropped)", timer, lane))

    def add_lane_skp_error(self, tx, cd, u0, cycles):
        """Line word of tx with one SKP Symbol error (one bit flipped: 8b/10b decode error), on the
        first SKP Symbol sent at least cycles after the U0 entry. The lane's SKP removal then keeps
        one more Symbol than the other lane's: the lanes are no longer deskewed, without any COM
        word in U0 to detect it."""
        # K28.1 (SKP) 10-bit codes (both running disparities, both bit orders).
        codes = [0b0011111001, 0b1100000110, 0b1001111100, 0b0110000011]
        count = Signal(32)
        done  = Signal()
        error = Signal()
        data  = Signal(len(tx.data))
        skp   = Signal(len(tx.data)//10)
        self.comb += data.eq(tx.data)
        for i in range(len(skp)):
            symbol = tx.data[10*i:10*(i + 1)]
            self.comb += [
                skp[i].eq(Reduce("OR", [symbol == code for code in codes])),
                # First SKP Symbol of the word only.
                If(error & skp[i] & ((skp[:i] == 0) if i else 1), data[10*i].eq(~symbol[0])),
            ]
        self.comb += error.eq((count == cycles) & ~done & (skp != 0))
        sync  = getattr(self.sync, cd)
        sync += [
            If(u0 & (count != cycles), count.eq(count + 1)),
            If(error,
                done.eq(1),
                Display("[%08d] LANE SKP SYMBOL ERROR", self.lane_timer),
            ),
        ]
        return data

    def add_lanes_status(self, phy, name, sync, timer):
        """Gen 1x2 status: lanes deskew."""
        label = {"host": "HOST", "dev": "DEV "}[name]
        aligned_d = Signal()
        sync += aligned_d.eq(phy.deskew_aligned)
        sync += If(phy.deskew_aligned & ~aligned_d,
            Display("[%08d] {} lanes deskewed".format(label), timer)
        )
        sync += If(phy.lanes_com_slip,
            Display("[%08d] {} lanes partial COM word (lane shifted since the pairing)".format(label), timer)
        )
        sync += If(phy.lanes_skp_odd,
            Display("[%08d] {} lanes odd SKP run (lane shifted by its SKP removal)".format(label), timer)
        )
        swap_d = Signal()
        sync += swap_d.eq(phy.lane_swap)
        sync += If(phy.lane_swap != swap_d,
            Display("[%08d] {} lanes swap: %d".format(label), timer, phy.lane_swap)
        )

# Build --------------------------------------------------------------------------------------------

def main():
    parser = argparse.ArgumentParser(description="USB3 PIPE Simulation")
    parser.add_argument("--trace",         action="store_true", help="Enable VCD tracing.")
    parser.add_argument("--trace-start",   default=0,           help="Cycle to start VCD tracing.")
    parser.add_argument("--trace-end",     default=-1,          help="Cycle to end VCD tracing.")
    parser.add_argument("--timer-scale",   default=1,           help="LTSSM/LFPS timers scale factor (1 = spec exact).")
    parser.add_argument("--no-core",       action="store_true", help="Replace the USB3 Core with PRBS Link-Layer stand-ins.")
    parser.add_argument("--prbs-words",    default=None,        help="Words to check on both sides (with --no-core, default: 2^16, 2^14 with --lanes 2).")
    parser.add_argument("--rx-word-shift", default=0,           help="SerDes models RX shift (0-3 symbols).")
    parser.add_argument("--ppm",           default=0,           help="Device clock offset vs Host clock (ppm).")
    parser.add_argument("--ssc",           action="store_true", help="Enable SSC (0/-5000ppm down-spread) on the Device clock.")
    parser.add_argument("--max-cycles",    default=2**24,       help="Simulation timeout (sys clock cycles).")
    parser.add_argument("--no-host-skp",   action="store_true", help="No SKP Ordered Sets inserted by the Host model.")
    parser.add_argument("--host-latency",  default=256,         help="Host model latency before the Data stage requests (cycles).")
    parser.add_argument("--host-status-gap", default=64,        help="Host model gap between the Data stage ACK TP and the STATUS TP (cycles).")
    parser.add_argument("--host-link",     action="store_true", help="Host Link Layer of the USB3 Core (Downstream Port) instead of the Host model: port configuration, then a SETUP DP acknowledged by the Device (--link-words also for the Host).")
    parser.add_argument("--host-pm",       action="store_true", help="Host model U1/U2 requests (LGO_U1/LGO_U2) after the enumeration.")
    parser.add_argument("--host-lpm",      action="store_true", help="Device Core with LPM, Host model U1/U2 entries/exits after the enumeration.")
    parser.add_argument("--lanes",         default=1,           help="Lanes (1: Gen 1x1, 2: Gen 1x2 with PRBS Link-Layer stand-ins, or the core with --lanes-core).", choices=["1", "2"])
    parser.add_argument("--lane0-delay",   default=0,           help="Host to Device Lane 0 delay (words, --lanes 2).")
    parser.add_argument("--lane1-delay",   default=1,           help="Host to Device Lane 1 delay (words, --lanes 2).")
    parser.add_argument("--lane1-word-shift", default=2,        help="Device Lane 1 RX word shift (symbols, --lanes 2).")
    parser.add_argument("--dev-mode",      default="x2",          help="Device with --lanes 2: x2 (Gen 1x2), x1 (two lanes, not x2 capable: Gen 1x1 on Lane 0) or ss (Gen 1x1 SuperSpeed Device on Lane 0, no SuperSpeedPlus Polling).")
    parser.add_argument("--lanes-core",    action="store_true", help="--lanes 2: Host script/USB3 Device Core (SuperSpeedPlus at Gen 1x2, or Gen 1x1 with --dev-mode x1/ss) instead of the PRBS stand-ins.")
    parser.add_argument("--lanes-tx-shift", default=0,          help="--lanes 2 --lanes-core: Gen 1x2 TX packets delayed by 1-7 symbols (packets at any symbol position).")
    parser.add_argument("--lanes-crossed", action="store_true",   help="--lanes 2: Host Lane 0/1 on the Device SerDes 1/0 (flipped USB Type-C plug, Device lanes swap).")
    parser.add_argument("--lanes-tx-inverted", action="store_true", help="--lanes 2: All the lanes TX inverted on both PHYs (LiteX Acorn Baseboard Mini SFP lanes).")
    parser.add_argument("--prbs-gap-bits", default=4,           help="Gaps of 0 to 2**N - 1 cycles between the PRBS packets (--no-core/--lanes 2).")
    parser.add_argument("--lane-skp-error", default=None, help="--lanes 2: CYCLES,DIR,LANE: one SKP Symbol error on Host Lane LANE (DIR h2d: Host -> Device, d2h: Device -> Host), CYCLES after the Host U0 entry.")
    parser.add_argument("--lane-skp",      default=4096,        help="Extra Host Lane 1/Lane 0 SKP Ordered Sets period (cycles, 0: disabled, --lanes 2).")
    parser.add_argument("--gen2-capable",  action="store_true", help="Gen 2x1 capability advertised/negotiated in the SuperSpeedPlus Polling (--lanes 1).")
    parser.add_argument("--gen2",          action="store_true", help="Gen 2 training to U0 on raw words (implies --gen2-capable).")
    parser.add_argument("--link-words",    default=1,           help="Device Link Layer words: 1 (32-bit), 2 (64-bit word pairs), 4 (128-bit word quads: --dev-pipe-cd --gen2 --gen2-data-width 80).", choices=["1", "2", "4"])
    parser.add_argument("--host-burst-out", default=0, help="Host model rounds of 4 Bulk OUT DPs sent back to back after the script bulk transfers.")
    parser.add_argument("--host-burst-len", default=64, help="Host model burst DPs payload length (bytes).")
    parser.add_argument("--dev-link-ppm",   default=None, type=float, help="Device Link clock (--dev-pipe-cd) from its own phase accumulator with this frequency offset (asynchronous clock domain crossings).")
    parser.add_argument("--host-recovery-mid",  action="store_true", help="Host model directed Recovery between Bulk OUT DPs (Advertisements on the U0 re-entry), then Bulk OUT/IN.")
    parser.add_argument("--host-recovery-cut",  action="store_true", help="With --host-recovery-mid: the Recovery cuts a Bulk OUT DP (DPP incomplete), sent again after the U0 re-entry.")
    parser.add_argument("--host-burst-duplex", default=0, help="Host model rounds of 4 Bulk OUT DPs streamed during 4 Bulk IN DPs (full duplex).")
    parser.add_argument("--host-burst-duplex-skp", action="store_true", help="With --host-burst-duplex: ACK TP behind each OUT DP, SKP Ordered Sets at the packets boundaries (next packets shifted by 2 symbols).")
    parser.add_argument("--host-burst-stream", default=0, help="Host model Bulk OUT DPs streamed as the device Type 2 credits allow (after the bursts).")
    parser.add_argument("--dev-loopback-depth", default=512, help="Device Bulk loopback FIFO depth (endpoint words).")
    parser.add_argument("--host-lbad-test", action="store_true", help="Host model Bulk OUT burst with a DPH CRC error: device LBAD, LRTY and retransmission.")
    parser.add_argument("--host-hot-reset", default=0, type=int, help="Host directed to N Hot Resets from U0 after the script, each one at the U0 entry after the previous one (back to U0 on both sides).")
    parser.add_argument("--host-recovery", action="store_true", help="Host directed to Recovery from U0 after the script (back to U0 on both sides).")
    parser.add_argument("--dev-x2-disable", action="store_true", help="--lanes 2: Device Gen 1x2 capability disabled at runtime (x2_enable = 0): Gen 1x1 negotiated.")
    parser.add_argument("--host-itp",      action="store_true", help="Host model Isochronous Timestamp Packets between the transfers.")
    parser.add_argument("--dev-pipe-cd",   action="store_true", help="Device LTSSM/Link Layer/Core at half the PIPE frequency (USB3PHY pipe_cd, 64-bit Link Layer words).")
    parser.add_argument("--gen2-data-width", default=None, type=int, help="Gen 2 raw words width of the SerDes models (default: 40, ex: 80 as GW5 GTR12 1:4 at 125MHz).")
    parser.add_argument("--dev-ss",        action="store_true", help="With --gen2-capable: SuperSpeed Device (not SuperSpeedPlus capable), SuperSpeed fallback of the Host.")
    parser.add_argument("--dev-no-u1u2",   action="store_true", help="Device USB3PHY without U1/U2 Link Power Management.")
    parser.add_argument("--host-warm-reset", default=None, type=int, help="CYCLE: Host directed Warm Reset (port reset) at CYCLE.")
    parser.add_argument("--rx-reset-quiet",  default=0,    type=int, help="SerDes models: no RX decode errors for CYCLES after a RX reset (as an Artix7 GTP receiving a Warm Reset LFPS).")
    parser.add_argument("--lane-slip",     default=None, help="--lanes 2, 0 ppm: CYCLE,LANE[,CYCLE,LANE...]: 2 Symbols dropped by the Host Lane LANE SerDes RX at each CYCLE (a 16-bit transceiver word lost).")
    parser.add_argument("--output-dir",    default="build/sim", help="Build directory.")
    args = parser.parse_args()

    sim_config = SimConfig(default_clk="sys_clk")

    lanes      = int(args.lanes)
    with_core  = (not args.no_core) and ((lanes == 1) or args.lanes_core)
    prbs_words = args.prbs_words or {1: 2**16, 2: 2**14}[lanes]

    lane_skp_error = None
    if args.lane_skp_error is not None:
        cycles, direction, lane = args.lane_skp_error.split(",")
        lane_skp_error = (int(cycles), direction, int(lane))

    soc = USB3PIPESim(
        timer_scale           = int(args.timer_scale),
        with_core             = with_core,
        rx_word_shift         = int(args.rx_word_shift),
        ppm                   = float(args.ppm),
        ssc                   = args.ssc,
        prbs_words            = int(prbs_words),
        max_cycles            = int(args.max_cycles),
        host_skp              = not args.no_host_skp,
        host_latency          = int(args.host_latency),
        host_status_gap       = int(args.host_status_gap),
        host_link             = args.host_link,
        host_pm               = args.host_pm,
        host_itp              = args.host_itp,
        host_lpm              = args.host_lpm,
        lanes                 = lanes,
        lane_delays           = (int(args.lane0_delay), int(args.lane1_delay)),
        lane1_word_shift      = int(args.lane1_word_shift),
        lane_skp              = int(args.lane_skp),
        lane_skp_error        = lane_skp_error,
        dev_mode              = args.dev_mode,
        lanes_crossed         = args.lanes_crossed,
        lanes_tx_shift        = int(args.lanes_tx_shift),
        lanes_tx_inverted     = args.lanes_tx_inverted,
        prbs_gap_bits         = int(args.prbs_gap_bits),
        gen2_capable          = args.gen2_capable or args.gen2,
        gen2                  = args.gen2,
        link_words            = int(args.link_words),
        dev_pipe_cd           = args.dev_pipe_cd,
        dev_u1u2              = not args.dev_no_u1u2,
        dev_ss                = args.dev_ss,
        gen2_data_width       = args.gen2_data_width,
        host_recovery         = args.host_recovery,
        host_hot_reset        = args.host_hot_reset,
        dev_x2_disable        = args.dev_x2_disable,
        host_burst_out        = int(args.host_burst_out),
        host_burst_len        = int(args.host_burst_len),
        host_burst_stream     = int(args.host_burst_stream),
        host_burst_duplex     = int(args.host_burst_duplex),
        host_burst_duplex_skp = args.host_burst_duplex_skp,
        host_recovery_mid     = args.host_recovery_mid,
        host_recovery_cut     = args.host_recovery_cut,
        dev_link_ppm          = args.dev_link_ppm,
        dev_loopback_depth    = int(args.dev_loopback_depth),
        host_lbad_test        = args.host_lbad_test,
        lane_slip             = None if args.lane_slip is None else tuple(int(v) for v in args.lane_slip.split(",")),
        host_warm_reset       = args.host_warm_reset,
        rx_reset_quiet        = args.rx_reset_quiet)
    builder = Builder(soc, output_dir=args.output_dir)
    builder.build(sim_config=sim_config,
        # Compiler jobs limited to the CPUs (else one per generated file).
        jobs        = len(os.sched_getaffinity(0)),
        opt_level   = "O0",
        interactive = False,
        trace       = args.trace,
        trace_start = int(args.trace_start),
        trace_end   = int(args.trace_end))

if __name__ == "__main__":
    main()
