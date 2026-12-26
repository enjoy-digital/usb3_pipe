#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""USB3 Link Layer, Downstream Port (USB3LinkLayer role="host"): link initialization and port
configuration (LMPs), LDN, Header Packets flow control and retries, Recovery, Hot Reset, Link Power
Management requests of the device (Migen simulations, no PHY).

The partner is the Device Link Layer or the Device Core (HostLinkDUT), or a Python model (PyHost,
used as an Upstream Port) for the cases a compliant device does not produce. The packets sent by the
host are compared with packets captured on hardware with an xHCI host, not with the host model."""

import random
import unittest

from migen import *

from litex.gen import *

from usb3_core.common      import LCMD_LBAD, LMP_SUB_SET_LINK_FUNC, LMP_SUB_U2_INACT
from usb3_core.host_model  import *
from usb3_core.link        import USB3LinkLayer
from usb3_core.descriptors import bulk_descriptors

from test.model.host import PyHost
from test.model.link import *
from test.test_host_model import words

SYS_CLK_FREQ = 125e6

# Packets of an xHCI host (hardware captures, see test/test_host_model.py).
XHCI_LDN       = words("fefefef7 802d802d")
XHCI_PORT_CAP  = words("fbfbfbf7 80020000 04000100 00000000 45180010") # Header Sequence Number 0.
XHCI_PORT_CFG  = words("fbfbfbf7 a0020000 00000000 00000000 644301e8") # Header Sequence Number 1.

# Helpers ------------------------------------------------------------------------------------------

def us(t):
    return int(t*1e-6*SYS_CLK_FREQ)

def tp_hp(n, addr=5):
    """Transaction Packet (not interpreted by the Link Layer): n identifies it."""
    return (0x04 | (addr << 25), TP_SUB_ACK | (n << 16), n)

def dph_hp(n, length, addr=5):
    return (0x08 | (addr << 25), (n & 0x1f) | (2 << 8) | (length << 16), 0)

class HostLinkTest(unittest.TestCase):
    """Host Link Layer <-> Device Link Layer/Device Core."""
    def run_link(self, scenario, **kwargs):
        self.dut  = dut  = HostLinkDUT(**kwargs)
        self.host = host = LinkPort(dut.host, dut.host_phy)
        self.dev  = dev  = LinkPort(dut.dev,  dut.dev_phy)
        generators = host.generators()
        # Device Core: its Protocol Layer is on the Link Layer.
        generators += [dev.phy_monitor()] if kwargs.get("with_core") else dev.generators()
        run_simulation(dut, generators + [scenario(dut, host, dev)])

    def wait_configured(self, dut):
        cycles = yield from wait_for(lambda: (yield dut.host.port_configured))
        yield from wait_for(lambda: (yield dut.host.ready) and (yield dut.dev.ready))
        return cycles

    def wait_idle(self, dut):
        """All the Header Packets acknowledged and the credits returned, in both directions."""
        def idle_link():
            for link in [dut.host, dut.dev]:
                state = (yield link.dbg_state)
                tx_seq, ack_seq, send_seq, credits = [(state >> o) & m
                    for o, m in [(0, 0xf), (4, 0xf), (8, 0xf), (12, 0x7)]]
                if not (tx_seq == ack_seq == send_seq and credits == 4 and (yield link.ready)):
                    return False
            return True
        yield from wait_for(idle_link)

    def check_no_error(self, dut, recovery=0, lbad=(0, 0)):
        self.assertEqual((yield dut.host.port_configured),   1)
        self.assertEqual((yield dut.host.port_config_error), 0)
        for link, n in zip([dut.host, dut.dev], lbad):
            self.assertEqual((yield link.recovery_req), recovery)
            self.assertEqual((yield link.rx_lbad),      n)

# Host Link Layer <-> Device -----------------------------------------------------------------------

class TestCoreLinkHost(HostLinkTest):
    def device_core_test(self, link_words):
        # Both sides ready, port configured within tPortConfiguration, then a control transfer:
        # GET_DESCRIPTOR(Device).
        descriptor = bulk_descriptors().device()

        def scenario(dut, host, dev):
            yield from self.wait_configured(dut)
            self.assertLess(host.cycle - host.u0_at[0], us(20))
            self.assertEqual((yield dut.core.ready), 1)
            tps = lambda: [dw1 & 0xf for dw0, dw1, dw2 in host.hps if (dw0 & 0x1f) == 0x04]
            # SETUP stage.
            host.send(0x08, (1 << 15) | (8 << 16),
                payload=setup_packet(0x80, 0x06, 0x0100, 0, len(descriptor)))
            yield from wait_for(lambda: tps() == [TP_SUB_ACK])
            # Data stage.
            host.send(0x04, TP_SUB_ACK | (1 << 16), 1 << 27)
            yield from wait_for(lambda: len(host.dpps) == 1)
            host.send(0x04, TP_SUB_ACK | (1 << 21))
            # Status stage.
            host.send(0x04, TP_SUB_STATUS)
            yield from wait_for(lambda: tps() == [TP_SUB_ACK]*2)
            yield from self.wait_idle(dut)
            yield from self.check_no_error(dut)

        self.run_link(scenario, link_words=link_words, with_core=True)
        self.assertEqual(self.host.dpps, [(descriptor, 1)])
        self.assertEqual(self.host.lmps(), [LMP_SUB_PORT_CAP, LMP_SUB_PORT_CFG])
        self.assertEqual(self.dev.lmps(),  [LMP_SUB_PORT_CAP, LMP_SUB_PORT_CFG_RESP])

    def test_device_core(self):
        self.device_core_test(link_words=1)

    def test_device_core_pairs(self):
        self.device_core_test(link_words=2)

    def header_packets_test(self, link_words):
        # Header Packets and DPPs in both directions at the same time: received once, in order,
        # acknowledged, all the credits returned.
        rng     = random.Random(link_words)
        lengths = [0, 1, 4, 7, 8, 9, 64, 129]
        sent    = {}

        def scenario(dut, host, dev):
            yield from self.wait_configured(dut)
            for name, port in [("host", host), ("dev", dev)]:
                hps, dpps = [], []
                for n in range(24):
                    if rng.random() < 0.4:
                        payload = [rng.randrange(256) for _ in range(rng.choice(lengths))]
                        hps.append(dph_hp(n, len(payload)))
                        dpps.append((payload, 1))
                        port.send(*hps[-1], payload=payload)
                    else:
                        hps.append(tp_hp(n))
                        port.send(*hps[-1])
                sent[name] = (hps, dpps)
            yield from wait_for(lambda: (len(host.hps) == 24) and (len(dev.hps) == 24))
            yield from self.wait_idle(dut)
            yield from self.check_no_error(dut)

        self.run_link(scenario, link_words=link_words)
        self.assertEqual((self.dev.hps,  self.dev.dpps),  sent["host"])
        self.assertEqual((self.host.hps, self.host.dpps), sent["dev"])
        for port in [self.host, self.dev]:
            # LGOOD_n: Advertisement, 2 LMPs and 24 Header Packets. LCRD_x: 4 for the Advertisement.
            lcs = port.link_commands()
            self.assertEqual([lc for lc in lcs if (lc & 0x7f8) == LGOOD(0)],
                [LGOOD((n - 1) % 8) for n in range(1 + 2 + 24)])
            self.assertEqual([lc for lc in lcs if (lc & 0x7fc) == LCRD(0)],
                [LCRD(n % 4) for n in range(4 + 2 + 24)])

    def test_header_packets(self):
        self.header_packets_test(link_words=1)

    def test_header_packets_pairs(self):
        self.header_packets_test(link_words=2)

    def lbad_test(self, link_words):
        # Bit error in a Header Packet, in each direction: LBAD, LRTY, received once, no Recovery.
        hps = [tp_hp(n) for n in range(6)]

        def scenario(dut, host, dev):
            yield from self.wait_configured(dut)
            for n, (tx, rx) in enumerate([(host, dev), (dev, host)]):
                yield from self.wait_idle(dut)
                yield from pulse(dut.cable.corrupt[n])
                for hp in hps:
                    tx.send(*hp)
                yield from wait_for(lambda: len(rx.hps) >= len(hps))
                yield from self.wait_idle(dut)
                self.assertEqual((yield tx.link.tx_retry), 1)
            yield from idle(us(2))
            yield from self.check_no_error(dut, lbad=(1, 1))

        self.run_link(scenario, link_words=link_words)
        for port in [self.host, self.dev]:
            self.assertEqual(port.hps, hps)
            lcs = port.link_commands()
            self.assertEqual((lcs.count(LCMD_LBAD), lcs.count(LRTY())), (1, 1))

    def test_lbad(self):
        self.lbad_test(link_words=1)

    def test_lbad_pairs(self):
        self.lbad_test(link_words=2)

    def recovery_test(self, link_words):
        # Recoveries during Header Packets and DPPs in both directions, at varying points of the
        # packets: Header Packets received once, in order, port configuration kept, no other LMP.
        n   = 40
        hps = {"host": [tp_hp(i) for i in range(n)], "dev": [tp_hp(i) for i in range(n)]}
        rng = random.Random(link_words)
        lost_config = []

        @passive
        def config_monitor(dut):
            yield from wait_for(lambda: (yield dut.host.port_configured))
            while True:
                if not (yield dut.host.port_configured):
                    lost_config.append(1)
                yield

        def scenario(dut, host, dev):
            yield from self.wait_configured(dut)
            for hp in hps["host"]: host.send(*hp)
            for hp in hps["dev"]:  dev.send(*hp)
            for _ in range(4):
                yield from idle(rng.randrange(60, 120))
                yield from wait_for(lambda: (yield dut.host_phy.u0))
                yield from pulse(dut.cable.recovery_req)
            yield from wait_for(lambda: (len(host.hps) >= n) and (len(dev.hps) >= n))
            yield from self.wait_idle(dut)
            yield from self.check_no_error(dut)

        self.dut  = dut  = HostLinkDUT(link_words=link_words)
        self.host = host = LinkPort(dut.host, dut.host_phy)
        self.dev  = dev  = LinkPort(dut.dev,  dut.dev_phy)
        run_simulation(dut, host.generators() + dev.generators() +
            [config_monitor(dut), scenario(dut, host, dev)])
        self.assertEqual(dev.hps,  hps["host"])
        self.assertEqual(host.hps, hps["dev"])
        self.assertEqual(len(host.u0_at), 1 + 4)
        self.assertEqual(lost_config, [])
        self.assertEqual(host.lmps(), [LMP_SUB_PORT_CAP, LMP_SUB_PORT_CFG])
        # Header Sequence Numbers kept: Header Packets first sent with consecutive ones.
        seqs = [seq for i, (*hp, seq) in enumerate(host.header_packets())
            if tuple(hp) not in [tuple(p[:3]) for p in host.header_packets()[:i]]]
        self.assertEqual(seqs, [i % 8 for i in range(2 + n)])

    def test_recovery(self):
        self.recovery_test(link_words=1)

    def test_recovery_pairs(self):
        self.recovery_test(link_words=2)

    def test_recovery_during_port_configuration(self):
        # Recovery at any point of the LMPs exchange: the exchange continues after it (7.5.6.2).
        for delay in range(10, 130, 15):
            with self.subTest(delay=delay):
                def scenario(dut, host, dev):
                    yield from wait_for(lambda: (yield dut.host_phy.u0))
                    yield from idle(delay)
                    yield from pulse(dut.cable.recovery_req)
                    yield from wait_for(lambda: (yield dut.host_phy.recovery) == 0)
                    yield from self.wait_configured(dut)
                    yield from self.wait_idle(dut)
                    yield from self.check_no_error(dut)
                self.run_link(scenario)
                self.assertEqual(len(self.host.u0_at), 2)

    def test_hot_reset(self):
        # Hot Reset (7.4.2, 7.5.12.2): Header Sequence Numbers restarted, LMPs exchanged again with
        # a device that sends its Port Capability again, port configuration unchanged.
        changes = []

        def scenario(dut, host, dev):
            yield from self.wait_configured(dut)
            for n in range(3):
                host.send(*tp_hp(n))
            yield from wait_for(lambda: len(dev.hps) == 3)
            yield from self.wait_idle(dut)
            before = len(host.header_packets())
            self.assertEqual(before, 2 + 3)
            yield from pulse(dut.cable.hot_reset_req)
            yield from wait_for(lambda: (yield dut.host.reset))
            while len(host.header_packets()) < (before + 2):
                changes.append((yield dut.host.port_configured))
                yield
            yield from self.wait_idle(dut)
            host.send(*tp_hp(3))
            yield from wait_for(lambda: len(dev.hps) == 4)
            yield from self.wait_idle(dut)
            yield from self.check_no_error(dut)

        self.run_link(scenario)
        self.assertEqual(set(changes), {1})
        seqs = [seq for *_, seq in self.host.header_packets()]
        self.assertEqual(seqs, [0, 1, 2, 3, 4] + [0, 1, 2])
        self.assertEqual(self.host.lmps(), [LMP_SUB_PORT_CAP, LMP_SUB_PORT_CFG]*2)
        self.assertEqual(self.dev.lmps(),  [LMP_SUB_PORT_CAP, LMP_SUB_PORT_CFG_RESP]*2)

    def test_polling(self):
        # Link trained again (ex: Warm Reset): port configuration cleared, then done again.
        def scenario(dut, host, dev):
            yield from self.wait_configured(dut)
            yield from self.wait_idle(dut)
            yield from pulse(dut.cable.polling_req)
            yield from wait_for(lambda: (yield dut.host.port_configured) == 0, timeout=8)
            yield from self.wait_configured(dut)
            yield from self.wait_idle(dut)
            yield from self.check_no_error(dut)

        self.run_link(scenario)
        self.assertEqual(self.host.lmps(), [LMP_SUB_PORT_CAP, LMP_SUB_PORT_CFG]*2)

    def test_keep_alive(self):
        # Idle link: LDN from the host, LUP from the device, every 10us (tU0LTimeout, 7.5.6.1).
        def scenario(dut, host, dev):
            yield from self.wait_configured(dut)
            yield from self.wait_idle(dut)
            yield from idle(us(45))
            yield from self.check_no_error(dut)

        self.run_link(scenario)
        for port, keep_alive, other in [(self.host, LDN(), LUP()), (self.dev, LUP(), LDN())]:
            lcs = port.link_commands()
            self.assertNotIn(other, lcs)
            self.assertEqual(lcs[-4:], [keep_alive]*4)
            for a, b in zip(port.cycles[-8::2], port.cycles[-6::2]):
                self.assertLessEqual(abs((b - a) - us(10)), 8)

# Host Link Layer <-> Python Partner ---------------------------------------------------------------

class HostDUT(LiteXModule):
    def __init__(self):
        self.phy  = PHYStandIn()
        self.link = USB3LinkLayer(self.phy, SYS_CLK_FREQ, role="host")

class TestCoreLinkHostPartner(unittest.TestCase):
    def run_partner(self, scenario, advertise=True):
        """PyHost as the Upstream Port: Advertisements, Header Packets acknowledged, scenario."""
        self.dut     = dut     = HostDUT()
        self.port    = port    = LinkPort(dut.link, dut.phy)
        self.partner = partner = PyHost(dut.phy)
        if advertise:
            self.advertise()
        run_simulation(dut, [partner.driver(), partner.monitor(), port.rx_monitor(),
            port.phy_monitor(), scenario(dut, port, partner)])

    def advertise(self, lgood=7):
        self.partner.send(link_command(LGOOD(lgood)))
        for x in range(4):
            self.partner.send(link_command(LCRD(x)))

    def configure(self, dut, partner):
        """Port configuration by a device."""
        partner.send_hp(lmp_port_capability_upstream)
        yield from wait_for(lambda: len(partner.hps) == 2)
        partner.send_hp(lmp_port_configuration_response)
        yield from wait_for(lambda: (yield dut.link.port_configured), timeout=200)

    def hot_reset(self, dut, partner):
        """Hot Reset, Advertisements of the device on the U0 re-entry."""
        yield dut.phy.u0.eq(0)
        yield dut.phy.hot_reset.eq(1)
        yield from idle(2)
        partner.hps.clear()
        partner.tx_seq = partner.lcrd = 0
        yield dut.phy.hot_reset.eq(0)
        yield dut.phy.u0.eq(1)
        self.advertise()

    def test_encoding(self):
        # Link initialization and LDN: same packets as an xHCI host, one Port Configuration, only
        # sent after the partner's Port Capability.
        def scenario(dut, port, partner):
            yield from wait_for(lambda: len(partner.hps) == 1)
            yield from idle(200)
            self.assertEqual(len(partner.hps), 1)
            self.assertEqual((yield dut.link.port_configured), 0)
            yield from self.configure(dut, partner)
            yield from idle(us(25))
            self.assertEqual((yield dut.link.port_config_error), 0)

        self.run_partner(scenario)
        sent = self.port.words
        hps  = [sent[i:i + 5] for i, w in enumerate(sent) if w == (0xfbfbfbf7, 0b1111)]
        self.assertEqual(hps, [XHCI_PORT_CAP, XHCI_PORT_CFG])
        self.assertEqual(sent[-4:], XHCI_LDN*2)
        # Advertisement first, never LUP.
        lcs = self.port.link_commands()
        self.assertEqual(lcs[:5], [LGOOD(7)] + [LCRD(x) for x in range(4)])
        self.assertNotIn(LUP(), lcs)

    def port_config_error_test(self, scenario, before=None, after=None):
        """port_config_error set (after to before cycles from the U0 entry), port_configured not
        set, the exchange run again by the next link reset."""
        def full_scenario(dut, port, partner):
            yield from scenario(dut, port, partner)
            yield from wait_for(lambda: (yield dut.link.port_config_error))
            cycles = port.cycle - port.u0_at[0]
            if after  is not None: self.assertGreaterEqual(cycles, after)
            if before is not None: self.assertLessEqual(cycles, before)
            # Sticky.
            partner.send_hp(lmp_port_configuration_response)
            yield from idle(200)
            self.assertEqual((yield dut.link.port_configured),   0)
            self.assertEqual((yield dut.link.port_config_error), 1)
            self.assertEqual((yield dut.phy.u0), 1)
            # Next link reset.
            yield dut.phy.u0.eq(0)
            yield from idle(16)
            yield from pulse(dut.phy.polling_idle)
            self.assertEqual((yield dut.link.port_config_error), 0)
            partner.hps.clear()
            partner.tx_seq = partner.lcrd = 0
            yield dut.phy.u0.eq(1)
            self.advertise()
            yield from self.configure(dut, partner)
            self.assertEqual((yield dut.link.port_config_error), 0)
        self.run_partner(full_scenario)

    def test_no_port_configuration_response(self):
        # tPortConfiguration: 20us from the U0 entry (Table 8-36).
        def scenario(dut, port, partner):
            partner.send_hp(lmp_port_capability_upstream)
            yield from wait_for(lambda: len(partner.hps) == 2)
        self.port_config_error_test(scenario, after=us(20), before=us(20) + 8)

    def test_no_port_capability(self):
        def scenario(dut, port, partner):
            yield from wait_for(lambda: len(partner.hps) == 1)
        self.port_config_error_test(scenario, after=us(20), before=us(20) + 8)

    def test_port_configuration_rejected(self):
        def scenario(dut, port, partner):
            partner.send_hp(lmp_port_capability_upstream)
            yield from wait_for(lambda: len(partner.hps) == 2)
            partner.send_hp(lmp_port_configuration_response, accepted=0)
        self.port_config_error_test(scenario, before=us(5))

    def test_port_capability_not_supported(self):
        # Downstream Port only partner (Table 8-8), or partner without 5Gbps.
        for kwargs in [dict(direction=0b01), dict(speed=0)]:
            with self.subTest(**kwargs):
                def scenario(dut, port, partner):
                    partner.send_hp(lmp_port_capability_upstream, **kwargs)
                    yield
                self.port_config_error_test(scenario, before=us(5))

    def test_unexpected_port_configuration_response(self):
        # Response without Port Configuration: ignored.
        def scenario(dut, port, partner):
            partner.send_hp(lmp_port_configuration_response)
            yield from idle(200)
            self.assertEqual((yield dut.link.port_configured), 0)
            yield from self.configure(dut, partner)
        self.run_partner(scenario)

    def test_hot_reset_silent_device(self):
        # Device keeping its port configuration on a Hot Reset without sending its LMPs again
        # (7.4.2): still configured, no error.
        def scenario(dut, port, partner):
            yield from self.configure(dut, partner)
            yield from self.hot_reset(dut, partner)
            yield from idle(us(30))
            self.assertEqual([hp[0:2] for hp in partner.hps],
                [(LMP_SUB_PORT_CAP << 5 | 1 << 9, 0x10004)])
            self.assertEqual((yield dut.link.ready), 1)
            self.assertEqual((yield dut.link.port_configured),   1)
            self.assertEqual((yield dut.link.port_config_error), 0)
            self.assertEqual((yield dut.link.recovery_req),      0)
        self.run_partner(scenario)

    def link_lost_test(self, states):
        """port_configured cleared by the last of the LTSSM states (status signals set in each one)
        and not set again before the next port configuration."""
        def scenario(dut, port, partner):
            yield from self.configure(dut, partner)
            yield dut.phy.u0.eq(0)
            for n, state in enumerate(states):
                for name in state:
                    yield getattr(dut.phy, name).eq(1)
                yield from idle(16)
                self.assertEqual((yield dut.link.port_configured), int(n != (len(states) - 1)))
                self.assertEqual((yield dut.link.port_config_error), 0)
                for name in state:
                    yield getattr(dut.phy, name).eq(0)
            # Rx.Detect/Polling: no status.
            yield from idle(us(30))
            self.assertEqual((yield dut.link.port_configured),   0)
            self.assertEqual((yield dut.link.port_config_error), 0)
            # Device connected again.
            yield from pulse(dut.phy.polling_idle)
            partner.hps.clear()
            partner.tx_seq = partner.lcrd = 0
            yield dut.phy.u0.eq(1)
            self.advertise()
            yield from idle(us(5))
            self.assertEqual((yield dut.link.port_configured), 0)
            yield from self.configure(dut, partner)
            self.assertEqual((yield dut.link.port_config_error), 0)
        self.run_partner(scenario)

    def test_unplug(self):
        # Recovery timeout then eSS.Inactive, with the LTSSM's recovery status still set.
        self.link_lost_test([["recovery"], ["recovery", "ess_inactive"]])

    def test_warm_reset(self):
        # Warm Reset from U0: no status until the next Polling.Idle.
        self.link_lost_test([[]])

    def test_hot_reset_port_configuration(self):
        # Device sending its Port Capability again after a Hot Reset, late (more than 20us in U0):
        # port_configured kept during the exchange, no error once it is completed. Then without its
        # Response: error, 20us after its Port Capability.
        def scenario(dut, port, partner):
            yield from self.configure(dut, partner)
            for response in [True, False]:
                yield from self.hot_reset(dut, partner)
                yield from idle(us(25))
                partner.send_hp(lmp_port_capability_upstream)
                start = port.cycle
                yield from wait_for(lambda: len(partner.hps) == 2)
                yield from idle(us(5))
                self.assertEqual((yield dut.link.port_configured), 1)
                if response:
                    partner.send_hp(lmp_port_configuration_response)
                    yield from idle(us(30))
                    self.assertEqual((yield dut.link.port_configured),   1)
                    self.assertEqual((yield dut.link.port_config_error), 0)
            yield from wait_for(lambda: (yield dut.link.port_config_error))
            self.assertEqual((yield dut.link.port_configured), 0)
            self.assertGreaterEqual(port.cycle - start, us(20))
            self.assertLessEqual(port.cycle    - start, us(20) + 32)
        self.run_partner(scenario)

    def test_lgo_rejected(self):
        # LGO_U1/LGO_U2 (lpm_enable=0) and LGO_U3 (not allowed from an Upstream Port, 7.2.4.2.4)
        # rejected with LXU, not forwarded to the LTSSM. Set Link Function (Force_LinkPM_Accept) and
        # U2 Inactivity Timeout LMPs from the device ignored.
        forwarded = []

        @passive
        def monitor(dut):
            while True:
                for signal in [dut.phy.lgo_u1, dut.phy.lgo_u2, dut.phy.lgo_u3]:
                    if (yield signal):
                        forwarded.append(signal)
                yield

        def lmp(subtype, value, seq):
            return header_packet((subtype << 5) | (value << 9), 0, 0, seq)

        def scenario(dut, port, partner):
            yield from self.configure(dut, partner)
            partner.send_hp(lmp, LMP_SUB_SET_LINK_FUNC, 0b10)
            partner.send_hp(lmp, LMP_SUB_U2_INACT,      0x12)
            yield from idle(100)
            for i, n in enumerate([1, 2, 3]):
                partner.send(link_command(LGO_U(n)))
                yield from wait_for(lambda: partner.lcs.count(LXU()) == (i + 1), timeout=100)
            yield from idle(us(12))
            self.assertEqual((yield dut.phy.u2_timeout), 0)
            self.assertEqual((yield dut.link.ready), 1)
            self.assertEqual((yield dut.link.port_configured), 1)

        self.dut     = dut     = HostDUT()
        self.port    = port    = LinkPort(dut.link, dut.phy)
        self.partner = partner = PyHost(dut.phy)
        self.advertise()
        run_simulation(dut, [partner.driver(), partner.monitor(), port.phy_monitor(), monitor(dut),
            scenario(dut, port, partner)])
        self.assertEqual(forwarded, [])
        self.assertEqual(partner.lcs.count(LXU()), 3)
        self.assertNotIn(LAU(), partner.lcs)

    def test_link_activity(self):
        # tU0RecoveryTimeout of a Downstream Port: received Link Commands only (7.5.6.2).
        pulses = []

        @passive
        def monitor(dut):
            while True:
                pulses.append((yield dut.phy.link_activity))
                yield

        def scenario(dut, port, partner):
            yield from self.configure(dut, partner)
            yield from idle(100)
            partner.send_hp(header_packet, *tp_hp(0))
            start = len(pulses)
            yield from wait_for(lambda: len(port.hps) == 1)
            yield from idle(16)
            self.assertEqual(sum(pulses[start:]), 0)
            partner.send(link_command(LUP()))
            yield from idle(32)
            self.assertEqual(sum(pulses[start:]), 1)

        self.dut     = dut     = HostDUT()
        self.port    = port    = LinkPort(dut.link, dut.phy)
        self.partner = partner = PyHost(dut.phy)
        self.advertise()
        run_simulation(dut, [partner.driver(), partner.monitor(), port.rx_monitor(),
            port.phy_monitor(), monitor(dut), scenario(dut, port, partner)])

    def test_port_state(self):
        def scenario(dut, port, partner):
            yield from self.configure(dut, partner)
            self.assertEqual((yield dut.link.port_state.u0), 1)
            yield dut.phy.u0.eq(0)
            yield dut.phy.ess_inactive.eq(1)
            yield
            self.assertEqual((yield dut.link.port_state.u0), 0)
            self.assertEqual((yield dut.link.port_state.ess_inactive), 1)
        self.run_partner(scenario)

    def test_parameters(self):
        phy = PHYStandIn()
        phy.ssp_capable = True
        with self.assertRaises(AssertionError):
            USB3LinkLayer(phy, SYS_CLK_FREQ, role="host")
        with self.assertRaises(AssertionError):
            USB3LinkLayer(PHYStandIn(), SYS_CLK_FREQ, role="hub")

if __name__ == "__main__":
    unittest.main()
