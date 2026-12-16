#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2019-2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

import unittest

from migen import *

from litex.gen import *

from usb3_pipe.ltssm import USB3LTSSM

from test.model.ltssm import LTSSMTestCase

class TestLTSSM(LTSSMTestCase):
    def test_polling_lfps_requires_minimum_bursts(self):
        def generator(dut):
            yield dut.lfps_rx_polling.eq(1)

            for count in range(20):
                yield dut.lfps_tx_count.eq(count)
                yield
                self.assertEqual((yield dut.ts_tx_tseq), 0)

            yield dut.lfps_tx_count.eq(20)
            seen_rxeq = False
            for _ in range(4):
                yield
                seen_rxeq = seen_rxeq or bool((yield dut.ts_tx_tseq))
            self.assertEqual(seen_rxeq, True)

        dut = USB3LTSSM(sys_clk_freq=int(125e6), with_timers=False)
        run_simulation(dut, generator(dut))

    def test_inverted_ts1_sets_rx_polarity(self):
        def generator(dut):
            yield from self.drive_to_u0(dut, inverted=True)
            self.assertEqual((yield dut.serdes_rx_polarity), 1)
            self.assertEqual((yield dut.rx_ready), 1)
            self.assertEqual((yield dut.tx_ready), 1)

        dut = USB3LTSSM(sys_clk_freq=int(125e6), with_timers=False)
        run_simulation(dut, generator(dut))

    def test_polling_keeps_rx_align(self):
        # The TS1/TS2 receiving Polling states keep the SerDes alignment re-acquisition enabled: a
        # symbol alignment lost or not acquired in Polling.RxEQ is re-acquired on the TS1/TS2
        # instead of failing the training attempt at the 12ms timeout.
        def generator(dut):
            yield dut.lfps_tx_count.eq(20)
            yield dut.lfps_rx_polling.eq(1)
            yield
            yield dut.lfps_tx_count.eq(24)
            yield

            # Polling.RxEQ.
            self.assertEqual((yield from self.wait_for(dut, dut.ts_tx_tseq)), True)
            self.assertEqual((yield dut.serdes_rx_align), 1)
            yield dut.ts_tx_done.eq(1)
            yield
            yield dut.ts_tx_done.eq(0)

            # Polling.Active: TS1 sent, no TS1 received yet.
            self.assertEqual((yield from self.wait_for(dut, dut.ts_tx_ts1)), True)
            for _ in range(8):
                self.assertEqual((yield dut.serdes_rx_align), 1)
                yield
            yield dut.ts_rx_ts1.eq(1)
            yield
            yield dut.ts_rx_ts1.eq(0)
            yield
            yield dut.ts_tx_done.eq(1)
            yield
            yield dut.ts_tx_done.eq(0)

            # Polling.Configuration: TS2 sent, no TS2 received yet.
            self.assertEqual((yield from self.wait_for(dut, dut.ts_tx_ts2)), True)
            for _ in range(8):
                self.assertEqual((yield dut.serdes_rx_align), 1)
                yield

        dut = USB3LTSSM(sys_clk_freq=int(125e6), with_timers=False)
        run_simulation(dut, generator(dut))

    def test_polarity_relearned_after_failed_recovery(self):
        # A link lost in U0 (ex: unplugged) enters Recovery, then re-trains from Polling (here
        # through a Warm Reset) with a new partner/orientation: inverted TS1 must still flip the RX
        # polarity (the Recovery status was kept until U0 and blocked the polarity detection).
        def generator(dut):
            yield from self.drive_to_u0(dut)
            self.assertEqual((yield dut.serdes_rx_polarity), 0)

            # TS1 in U0 -> Recovery.
            yield dut.lfps_rx_polling.eq(0)
            yield dut.ts_rx_ts1.eq(1)
            yield
            yield dut.ts_rx_ts1.eq(0)
            self.assertEqual((yield from self.wait_for(dut, dut.recovery)), True)

            # Warm Reset from the partner -> Polling.
            yield dut.lfps_rx_reset.eq(1)
            for _ in range(8):
                yield
            yield dut.lfps_rx_reset.eq(0)
            self.assertEqual((yield from self.wait_for(dut, dut.exit_to_rx_detect, timeout=1024)), True)
            self.assertEqual((yield from self.wait_for(dut, dut.lfps_tx_polling, timeout=1 << 20)), True)
            self.assertEqual((yield dut.recovery), 0)

            # Re-train with inverted TS1.
            yield from self.drive_to_u0(dut, inverted=True)
            self.assertEqual((yield dut.serdes_rx_polarity), 1)
            self.assertEqual((yield dut.u0), 1)

        dut = USB3LTSSM(sys_clk_freq=int(125e6), with_timers=False)
        run_simulation(dut, generator(dut))

    def test_u0_ignores_spurious_lfps_polling(self):
        def generator(dut):
            yield from self.drive_to_u0(dut)
            yield dut.lfps_rx_polling.eq(0)
            yield
            self.assertEqual((yield dut.u0), 1)

            yield dut.lfps_rx_polling.eq(1)
            for _ in range(4):
                yield
                self.assertEqual((yield dut.u0), 1)
                self.assertEqual((yield dut.rx_ready), 1)
                self.assertEqual((yield dut.tx_ready), 1)

            yield dut.lfps_rx_polling.eq(0)
            for _ in range(4):
                yield
                self.assertEqual((yield dut.u0), 1)

        dut = USB3LTSSM(sys_clk_freq=int(125e6), with_timers=False)
        run_simulation(dut, generator(dut))

    def test_recovery_sequence_returns_to_u0(self):
        def generator(dut):
            yield from self.drive_to_u0(dut)
            yield dut.lfps_rx_polling.eq(0)
            yield

            yield dut.ts_rx_ts1.eq(1)
            yield
            yield dut.ts_rx_ts1.eq(0)

            self.assertEqual((yield from self.wait_for(dut, dut.ts_tx_ts1)), True)
            self.assertEqual((yield dut.u0), 0)
            self.assertEqual((yield dut.recovery), 1)

            yield dut.ts_rx_ts2.eq(1)
            yield
            yield dut.ts_rx_ts2.eq(0)
            yield
            yield dut.ts_tx_done.eq(1)
            yield
            yield dut.ts_tx_done.eq(0)

            self.assertEqual((yield from self.wait_for(dut, dut.ts_tx_ts2)), True)
            yield dut.ts_tx_done.eq(1)
            yield
            yield dut.ts_tx_done.eq(0)

            self.assertEqual((yield from self.wait_for(dut, dut.u0)), True)
            self.assertEqual((yield dut.rx_ready), 1)
            self.assertEqual((yield dut.tx_ready), 1)

        dut = USB3LTSSM(sys_clk_freq=int(125e6), with_timers=False)
        run_simulation(dut, generator(dut))

    def test_exit_to_compliance_latches_request(self):
        def generator(dut):
            for _ in range(365):
                yield

            self.assertEqual((yield dut.exit_to_compliance), 1)
            self.assertEqual((yield dut.lfps_tx_idle), 1)

            yield dut.lfps_rx_polling.eq(1)
            for _ in range(4):
                yield
                self.assertEqual((yield dut.exit_to_compliance), 1)
                self.assertEqual((yield dut.lfps_tx_idle), 1)
                self.assertEqual((yield dut.ts_tx_tseq), 0)

        dut = USB3LTSSM(sys_clk_freq=1000, with_timers=True)
        run_simulation(dut, generator(dut))
