#
# This file is part of USB3-PIPE project.
#
# Copyright (c) 2026 Florent Kermarrec <florent@enjoy-digital.fr>
# SPDX-License-Identifier: BSD-2-Clause

"""USB3 Bulk Endpoints (USB 3.2 8.10/8.11).

Endpoints buffers are rings of packet slots (Max Packet Size: 1024 bytes), one slot per packet of a
burst (max_burst slots):
- IN : the user writes packets (stream, last: short packet), the endpoint sends them in bursts when
  requested by the host (ACK TP with NumP), keeps them until acknowledged (retries), sets EOB/sends
  NRDY and ERDY (flow control).
- OUT: the Data Packet Payloads are written to the slots as received, the endpoint acknowledges them
  (ACK TP with the next sequence number and the free slots as NumP, retry on errors), the user reads
  the packets (stream, last: end of packet), ERDY sent when slots are freed after a NumP of 0.
"""

from migen import *

from litex.gen import *

from litex.soc.interconnect import stream

from usb3_core.common    import *
from usb3_core.dpp       import DPPReader
from usb3_core.endpoints import USB3Endpoint, MAX_PACKET_SIZE, MAX_PACKET_WORDS
from usb3_core.slots     import USB3PacketSlots, USB3PacketWriter

# Constants ----------------------------------------------------------------------------------------

WR_IDLE_CYCLES = 64 # Bulk IN: writer idle cycles before a last max size packet is sent (burst end).

# USB3 Bulk IN Endpoint ----------------------------------------------------------------------------

class USB3BulkIN(USB3Endpoint):
    """Bulk IN Endpoint (Device -> Host).

    sink: packets to send (data: data_width words, first byte on data[0:8], be: valid bytes, last:
    end of packet), packets longer than 1024 bytes are split.
    flush: drop the buffered packets (and the packet being written), ex: stream restarted. The
    packets already sent (DPHs out) are kept until acknowledged (or retried/reset): the Sequence
    Numbers stay in sync with the host.
    wr_idle_cycles: hold the last full-size packet across writer gaps for up to this many
    system cycles (default 64). Short packets bypass the hold; a stopped writer is eventually
    flushed. A larger value coalesces sparse packets at the cost of full-packet latency.
    """
    def __init__(self, ept, max_burst=8, data_width=32, wr_idle_cycles=WR_IDLE_CYCLES):
        assert max_burst in [2, 4, 8, 16]
        assert isinstance(wr_idle_cycles, int) and wr_idle_cycles >= 1
        USB3Endpoint.__init__(self, ept, direction=1, data_width=data_width)
        self.max_burst = max_burst
        self.sink  = sink = stream.Endpoint(endpoint_layout(data_width))
        self.flush = Signal() # i

        # # #

        n     = max_burst
        pbits = log2_int(n) + 1 # Pointers: one more bit than the slot index (full/empty).

        # Packet Slots -----------------------------------------------------------------------------
        self.slots = slots = USB3PacketSlots(n, data_width)
        lengths = slots.lengths

        ack_ptr = Signal(pbits) # Oldest slot not acknowledged by the host.
        snd_ptr = Signal(pbits) # Next slot to send.
        ack_seq = Signal(5)     # Sequence Number of ack_ptr's packet.
        snd_seq = Signal(5)

        # Writer (user) ----------------------------------------------------------------------------
        # Slots written, freed when acknowledged.
        self.writer = writer = USB3PacketWriter(slots, sink, rd_ptr=ack_ptr, flush=self.flush)
        wr_ptr = writer.ptr # Next slot written by the user.

        # Pointers differences/increments (modulo 2*n: explicit widths, Migen differences signed).
        inflight = Signal(pbits) # Sent, not acknowledged.
        snd_next = Signal(pbits)
        self.comb += [
            inflight.eq(snd_ptr - ack_ptr),
            snd_next.eq(snd_ptr + 1),
            snd_seq.eq(ack_seq + inflight),
        ]

        # Flush: the packets not sent ([snd_ptr, flush_ptr)) are dropped once the sent ones are
        # acknowledged (inflight == 0: Sequence Numbers kept, sending held until then); the packets
        # written after the flush (from flush_ptr) are kept.
        flushing  = Signal()
        flush_ptr = Signal(pbits)
        next_ptr  = Signal(pbits) # Next packet to send (flushed packets skipped).
        self.comb += next_ptr.eq(Mux(flushing, flush_ptr, snd_ptr))

        # Host requests (ACK TP) -------------------------------------------------------------------
        win_seq   = Signal(5, reset_less=True) # Host window: next requested Seq Num...
        win_nump  = Signal(5)                  # ...and number of packets requested from win_seq.
        h = self.hdr
        ack = Signal()
        self.comb += ack.eq(self.hdr_strobe & self.tp_addressed(TP_SUB_ACK))
        acked     = Signal(5)
        acked_ptr = Signal(pbits)
        self.comb += [
            acked.eq(h.tp_seq - ack_seq),
            acked_ptr.eq(ack_ptr + acked),
        ]

        # Flow control (8.10.1/8.10.2): after an EOB DP, a NRDY or a window closed by the host (NumP
        # of 0), an ERDY is sent when data is available and the host requests again. ACK TPs
        # received for packets sent before an EOB (with a NumP still open) do not reopen the window.
        fc_eob   = Signal() # EOB sent: waiting for the acknowledgement of the sent packets.
        fc_data  = Signal() # Waiting for data: ERDY when a packet is available.
        fc_req   = Signal() # ERDY sent: waiting for the host request.
        # Short packet sent: the ACK TPs of the packets sent before it (acked < inflight) are stale
        # (the short packet ends the host transfer), only its ACK TP reopens the window.
        fc_short = Signal()
        fc       = Signal()
        self.comb += fc.eq(fc_eob | fc_data | fc_req)

        # Sending ----------------------------------------------------------------------------------
        avail    = Signal() # Packet available to send.
        in_win   = Signal() # snd_seq in the host window.
        send     = Signal()
        snd_len  = Signal(bits_for(MAX_PACKET_SIZE))
        snd_eob  = Signal()
        snd_last = Signal() # Last written packet.
        # Writer activity: while the user is writing, the last written max size packet is held until
        # the next one is written (burst continued instead of an EOB and a flow control round trip).
        wr_idle  = Signal(max=wr_idle_cycles + 1)
        wr_busy  = Signal()
        self.sync += If(sink.valid, wr_idle.eq(0)).Elif(wr_idle != wr_idle_cycles,
            wr_idle.eq(wr_idle + 1))
        self.comb += [
            wr_busy.eq(sink.valid | (wr_idle != wr_idle_cycles)),
            snd_last.eq(snd_next == wr_ptr),
            avail.eq((snd_ptr != wr_ptr) & ~flushing &
                ~(snd_last & wr_busy & (snd_len == MAX_PACKET_SIZE))),
            in_win.eq(((snd_seq - win_seq) & 0x1f) < win_nump),
            snd_len.eq(lengths[snd_ptr[0:pbits-1]]),
            # EOB: last available packet, window not exhausted and not a short packet (8.6.3).
            snd_eob.eq(snd_last & ((((snd_seq + 1) - win_seq) & 0x1f) < win_nump) &
                (snd_len == MAX_PACKET_SIZE)),
        ]

        # DPP jobs (slots of the DPHs pushed, in order). Dropped on a link reset, with the DPP reader:
        # the Protocol Layer is reset and drops the DPHs it holds, whose DPPs are then never
        # requested. Kept, the jobs of these DPHs would offset the next DPPs (each one read from the
        # slot of an earlier packet) until the next bitstream load.
        self.jobs = jobs = ResetInserter()(stream.SyncFIFO([("slot", slots.sbits)], 2*n))
        self.comb += jobs.reset.eq(self.link_reset)

        # Send candidate (registered: timings): packet to send, its length/EOB/Sequence Number,
        # evaluated on the previous cycle and discarded for one cycle after a change of the state
        # (send, ACK TP, NRDY/ERDY sent, reset/flush). One cycle between DPHs (Header Packets take
        # several cycles to be sent by the Link Layer).
        cand_ok  = Signal()
        cand_len = Signal(bits_for(MAX_PACKET_SIZE))
        cand_eob = Signal()
        cand_seq = Signal(5)
        changed  = Signal()
        self.sync += [
            cand_ok.eq(avail & in_win & ~fc),
            cand_len.eq(snd_len),
            cand_eob.eq(snd_eob),
            cand_seq.eq(snd_seq),
            changed.eq((self.tx_hp.valid & self.tx_hp.ready) | ack | self.reset_seq | self.flush |
                (flushing & (inflight == 0))),
        ]

        # Sent packets not acknowledged by the host (ACK TP expected): U1/U2 entry rejected.
        self.comb += self.pm_busy.eq(inflight != 0)

        nrdy_pending = Signal()
        erdy_pending = Signal()
        self.comb += [
            If(nrdy_pending,
                self.tx_hp.valid.eq(1),
                self.tx_hp.dw0.eq(TYPE_TP),
                self.tx_hp.dw1.eq(tp_dw1(TP_SUB_NRDY, ept=ept, direction=1)),
            ).Elif(erdy_pending,
                self.tx_hp.valid.eq(1),
                self.tx_hp.dw0.eq(TYPE_TP),
                self.tx_hp.dw1.eq(tp_dw1(TP_SUB_ERDY, ept=ept, direction=1, nump=n)),
            ).Elif(cand_ok & ~changed & jobs.sink.ready,
                send.eq(self.tx_hp.ready),
                self.tx_hp.valid.eq(1),
                self.tx_hp.dw0.eq(TYPE_DP),
                self.tx_hp.dw1.eq(dph_dw1(seq=cand_seq, ept=ept, direction=1, length=cand_len,
                    eob=cand_eob)),
                self.tx_hp.dpp.eq(1),
            ),
            jobs.sink.valid.eq(send),
            jobs.sink.slot.eq(snd_ptr[0:pbits-1]),
        ]

        # ACK TPs not reopening the window: ACK TPs of the packets sent before a short packet (its
        # own ACK TP expected), ACK TPs received while an EOB/short packet is sent.
        ack_stale = Signal()
        self.comb += ack_stale.eq((fc_short & (acked != inflight)) |
            (send & (cand_eob | (cand_len != MAX_PACKET_SIZE))))

        self.sync += [
            If(send,
                snd_ptr.eq(snd_ptr + 1),
                If(cand_eob,
                    fc_eob.eq(1),
                    win_nump.eq(0),
                ),
                # A short packet ends the transfer/burst (8.10.2): the host discards the next ones,
                # wait for its ACK TP (new request or NumP=0 and ERDY).
                If(cand_len != MAX_PACKET_SIZE,
                    win_nump.eq(0),
                    fc_short.eq(1),
                ),
            ),
            If(self.tx_hp.valid & self.tx_hp.ready & nrdy_pending, nrdy_pending.eq(0)),
            If(self.tx_hp.valid & self.tx_hp.ready & ~nrdy_pending & erdy_pending,
                erdy_pending.eq(0),
                fc_req.eq(1),
            ),
            # EOB packet (and the previous ones) acknowledged: wait for data.
            If(fc_eob & (inflight == 0),
                fc_eob.eq(0),
                fc_data.eq(1),
            ),
            # Data available: ERDY.
            If(fc_data & ~nrdy_pending & ~erdy_pending & (wr_ptr != next_ptr),
                fc_data.eq(0),
                erdy_pending.eq(1),
            ),
            # ACK TP for a Sequence Number outside of the packets sent (stale, ex: around a stream
            # stop and restart): ignored. Taken (a Retry moved the send pointer to it), the
            # pointers passed the written packets: slots freed while their DPPs were sent.
            If(ack & (acked <= inflight),
                # Acknowledged packets: free slots.
                ack_ptr.eq(acked_ptr),
                ack_seq.eq(h.tp_seq),
                If(h.retry,
                    # Retry: resend from the requested packet (re-requested: flow control exited).
                    snd_ptr.eq(acked_ptr),
                    win_seq.eq(h.tp_seq),
                    win_nump.eq(h.nump),
                    fc_eob.eq(0),
                    fc_data.eq(0),
                    fc_req.eq(0),
                    fc_short.eq(0),
                    erdy_pending.eq(0),
                ).Elif(~fc_eob & ~ack_stale,
                    fc_short.eq(0),
                    win_seq.eq(h.tp_seq),
                    win_nump.eq(h.nump),
                    fc_data.eq(0),
                    fc_req.eq(0),
                    # A pending ERDY (window closed, data available) is cancelled by a host request
                    # received before it is sent (seen at Gen 2 in full duplex: NumP=0 then a new
                    # request right after), else the ERDY was sent and the request (already
                    # received) waited for (transfers stalled until the host retry).
                    erdy_pending.eq(0),
                    If(h.nump == 0,
                        # Window closed by the host (ex: after a short packet, 8.10.2): ERDY when
                        # data is available (the host may also request again on its own).
                        fc_data.eq(1),
                    ).Elif(Mux(flushing,
                        (acked_ptr == snd_ptr) & (flush_ptr == wr_ptr),
                        acked_ptr == wr_ptr),
                        # Request without available packet: NRDY, ERDY when data available.
                        nrdy_pending.eq(1),
                        fc_data.eq(1),
                        win_nump.eq(0),
                    ),
                ),
            ),
            If(self.reset_seq,
                ack_seq.eq(0),
                snd_ptr.eq(ack_ptr),
                win_nump.eq(0),
                fc_eob.eq(0),
                fc_short.eq(0),
                fc_data.eq(0),
                fc_req.eq(0),
                nrdy_pending.eq(0),
                erdy_pending.eq(0),
            ),
            If(self.flush,
                flushing.eq(1),
                flush_ptr.eq(wr_ptr),
            ).Elif(flushing & (inflight == 0),
                flushing.eq(0),
                ack_ptr.eq(flush_ptr),
                snd_ptr.eq(flush_ptr),
            ),
        ]

        # DPP Reader -------------------------------------------------------------------------------
        self.reader = reader = ResetInserter()(DPPReader(slots.rd_port, depth=16))
        self.comb += [
            reader.reset.eq(self.link_reset),
            jobs.source.connect(reader.sink, omit={"slot"}),
            reader.sink.adr.eq(slots.adr(jobs.source.slot)),
            reader.sink.length.eq(lengths[jobs.source.slot]),
            reader.source.connect(self.tx_dpp),
        ]

        # Debug (sending state).
        self.dbg_no_data  = ~avail & ~fc                             # No packet written to send.
        self.dbg_no_win   = avail & ~fc & ~in_win                    # Waiting for a host request.
        self.dbg_fc       = fc                                       # Flow control (EOB/NRDY/ERDY).
        self.dbg_hp_wait  = avail & ~fc & in_win & ~self.tx_hp.ready # Link Layer not ready.
        self.dbg_inflight = inflight

# USB3 Bulk OUT Endpoint ---------------------------------------------------------------------------

class USB3BulkOUT(USB3Endpoint):
    """Bulk OUT Endpoint (Host -> Device).

    source: received packets (data: data_width words, first byte on data[0:8], be: valid bytes,
    last: end of packet). Zero-length packets are dropped, or with_zlp: one word without valid bytes
    (be=0, last: end of transfer marker, ex: CDC-ECM frames of a multiple of the max packet size).
    """
    def __init__(self, ept, max_burst=8, data_width=32, with_zlp=False):
        assert max_burst in [2, 4, 8, 16]
        USB3Endpoint.__init__(self, ept, direction=0, data_width=data_width)
        self.max_burst = max_burst
        self.source = source = stream.Endpoint(endpoint_layout(data_width))

        # # #

        n     = max_burst
        pbits = log2_int(n) + 1

        # Packet Slots -----------------------------------------------------------------------------
        self.slots = slots = USB3PacketSlots(n, data_width)
        words   = slots.words
        wb      = data_width//8 # Bytes per word.
        wr_port = slots.wr_port
        rd_port = slots.rd_port
        lengths = slots.lengths
        valids  = Array(Signal(reset_less=True) for _ in range(n))

        land_ptr   = Signal(pbits) # Next slot to land a DPP.
        decide_ptr = Signal(pbits) # Next landed slot to accept/discard (Protocol Layer, in order).
        rd_ptr     = Signal(pbits) # Next slot read by the user.
        exp_seq    = Signal(5)     # Next expected Sequence Number.
        free       = Signal(pbits) # Slots available to land DPPs.
        occupied   = Signal(pbits)
        decided    = Signal(pbits) # Slots of decided (accepted/discarded) packets not read yet.
        self.comb += [
            occupied.eq(land_ptr - rd_ptr),
            decided.eq(decide_ptr - rd_ptr),
            free.eq(n - occupied),
        ]

        # Landing (DPPs written as received) -------------------------------------------------------
        land_count = Signal(bits_for(words))
        land_bytes = Signal(bits_for(MAX_PACKET_SIZE))
        land_en    = Signal(reset_less=True) # Slot available at the DPP start (latched).
        land_data  = Signal()                # DPP data received.
        landing    = Signal()
        self.comb += [
            If(land_data,
                landing.eq(land_en)
            ).Else(
                landing.eq(free != 0)
            ),
            wr_port.adr.eq(slots.adr(land_ptr[0:pbits-1], land_count)),
            wr_port.dat_w.eq(self.rx_dpp.data),
            wr_port.we.eq(self.rx_dpp.valid & landing & (land_count < words)),
            self.rx_dpp.ready.eq(1),
            self.landed.eq(self.rx_dpp_done & landing),
        ]
        self.sync += [
            If(self.rx_dpp.valid,
                land_data.eq(1),
                If(self.rx_dpp.first,
                    land_en.eq(free != 0),
                    land_count.eq(1),
                    land_bytes.eq(self.rx_dpp.bytes),
                ).Else(
                    land_count.eq(land_count + 1),
                    land_bytes.eq(land_bytes + self.rx_dpp.bytes),
                )
            ),
            If(self.rx_dpp_done,
                land_data.eq(0),
                land_count.eq(0),
                land_bytes.eq(0),
                If(landing,
                    lengths[land_ptr[0:pbits-1]].eq(land_bytes),
                    land_ptr.eq(land_ptr + 1),
                )
            ),
        ]

        # Decision (DPH processed by the Protocol Layer) -------------------------------------------
        h = self.hdr
        dph    = Signal()
        accept = Signal()
        self.comb += [
            dph.eq(self.dp_addressed()),
            accept.eq(self.dpp_ok & self.dpp_landed & (h.dp_seq == exp_seq)),
        ]
        # NumP: packets the host can send after this one: the slots not holding older packets (the
        # packets already landed after this one are counted by the host, NumP decrements by one at
        # most per ACK TP, 8.10.2).
        nump = Signal(5)
        self.comb += nump.eq(n - decided - accept)
        self.comb += [
            self.resp_valid.eq(dph),
            self.resp_dw1.eq(tp_dw1(TP_SUB_ACK, ept=ept, direction=0,
                nump  = nump,
                seq   = Mux(accept, exp_seq + 1, exp_seq),
                retry = ~accept & (h.dp_seq == exp_seq))),
        ]
        need_erdy = Signal()
        self.sync += [
            If(self.hdr_strobe & dph,
                If(self.dpp_landed,
                    valids[decide_ptr[0:pbits-1]].eq(accept),
                    decide_ptr.eq(decide_ptr + 1),
                ),
                If(accept, exp_seq.eq(exp_seq + 1)),
                If(nump == 0, need_erdy.eq(1)),
            ),
            If(self.reset_seq, exp_seq.eq(0)),
        ]

        # ERDY when slots are freed after a NumP of 0.
        self.comb += [
            If(need_erdy & (decided != n) & (free != 0),
                self.tx_hp.valid.eq(1),
                self.tx_hp.dw0.eq(TYPE_TP),
                self.tx_hp.dw1.eq(tp_dw1(TP_SUB_ERDY, ept=ept, direction=0, nump=n - decided)),
            )
        ]
        self.sync += If(self.tx_hp.valid & self.tx_hp.ready, need_erdy.eq(0))

        # Reader (user) ----------------------------------------------------------------------------
        self.fifo = fifo = stream.SyncFIFO(endpoint_layout(data_width), 16)
        rd_count  = Signal(bits_for(words), reset_less=True)
        rd_len    = Signal(bits_for(MAX_PACKET_SIZE))
        rd_words  = Signal(bits_for(words))
        rd_active = Signal()
        rd_valid  = Signal()
        rd_last   = Signal(reset_less=True)
        rd_be     = Signal(wb, reset_less=True)
        rd_issue  = Signal()
        rd_slot   = Signal(pbits - 1)
        zlp_issue = Signal()
        zlp_valid = Signal()
        self.comb += [
            rd_slot.eq(rd_ptr[0:pbits-1]),
            rd_len.eq(lengths[rd_slot]),
            rd_words.eq((rd_len + wb - 1)[log2_int(wb):]),
            rd_port.adr.eq(slots.adr(rd_slot, rd_count)),
            rd_issue.eq(rd_active & (fifo.level < 12)),
            rd_port.re.eq(rd_issue),
            # Zero-length packet: end of transfer marker word (with_zlp).
            zlp_issue.eq(int(with_zlp) & ~rd_active & (rd_ptr != decide_ptr) & valids[rd_slot] &
                (rd_len == 0) & (fifo.level < 12)),
        ]
        self.sync += [
            rd_valid.eq(rd_issue | zlp_issue),
            zlp_valid.eq(zlp_issue),
            rd_last.eq((rd_issue & (rd_count + 1 >= rd_words)) | zlp_issue),
            rd_be.eq(Mux(zlp_issue, 0, Mux(rd_count + 1 >= rd_words,
                bytes_to_be_n(rd_len[:log2_int(wb)], wb), 2**wb - 1))),
            If(~rd_active,
                # Next decided slot: read it (valid, not empty) or skip it.
                If(rd_ptr != decide_ptr,
                    If(valids[rd_slot] & (rd_len != 0),
                        rd_active.eq(1),
                        rd_count.eq(0),
                    ).Elif(~(int(with_zlp) & valids[rd_slot]) | zlp_issue,
                        # Discarded or (with_zlp) zero-length packet marker issued.
                        rd_ptr.eq(rd_ptr + 1),
                    )
                )
            ).Elif(rd_issue,
                rd_count.eq(rd_count + 1),
                If(rd_count + 1 >= rd_words,
                    rd_active.eq(0),
                    rd_ptr.eq(rd_ptr + 1),
                )
            ),
        ]
        self.comb += [
            fifo.sink.valid.eq(rd_valid),
            fifo.sink.data.eq(Mux(zlp_valid, 0, rd_port.dat_r)),
            fifo.sink.last.eq(rd_last),
            fifo.sink.be.eq(rd_be),
            fifo.source.connect(source),
        ]

# USB3 Endpoint Converters -------------------------------------------------------------------------

class USB3EndpointDownConverter(LiteXModule):
    """Endpoint user stream down converter: dw-bit words (64/128-bit Bulk OUT endpoint on a wide Link
    Layer) -> 32-bit words (32-bit functions: MSC, CDC-ACM, ...). Words without valid bytes after
    the last valid one of a packet are not emitted."""
    def __init__(self, dw=64):
        assert dw in [64, 128]
        n = dw//32
        self.sink   = sink   = stream.Endpoint(endpoint_layout(dw)) # i
        self.source = source = stream.Endpoint(endpoint_layout(32)) # o

        # # #

        index = Signal(max=n) # 32-bit word of the dw-bit word.
        more  = Signal()      # More valid bytes after this 32-bit word.
        self.comb += [
            Case(index, {i: [
                source.data.eq(sink.data[32*i:32*(i + 1)]),
                source.be.eq(sink.be[4*i:4*(i + 1)]),
                more.eq(sink.be[4*(i + 1):] != 0) if i < (n - 1) else more.eq(0),
            ] for i in range(n)}),
            source.valid.eq(sink.valid),
            source.last.eq(sink.last & ~more),
            sink.ready.eq(source.ready & ~more),
        ]
        self.sync += If(source.valid & source.ready,
            If(more, index.eq(index + 1)).Else(index.eq(0))
        )

class USB3EndpointUpConverter(LiteXModule):
    """Endpoint user stream up converter: 32-bit words (32-bit functions: MSC, CDC-ACM, ...) ->
    dw-bit words (64/128-bit Bulk IN endpoint on a wide Link Layer). A packet ending in the middle
    of a dw-bit word ends it (upper bytes not valid)."""
    def __init__(self, dw=64):
        assert dw in [64, 128]
        n = dw//32
        self.sink   = sink   = stream.Endpoint(endpoint_layout(32)) # i
        self.source = source = stream.Endpoint(endpoint_layout(dw)) # o

        # # #

        index = Signal(max=n)                                      # Next 32-bit word to fill.
        data  = Array(Signal(32, reset_less=True) for _ in range(n - 1))
        be    = Array(Signal(4) for _ in range(n - 1))
        full  = Signal()
        self.comb += [
            full.eq(sink.last | (index == (n - 1))),
            source.valid.eq(sink.valid & full),
            source.last.eq(sink.last),
            sink.ready.eq(~full | source.ready),
        ]
        # Output word: the stored words, the current one at index, nothing valid after it.
        for i in range(n):
            cur = (index == i)
            if i < (n - 1):
                self.comb += [
                    source.data[32*i:32*(i + 1)].eq(Mux(cur, sink.data, data[i])),
                    source.be[4*i:4*(i + 1)].eq(Mux(cur, sink.be, Mux(index > i, be[i], 0))),
                ]
            else:
                self.comb += [
                    source.data[32*i:32*(i + 1)].eq(sink.data),
                    source.be[4*i:4*(i + 1)].eq(Mux(cur, sink.be, 0)),
                ]
        self.sync += If(sink.valid & sink.ready,
            If(full,
                index.eq(0)
            ).Else(
                data[index].eq(sink.data),
                be[index].eq(sink.be),
                index.eq(index + 1),
            )
        )

def bulk_endpoint_32(module, ep):
    """32-bit user side of a Bulk endpoint (ep itself when 32-bit, else through a converter added to
    module): object with the sink (IN) or source (OUT) 32-bit user stream."""
    if ep.data_width == 32:
        return ep
    if ep.direction == 1:
        conv = USB3EndpointUpConverter(ep.data_width)
        module.comb += conv.source.connect(ep.sink)
    else:
        conv = USB3EndpointDownConverter(ep.data_width)
        module.comb += ep.source.connect(conv.sink)
    module.submodules += conv
    return conv
