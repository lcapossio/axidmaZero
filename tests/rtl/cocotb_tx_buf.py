# axidmaZero - cocotb tests for rtl/axidmaz_tx_buf.v
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""TX packet buffer. A scheduler reserves random packets (metadata, beats);
a read mover model delivers each reserved packet's dense beats in order,
some marked ERR, never ahead of its reservation; a stand-in stream
adapter takes beats with random READY and reports each packet's TLAST
handshake (out_last) some clocks after its END beat.

Checked every clock: the output is the reserved packets in order, beat
for beat (data, NBYTES, END, ERR), with the packet's metadata; with SAF a
packet starts only after its END beat was delivered, and a packet with an
ERR beat never appears and is reported dropped once every earlier packet
has left the stream; without SAF every packet goes out, ERR on its beats;
done is one pulse per packet, in order, done_drop on a dropped one;
rsv_ready within the bounds of the room and packets held; a packet starts
only after the TLAST of the one before; an offered beat stays offered
until taken; idle. flush: no packet starts, every packet not yet offered
is dropped in order, an offered one finishes, also when flush falls in
the middle of a drop; rsv_undo withdraws an untouched reservation.
discard: nothing offered, no done, no reservation, every delivered beat
taken (snk_ready). full_rate: the stream is never kept waiting by the
buffer, with and without a read latency."""

import os
import random
from collections import deque

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer


def seed():
    return int(os.environ.get("AXDZ_SEED", "1"))


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for n in ("rsv_valid", "rsv_beats", "rsv_meta", "snk_valid", "snk_data", "snk_beat", "src_ready",
              "out_last", "flush", "discard", "rsv_undo"):
        getattr(dut, n).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")


class Pkt:
    def __init__(self, idx, meta, beats):
        self.idx, self.meta, self.beats = idx, meta, beats      # beats: [(data, nbytes, err)]
        self.err = any(b[2] for b in beats)
        self.next_in = 0            # beats delivered
        self.next_out = 0           # beats sent
        self.end_t = None           # clock its END beat was delivered
        self.rsv_t = None           # clock it was reserved
        self.offered = False        # its first beat has been offered
        self.flushable = False      # flush seen while it was not offered: may be dropped
        self.dropped = False


class Bench:
    def __init__(self, dut, rng):
        self.dut, self.rng = dut, rng
        self.dwb = 1 << int(dut.DW_LOG2.value)
        self.depth = 1 << int(dut.BUF_LOG2.value)
        self.npkt = 1 << int(dut.PKT_LOG2.value)
        self.saf = int(dut.SAF.value)
        self.reset_state()
        self.seen = {}
        self.knobs()

    def reset_state(self):
        self.offer = None
        self.idx = 0
        self.mover = deque()        # reserved packets with beats still to deliver
        self.order = deque()        # reserved packets not yet resolved (done)
        self.out = deque()          # reserved packets not yet sent or dropped, in order
        self.adapter = deque()      # packets whose END the adapter took, TLAST pending
        self.rsv_beats = 0          # beats reserved since reset
        self.sent_beats = 0
        self.dropped_beats = 0      # beats of packets reported dropped
        self.rsv_pkts = 0
        self.gone_pkts = 0          # packets sent whole or reported dropped
        self.stalled = False        # a beat offered and not taken on the last clock
        self.ret_lag = 0            # beats that left on the last clock: their room returns a clock later
        self.starved = 0           # clocks the stream was ready and offered nothing
        self.t = 0

    def knobs(self, p_rsv=0.5, p_mover=0.7, p_src=0.7, p_out=0.5, p_err=0.0, sizes="mixed", lat=0):
        self.p_rsv, self.p_mover, self.p_src, self.p_out = p_rsv, p_mover, p_src, p_out
        self.p_err, self.sizes, self.lat = p_err, sizes, lat     # lat: clocks from reservation to data

    def count(self, what):
        self.seen[what] = self.seen.get(what, 0) + 1

    def new_packet(self):
        rng, dwb = self.rng, self.dwb
        cap = self.depth * dwb
        if self.sizes == "small":
            n = rng.randint(1, min(cap, 2 * dwb))
        elif self.sizes == "third":
            n = rng.randint(1, max(1, cap // 3))
        elif self.sizes == "big":                   # over half the buffer: at least 2 beats
            n = rng.randint(cap // 2 + 1, cap)
        elif self.sizes == "fit":                   # two packets and the read latency fit
            m = max(1, (self.depth - self.lat - 4) // 2) * dwb
            n = rng.randint(max(1, m // 2), m)
        else:
            n = rng.choice([rng.randint(1, 2 * dwb), rng.randint(1, cap), cap, rng.randint(cap // 2, cap)])
            n = max(1, min(n, cap))
        beats = []
        left = n
        while left:
            nb = min(dwb, left)
            beats.append((self.rng.getrandbits(8 * dwb), nb, rng.random() < self.p_err))
            left -= nb
        p = Pkt(self.idx, rng.getrandbits(32), beats)
        self.idx += 1
        return p

    def drop_pending_beats(self):
        """Delivered beats of packets that will be dropped and are not yet
        reported: the RTL may have returned their room already."""
        return sum(p.next_in for p in self.out if (self.saf and p.err) or p.flushable)

    async def clock(self, quiet=False, discard=False, flush=False, undo=False):
        d, rng = self.dut, self.rng
        if discard and (self.offer is None or len(self.offer.beats) > 1):
            self.offer = Pkt(self.idx, rng.getrandbits(32), [(0, 1, False)])    # never taken
        elif self.offer is None and not quiet:
            self.offer = self.new_packet()
        rsv = self.offer is not None and not undo and rng.random() < self.p_rsv
        d.rsv_undo.value = int(undo)
        if undo:
            assert self.mover and self.mover[-1].next_in == 0, "undo of a reservation with beats delivered"
        d.rsv_valid.value = int(rsv)
        if self.offer is not None:
            d.rsv_beats.value = len(self.offer.beats)
            d.rsv_meta.value = self.offer.meta
        mv = bool(self.mover) and self.t >= self.mover[0].rsv_t + self.lat and \
            rng.random() < (1.0 if discard else self.p_mover)
        d.snk_valid.value = int(mv)
        if mv:
            p = self.mover[0]
            data, nb, err = p.beats[p.next_in]
            end = p.next_in == len(p.beats) - 1
            d.snk_data.value = data
            d.snk_beat.value = nb | (end << 7) | (err << 8) | (rng.getrandbits(16) << 16)
        src_rdy = rng.random() < self.p_src
        d.src_ready.value = int(src_rdy)
        olast = bool(self.adapter) and not discard and rng.random() < self.p_out
        d.out_last.value = int(olast)
        d.flush.value = int(flush)
        d.discard.value = int(discard)
        if flush:
            for q in self.out:
                if not q.offered:
                    q.flushable = True
        await ReadOnly()
        rr = int(d.rsv_ready.value)
        sv = int(d.src_valid.value)
        done = int(d.done.value)
        ddrop = int(d.done_drop.value)
        assert int(d.snk_ready.value) == 1, "snk_ready low"
        # reservation bounds
        held = self.rsv_pkts - self.gone_pkts
        room_lo = self.depth - (self.rsv_beats - self.sent_beats - self.dropped_beats)
        room_hi = room_lo + self.drop_pending_beats()
        if self.offer is not None:
            need = len(self.offer.beats)
            if discard:
                assert not rr, "a reservation taken during discard"
                if rsv and room_lo >= need and held < self.npkt:
                    self.count("disc_rsv")
            elif rr:
                assert room_hi >= need and held < self.npkt, \
                    f"rsv_ready with room <= {room_hi} for {need} beats, {held} packets held"
            else:
                assert room_lo - self.ret_lag < need or held >= self.npkt or self.drop_pending_beats(), \
                    f"rsv_ready low with room {room_lo} for {need} beats, {held} packets held"
                if rsv:
                    self.count("rsv_stall_pkts" if held >= self.npkt else "rsv_stall_room")
        # output
        if discard:
            assert not sv and not done, "offered or done during discard"
        elif self.stalled:
            assert sv, "an offered beat withdrawn"
        if sv:
            assert self.out, "a beat offered with no packet reserved"
            p = self.out[0]
            assert not (self.saf and p.err), f"SAF: packet {p.idx} with an error offered"
            if not p.offered:
                assert not self.adapter, f"packet {p.idx} started before the TLAST of the one before"
                assert not flush, f"packet {p.idx} started during flush"
                p.offered = True
            elif flush and p.next_out == 0:
                self.count("flush_offered")
            data, nb, err = p.beats[p.next_out]
            end = p.next_out == len(p.beats) - 1
            beat = int(d.src_beat.value)
            assert int(d.src_data.value) == data, f"packet {p.idx} beat {p.next_out}: data"
            assert beat == nb | (end << 7) | (err << 8), f"packet {p.idx} beat {p.next_out}: {beat:#x}"
            assert int(d.src_meta.value) == p.meta, f"packet {p.idx}: metadata"
            if self.saf and p.next_out == 0:
                assert p.end_t is not None and p.end_t <= self.t, f"SAF: packet {p.idx} started before its END"
            if err:
                self.count("err_sent")
            if not src_rdy:
                self.count("src_stall")
        elif self.out and not discard:
            p = self.out[0]
            if self.saf and p.next_in and p.end_t is None and not p.next_out:
                self.count("saf_wait")
            if self.saf and p.err and p.end_t is not None and self.adapter:
                self.count("drop_wait")
            if self.adapter and not (self.saf and p.err) and (p.end_t is not None or p.next_in > p.next_out):
                self.count("tlast_wait")
        # done
        expect_done = olast
        if done and ddrop:
            assert not olast, "a drop on the clock of a TLAST"
            q = self.order[0]
            assert ((self.saf and q.err) or q.flushable) and q.end_t is not None, f"packet {q.idx} reported dropped"
            assert q is self.out[0] and not self.adapter and not q.offered, f"packet {q.idx} dropped out of order"
            expect_done = True
            self.count("drop" if self.saf and q.err else "flush_drop")
        assert done == int(expect_done), f"done {done}, TLAST {olast}"
        self.stalled = bool(sv) and not src_rdy and not discard
        self.ret_lag = int(bool(sv) and src_rdy) + int(bool(done and ddrop))
        self.starved += int(src_rdy and not sv and not self.adapter)
        await RisingEdge(d.clk)
        self.t += 1
        if rsv and rr:
            p = self.offer
            self.offer = None
            p.rsv_t = self.t
            self.mover.append(p)
            self.order.append(p)
            self.out.append(p)
            self.rsv_beats += len(p.beats)
            self.rsv_pkts += 1
            if self.depth - (self.rsv_beats - self.sent_beats - self.dropped_beats) == 0:
                self.count("buffer_full")
        if undo:
            p = self.mover.pop()
            assert self.out.pop() is p and self.order.pop() is p
            self.rsv_beats -= len(p.beats)
            self.rsv_pkts -= 1
            self.count("undo")
        if mv:
            p = self.mover[0]
            p.next_in += 1
            if p.next_in == len(p.beats):
                p.end_t = self.t
                self.mover.popleft()
        if sv and src_rdy:
            p = self.out[0]
            p.next_out += 1
            self.sent_beats += 1
            if p.next_out == len(p.beats):
                self.out.popleft()
                self.adapter.append(p)
                self.gone_pkts += 1
                if len(self.out) and self.out[0].next_out == 0 and self.out[0].end_t:
                    self.count("next_ready")
        if olast:
            p = self.adapter.popleft()
            assert self.order.popleft() is p
        if done and ddrop:
            p = self.out.popleft()
            assert self.order.popleft() is p
            p.dropped = True
            self.dropped_beats += len(p.beats)
            self.gone_pkts += 1
        await ReadOnly()
        busy = self.order or self.mover
        assert discard or int(d.idle.value) == int(not busy), f"idle {int(d.idle.value)} with {len(self.order)} packets"
        await Timer(1, unit="ns")

    async def drain(self, limit=20000):
        self.knobs(p_rsv=0.0, p_mover=1.0, p_src=1.0, p_out=1.0, p_err=self.p_err)
        self.offer = None
        for _ in range(limit):
            if not self.order and not self.mover:
                break
            await self.clock(quiet=True)
        assert not self.order and not self.mover, f"did not drain: {len(self.order)} packets"

    async def reset(self):
        d = self.dut
        d.rst_n.value = 0
        for n in ("rsv_valid", "snk_valid", "out_last", "flush", "discard"):
            getattr(d, n).value = 0
        await ClockCycles(d.clk, 2)
        d.rst_n.value = 1
        await RisingEdge(d.clk)
        await Timer(1, unit="ns")
        self.reset_state()


@cocotb.test()
async def random_traffic(dut):
    await setup(dut)
    rng = random.Random(seed())
    b = Bench(dut, rng)
    for _ in range(12):
        b.knobs(p_rsv=rng.choice([0.2, 0.7, 1.0]), p_mover=rng.choice([0.3, 0.8, 1.0]),
                p_src=rng.choice([0.2, 0.7, 1.0]), p_out=rng.choice([0.1, 0.5, 1.0]),
                p_err=rng.choice([0.0, 0.0, 0.02, 0.2]))
        for _ in range(1500):
            await b.clock()
    # small packets: a slow stream fills the packet FIFO, a slow TLAST
    # holds the next packet (no errors: a SAF drop waits for the TLAST)
    for p_src, p_out, p_err in ((0.05, 0.1, 0.1), (1.0, 0.01, 0.0)):
        await b.drain()
        b.knobs(p_rsv=1.0, p_mover=1.0, p_src=p_src, p_out=p_out, p_err=p_err, sizes="small")
        for _ in range(3000):
            await b.clock()
    await b.drain()
    need = ["rsv_stall_room", "src_stall", "buffer_full", "next_ready", "tlast_wait"]
    need += ["saf_wait", "drop", "drop_wait"] if b.saf else ["err_sent"]
    if b.npkt * 2 <= b.depth:
        need.append("rsv_stall_pkts")
    missing = [k for k in need if not b.seen.get(k)]
    dut._log.info(f"packets {b.idx} coverage {dict(sorted(b.seen.items()))}")
    assert not missing, f"not covered: {missing}"


@cocotb.test()
async def discard_mid_traffic(dut):
    """Global reset: discard while packets are stored, on the stream and
    still arriving; then the core reset, and traffic again."""
    await setup(dut)
    rng = random.Random(seed() + 1)
    b = Bench(dut, rng)
    for i in range(6):
        b.knobs(p_err=0.05)
        for _ in range(rng.randint(100, 800)):
            await b.clock()
        if i % 3 == 2:                          # an empty buffer: room for a reservation
            await b.drain()
            b.knobs(p_err=0.05)
        for _ in range(rng.randint(1, 4)):
            await b.clock(discard=True)
        while b.mover:                          # started reads finish into the discard
            await b.clock(discard=True)
        for _ in range(4):
            await b.clock(discard=True)
        await b.reset()
    for _ in range(500):
        await b.clock()
    await b.drain()
    assert b.seen.get("disc_rsv"), "no reservation offered with room during discard"


@cocotb.test()
async def full_rate(dut):
    """After a warm-up the buffer never keeps the stream waiting: every
    clock it is ready and no TLAST is pending takes a beat (a packet starts
    only after the TLAST of the one before). Packets of up to a third of
    the buffer with no read latency; then a read latency of an eighth of
    the buffer with packets of half to all of (buffer - latency) / 2, the
    SAF sizing rule (architecture.md section 9). Without SAF the stream is
    always ready; with SAF it is ready 90 % of the clocks, the reads being
    faster, as in every reference profile (at equal rates a packet longer
    than the one before waits for its own tail). Not checked below 16
    beats, where per-packet latency shows."""
    await setup(dut)
    b = Bench(dut, random.Random(seed() + 2))
    p_src = 0.9 if b.saf else 1.0
    for lat, sizes in ((0, "third"), (max(1, b.depth // 8), "fit")):
        b.knobs(p_rsv=1.0, p_mover=1.0, p_src=p_src, p_out=1.0, p_err=0.0, sizes=sizes, lat=lat)
        for _ in range(2 * b.depth + 200):
            await b.clock()
        t0, n0, s0 = b.t, b.sent_beats, b.starved
        for _ in range(max(2000, 8 * b.depth)):
            await b.clock()
        n, clocks, starved = b.sent_beats - n0, b.t - t0, b.starved - s0
        dut._log.info(f"latency {lat}: {n} beats in {clocks} clocks, stream kept waiting {starved}")
        if b.depth >= 16:
            assert starved == 0, f"latency {lat}: stream kept waiting {starved} clocks"
        await b.drain()


@cocotb.test()
async def flush_mid_traffic(dut):
    """Queue FAULT: flush while packets are stored, offered, on the stream
    and still arriving, with no new reservations; the youngest reservation,
    its reads not yet issued (a read latency), is sometimes withdrawn.
    Every packet not yet offered is dropped after the earlier TLAST, an
    offered one finishes; then flush ends and traffic resumes, without a
    reset. Some flushes end in the middle of a drop, which still
    finishes."""
    await setup(dut)
    rng = random.Random(seed() + 3)
    b = Bench(dut, rng)
    def unissued():
        y = b.mover[-1] if b.mover else None
        return y is not None and y.next_in == 0 and b.t < y.rsv_t + b.lat

    for _ in range(30):
        # flush on a first beat offered and not taken, with a packet not yet
        # offered, or with the youngest reservation's reads not yet issued
        # (a flush that ends in the middle of a drop needs a stored packet
        # of 2 beats or more not yet offered)
        fall = rng.random() < 0.5               # end the flush in the middle of a drop
        steer = "unoffered" if fall else rng.choice(["stalled", "unoffered", "unissued"])
        b.knobs(p_err=rng.choice([0.0, 0.002]), p_src=rng.choice([0.3, 0.8]), p_out=rng.choice([0.2, 0.7]),
                sizes="big" if fall else rng.choice(["mixed", "small"]),
                lat=30 if steer == "unissued" else rng.choice([0, 5]))
        for _ in range(rng.randint(50, 600)):
            await b.clock()
        for _ in range(2000):
            if steer == "stalled" and b.stalled and b.out[0].next_out == 0:
                break
            if steer == "unoffered" and any(not q.offered for q in b.out):
                break
            if steer == "unissued" and unissued():
                break
            await b.clock()
        b.p_rsv = 0.0
        if unissued() and (steer == "unissued" or rng.random() < 0.5):
            await b.clock(quiet=True, flush=True, undo=True)      # its reads never issued
        doomed = [q for q in b.out if not q.offered]
        for _ in range(20000):
            await b.clock(quiet=True, flush=True)
            if fall and int(dut.drop.value):
                b.count("flush_fall")
                break
            if not b.mover and not any(not q.offered for q in b.out):
                break
        if fall:
            continue
        assert all(q.dropped for q in doomed), "a packet not offered at the flush was sent"
        for _ in range(rng.randint(0, 20)):
            await b.clock(quiet=True, flush=True)
    await b.drain()
    for k in ("flush_drop", "flush_offered", "flush_fall", "undo"):
        assert b.seen.get(k), f"not covered: {k}"
