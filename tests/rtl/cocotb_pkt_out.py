# axidmaZero - cocotb tests for rtl/axidmaz_pkt_out.v (packet output port)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""The packet output port against a Python unpacker (docs/movers.md section 11).

The bench plays the read mover: dense beats of random packets (partial END
beats, ERR on some beats) with random gaps. The stream sink stalls at
random. Every stream beat is compared with the unpacker: data of the kept
lanes, contiguous TKEEP, TLAST on the last piece of an END beat, TUSER =
ERR. Both handshakes must hold their beat until taken; in discard mode the
port takes every mover beat and offers nothing.
"""

import os
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

HEARTBEAT_NS = 20_000


def seed():
    return int(os.environ.get("AXDZ_SEED", "1"))


class Params:
    def __init__(self, dut):
        self.stb = 1 << int(dut.ST_LOG2.value)
        self.dwb = 1 << int(dut.DW_LOG2.value)


async def heartbeat(dut):
    while True:
        await Timer(HEARTBEAT_NS, unit="ns")
        dut._log.info("heartbeat: sim alive")


def packet_beats(rng, p, max_len=2000):
    """Dense mover beats (data, end, err) of one packet (at least one byte)."""
    k = rng.random()
    n = rng.randrange(1, 3 * p.dwb + 1) if k < 0.4 else rng.randrange(1, max(max_len, 12 * p.dwb) + 1)
    data = rng.randbytes(n)
    beats = [(data[i:i + p.dwb], False, rng.random() < 0.03) for i in range(0, n, p.dwb)]
    d, _, e = beats[-1]
    beats[-1] = (d, True, e)
    return beats


def unpack(beats, stb):
    """Stream beats (data, last, user) of the mover beats."""
    out = []
    for data, end, err in beats:
        pieces = [data[i:i + stb] for i in range(0, len(data), stb)]
        for j, x in enumerate(pieces):
            out.append((x, int(end and j == len(pieces) - 1), int(err)))
    return out


class Bench:
    def __init__(self, dut, p, rng, beats, gap=0.2, ready=0.7):
        self.dut, self.p, self.rng = dut, p, rng
        self.beats, self.gap, self.ready = beats, gap, ready
        self.want = unpack(beats, p.stb)
        self.got, self.sent = [], 0
        self.stop_at = None                         # TREADY held low once this many beats are taken
        self.tasks = [cocotb.start_soon(c) for c in (self.source(), self.sink())]

    def stop(self):
        for task in self.tasks:
            task.cancel()
        self.dut.snk_valid.value = 0
        self.dut.m_axis_tready.value = 0

    async def source(self):
        d, p, rng = self.dut, self.p, self.rng
        shown = False
        while True:
            await RisingEdge(d.clk)
            if shown and int(d.snk_ready.value):
                self.sent += 1
                shown = False
            if shown:
                continue                    # VALID and the beat hold until taken
            if self.sent < len(self.beats) and rng.random() >= self.gap:
                data, end, err = self.beats[self.sent]
                d.snk_data.value = int.from_bytes(data + rng.randbytes(p.dwb - len(data)), "little")
                d.snk_beat.value = len(data) | int(end) << 7 | int(err) << 8 | rng.randrange(1 << 24) << 16
                d.snk_valid.value = 1
                shown = True
            else:
                d.snk_valid.value = 0

    async def sink(self):
        d, p, rng = self.dut, self.p, self.rng
        held = None
        while True:
            await RisingEdge(d.clk)
            v, disc = int(d.m_axis_tvalid.value), int(d.discard.value)
            beat = (int(d.m_axis_tdata.value), int(d.m_axis_tkeep.value), int(d.m_axis_tlast.value),
                    int(d.m_axis_tuser.value))
            if held is not None and not disc:
                assert v and beat == held, "stream beat withdrawn or changed while not taken"
            held = None
            if v and disc:
                raise AssertionError("stream beat offered in discard mode")
            if v and int(d.m_axis_tready.value):
                data, keep, last, user = beat
                n = bin(keep).count("1")
                assert keep == (1 << n) - 1 and n, f"stream beat {len(self.got)}: TKEEP {keep:#x} not contiguous"
                self.got.append((data.to_bytes(p.stb, "little")[:n], last, user))
                i = len(self.got) - 1
                assert i < len(self.want), "stream beat after the last packet"
                assert self.got[i] == self.want[i], f"stream beat {i}: {self.got[i]} != {self.want[i]}"
            elif v:
                held = beat
            stall = self.stop_at is not None and len(self.got) >= self.stop_at
            d.m_axis_tready.value = int(rng.random() < self.ready and not stall)

    async def finish(self, limit=400_000):
        for _ in range(limit):
            await RisingEdge(self.dut.clk)
            if len(self.got) == len(self.want):
                break
        assert self.got == self.want, f"{len(self.got)} of {len(self.want)} stream beats"


async def reset(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    cocotb.start_soon(heartbeat(dut))
    for name in ("snk_valid", "snk_data", "snk_beat", "discard", "m_axis_tready"):
        getattr(dut, name).value = 0                # every input defined before the first edge
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


def packets(rng, p, n, **kw):
    return [b for _ in range(n) for b in packet_beats(rng, p, **kw)]


@cocotb.test()
async def random_traffic(dut):
    """Source gaps and sink stalls."""
    await reset(dut)
    p, rng = Params(dut), random.Random(seed())
    b = Bench(dut, p, rng, packets(rng, p, 200))
    await b.finish()
    dut._log.info(f"{len(b.beats)} mover beats, {len(b.got)} stream beats")


@cocotb.test()
async def full_rate(dut):
    """Ideal source and sink: one stream beat per clock, and one mover beat
    per clock when the stream is as wide as the bus."""
    await reset(dut)
    p, rng = Params(dut), random.Random(seed() + 1)
    b = Bench(dut, p, rng, packets(rng, p, 100), gap=0.0, ready=1.0)
    for _ in range(1000):
        await RisingEdge(dut.clk)
        if b.got:
            break
    n = 0
    while len(b.got) < len(b.want):
        await RisingEdge(dut.clk)
        n += 1
    assert n <= len(b.want) + 2, f"{len(b.want)} stream beats took {n} clocks"
    await b.finish()


@cocotb.test()
async def discard_mode(dut):
    """Discard takes every mover beat, beats in flight included, and offers
    nothing, whether the sink is stalled, toggles TREADY or holds it high
    (TVALID with TREADY would be a transfer); a reset parts the rounds."""
    await reset(dut)
    p = Params(dut)
    for k, ready in enumerate((0.0, 0.5, 1.0)):
        rng = random.Random(seed() + 2 + 10 * k)
        beats = packets(rng, p, 30)
        b = Bench(dut, p, rng, beats, gap=0.1, ready=ready)
        await ClockCycles(dut.clk, 30)
        dut.discard.value = 1
        for _ in range(len(beats) * (p.dwb // p.stb + 2) + 100):
            await RisingEdge(dut.clk)
            if b.sent == len(beats):
                break
        assert b.sent == len(beats), f"TREADY {ready}: discard took {b.sent} of {len(beats)} mover beats"
        await ClockCycles(dut.clk, p.dwb // p.stb + 4)
        assert not int(dut.m_axis_tvalid.value)
        b.stop()
        dut.rst_n.value = 0
        await ClockCycles(dut.clk, 3)
        dut.rst_n.value = 1
        dut.discard.value = 0
        await ClockCycles(dut.clk, 2)


@cocotb.test()
async def valid_without_ready(dut):
    """TVALID does not wait for TREADY (a sink may raise TREADY only after
    seeing TVALID): the sink stops before the first, an inner and the last
    piece of a full mover beat, the first of the next, and the last piece of
    a partial END beat; each is offered with TREADY low, unchanged."""
    await reset(dut)
    p, rng = Params(dut), random.Random(seed() + 3)
    beats = [(rng.randbytes(p.dwb), False, False), (rng.randbytes(p.dwb), False, False),
             (rng.randbytes(p.dwb - 1), True, False)]
    m, n3 = p.dwb // p.stb, len(unpack(beats, p.stb))
    b = Bench(dut, p, rng, beats + packets(rng, p, 5), gap=0.0, ready=1.0)
    for k in sorted({0, m // 2, m - 1, m, 2 * m - 1, n3 - 1}):
        b.stop_at = k
        for _ in range(4 * n3):
            if len(b.got) >= k:
                break
            await RisingEdge(dut.clk)
        await ClockCycles(dut.clk, 10)
        assert len(b.got) == k, f"{len(b.got)} stream beats taken, stall at {k}"
        assert int(dut.m_axis_tvalid.value), f"stream beat {k} not offered without TREADY"
        data, keep = int(dut.m_axis_tdata.value), int(dut.m_axis_tkeep.value)
        n = bin(keep).count("1")
        got = (data.to_bytes(p.stb, "little")[:n], int(dut.m_axis_tlast.value), int(dut.m_axis_tuser.value))
        assert got == b.want[k], f"stream beat {k} offered as {got}, want {b.want[k]}"
    b.stop_at, b.ready = None, 0.7
    await b.finish()


@cocotb.test()
async def reset_in_discard(dut):
    """Global reset order: discard with beats buffered, rst_n while discard
    is still set, both released; fresh traffic then flows with no byte of
    the discarded beats."""
    await reset(dut)
    p, rng = Params(dut), random.Random(seed() + 4)
    b = Bench(dut, p, rng, packets(rng, p, 10), gap=0.0, ready=0.0)
    await ClockCycles(dut.clk, 20)
    dut.discard.value = 1
    await ClockCycles(dut.clk, 2)
    b.stop()
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    dut.discard.value = 0
    await ClockCycles(dut.clk, 2)
    assert not int(dut.m_axis_tvalid.value), "a discarded beat reappeared after reset"
    b = Bench(dut, p, rng, packets(rng, p, 40))
    await b.finish()
