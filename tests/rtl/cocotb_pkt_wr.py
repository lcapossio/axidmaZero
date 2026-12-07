# axidmaZero - cocotb tests: write mover with a packet input port (tests/rtl/axidmaz_tb_pkt_wr.v)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""The packet input port on the real write mover, against WriteMover.

STREAM queue 0 takes its beats from axidmaz_pkt_in, fed with AXI4-Stream
segments; the model gets the same segments as packed words (the Python
packer of cocotb_pkt_in). Every other port uses the write mover bench's
source. The AW and W sequences, the memory, the results and the drop
reports must agree with the model; the model does not know the RX offset,
so its SEG_BYTES for queue 0 are compared less the offset. A flush on the pair
stops queue 0's command wherever it catches it: the bench counts the beats
the mover took and gives the model those, the flush, then the rest.
"""

import random

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge

import cocotb_pkt_in as pk
import cocotb_wr_mover as wm

KEY = (wm.STREAM, 0)


class Stream:
    """AXI4-Stream source of queue 0's segments, with random gaps."""

    def __init__(self, dut, stb, rng, gap=0.2):
        self.dut, self.stb, self.rng, self.gap = dut, stb, rng, gap
        self.beats, self.i = [], 0
        dut.s_axis_tvalid.value = 0
        cocotb.start_soon(self.loop())

    async def loop(self):
        d, rng, shown = self.dut, self.rng, False
        while True:
            await RisingEdge(d.clk)
            if shown and int(d.s_axis_tready.value):
                self.i += 1
                shown = False
            if shown:
                continue
            if self.i < len(self.beats) and rng.random() >= self.gap:
                data, err, last = self.beats[self.i]
                d.s_axis_tdata.value = int.from_bytes(data + rng.randbytes(self.stb - len(data)), "little")
                d.s_axis_tkeep.value = (1 << len(data)) - 1
                d.s_axis_tlast.value = int(last)
                d.s_axis_tuser.value = int(err)
                d.s_axis_tvalid.value = 1
                shown = True
            else:
                d.s_axis_tvalid.value = 0


async def reports(dut, rng, out):
    held = None
    while True:
        await RisingEdge(dut.clk)
        valid = int(dut.drop_valid.value)
        v = int(dut.drop_data.value) if valid else None
        if held is not None:
            assert valid and v == held, "drop report withdrawn or changed while not taken"
        held = v if valid and not int(dut.drop_ready.value) else None
        if valid and int(dut.drop_ready.value):
            out.append({"SEG_BYTES": v & 0xFFFFFFFF, "ERR": v >> 32 & 1, "FLUSHED": v >> 33 & 1})
        dut.drop_ready.value = int(rng.random() < 0.7)


class Takes:
    """Counts the beats the write mover takes from the packet port."""

    def __init__(self, dut):
        self.n = 0
        cocotb.start_soon(self.loop(dut))

    async def loop(self, dut):
        while True:
            await RisingEdge(dut.clk)
            if int(dut.sel.value) and int(dut.pk_valid.value) and int(dut.src_ready.value):
                self.n += 1


class Left:
    """Counts the words that leave the packet port's output register, taken
    or dropped (what left the packer, which SEG_BYTES counts), and the count
    each early drop report was cut at (a word leaving at that edge counts)."""

    def __init__(self, dut):
        self.n, self.cuts = 0, []
        cocotb.start_soon(self.loop(dut))

    async def loop(self, dut):
        u = dut.u_pkt
        while True:
            await RisingEdge(dut.clk)
            take = int(u.o_take.value)
            if int(u.rep_push.value) and int(u.rep_early.value):
                self.cuts.append(self.n + take)
            self.n += take


async def setup(dut, rng, off, stream_gap=0.2, **kw):
    for name in ("s_axis_tvalid", "s_axis_tdata", "s_axis_tkeep", "s_axis_tlast", "s_axis_tuser",
                 "drop_ready"):
        getattr(dut, name).value = 0
    dut.rx_offset.value = off
    dut.accept_drop.value = 1
    await wm.reset(dut)
    b = wm.Bench(dut, rng, **kw)
    stream = Stream(dut, pk.Params(dut).stb, rng, gap=stream_gap)
    got = []
    cocotb.start_soon(reports(dut, rng, got))
    return b, stream, got


async def run(dut, rng, count, off, stream_gap=0.2, keys=None, **kw):
    b, stream, got = await setup(dut, rng, off, stream_gap, **kw)
    pp = pk.Params(dut)

    def feed(key):
        if key == KEY:
            beats, data = pk.make_segment(rng, pp, max_len=1600)
            stream.beats += beats
            b.model.feed(*key, [wm.Beat(w[0], w[2], w[1]) for w in pk.pack(beats, off, pp.dwb)])
        else:
            b.model.feed(*key, wm.random_segment(b.p, rng))

    for _ in range(count):
        key = rng.choice(keys or [KEY, KEY, KEY, (wm.STREAM, 1), (wm.CONTROL, 0)])
        c = wm.random_cmd(b.p, rng, key)
        b.want += b.model.run(c)
        while key in b.model._active:
            feed(key)
            b.want += b.model.run(c)
        b.cmds.append(c)
    for key in list(b.model._dropping):
        feed(key)
    for key, beats in b.model.sources.items():
        if key != KEY:
            b.src.feed(key, beats)
    for c in b.cmds:
        b.sender.put(c)
    await b.wait_results()
    # the last command may stop inside a segment: the rest stays in the port
    want = [r | {"SEG_BYTES": r["SEG_BYTES"] - off} for r in b.model.drops.pop(KEY, [])]
    for _ in range(10_000):
        await RisingEdge(dut.clk)
        if len(got) >= len(want) and not int(dut.dropping.value):
            break
    else:
        raise AssertionError(f"port still dropping, or {len(got)} of {len(want)} drop reports")
    await ClockCycles(dut.clk, 8)
    assert not int(dut.dropping.value), "port dropping with no drop owed"
    assert got == want, f"drop reports of queue 0: {got} != model {want}"
    b.check()
    dut._log.info(f"offset {off}: {len(got)} queue 0 drop reports match the model")


@cocotb.test()
async def random_commands(dut):
    """Mixed queue 0 (packet port), other STREAM and CONTROL commands."""
    rng = random.Random(wm.seed())
    pp = pk.Params(dut)
    await run(dut, rng, 150, pk.offsets(pp)[-1])


@cocotb.test()
async def packet_port_only(dut):
    """Queue 0 only, a middle RX offset, slow stream (cocotb_pkt_in covers
    every offset; one bench per test, as the bench's coroutines run on)."""
    rng = random.Random(wm.seed() + 1)
    pp = pk.Params(dut)
    await run(dut, rng, 100, pk.offsets(pp)[len(pk.offsets(pp)) // 2], stream_gap=0.6, keys=[KEY])


@cocotb.test()
async def full_rate(dut):
    """Ideal stream and slave: the packet port keeps up with the mover."""
    rng = random.Random(wm.seed() + 2)
    await run(dut, rng, 80, 0, stream_gap=0.0, keys=[KEY], src_gap=0.0, res_ready=1.0,
              slave_kw=dict(aw_ready=1.0, w_ready=1.0, latency=(4, 4)))


@cocotb.test()
async def dre_flush_of_held_first_beat(dut):
    p = wm.Params(dut)
    if not p.dre:
        return
    rng = random.Random(wm.seed() + 7)
    b, stream, got = await setup(dut, rng, 0, stream_gap=0.0)
    pp = pk.Params(dut)

    def feed(data):
        seg = pk.fixed_segment(pp, data)
        stream.beats.extend(seg.beats)
        b.model.feed(*KEY, [wm.Beat(w[0], w[2], w[1]) for w in pk.pack(seg.beats, 0, pp.dwb)])

    def move(key, address, n):
        cmd = dict(OP=wm.MOVE, PORT=key[0], QUEUE=key[1], ADDR=address, LEN=n, TAG=len(b.cmds))
        b.want += b.model.run(cmd)
        b.issue(cmd)

    feed(b"abc")
    move(KEY, p.base + 3, 1)
    await b.wait_results()
    assert b.res.results[0]["END"] == 0
    assert int(dut.src_partial.value) & 1
    assert not int(dut.u_pkt.in_seg.value), "source port must still be holding its first beat"

    # Change the mover's selected port. Queue 0 must still recognise
    # the old partial beat when its flush rises.
    control = (wm.CONTROL, 1)
    beats = wm.segment(p, rng, p.dwb)
    b.model.feed(*control, beats)
    b.src.feed(control, beats)
    move(control, p.base + 0x103, p.dwb)
    await b.wait_results()
    b.model.flush = {0}
    b.model.service()
    b.src.set_flush({0})
    await ClockCycles(dut.clk, 12)
    assert not (int(dut.src_partial.value) & 1)
    assert not int(dut.pk_valid.value), "flush did not discard the retained END"
    assert not int(dut.dropping.value)

    b.model.flush.clear()
    b.src.set_flush(set())
    feed(b"xyz")
    move(KEY, p.base + 0x207, p.dwb)
    await b.wait_results()
    assert not got, "flush generated a TRUNC drop report"
    b.check()


@cocotb.test()
async def flush_on_the_pair(dut):
    """Flush at a random point of a queue 0 command (before it starts, while
    it waits or takes beats, inside a TRUNC drop, after it is done): the
    command stops with the bytes taken, queue 0 commands under flush retire
    with BYTES = 0, the port drops the rest of a segment it stopped inside up
    to TLAST and keeps a segment it did not start, an owed drop report goes
    out at the END or early with FLUSHED, and later segments land where the
    model puts them."""
    if wm.Params(dut).dre:
        return  # this scoreboard derives consumption from whole-beat handshakes
    rng = random.Random(wm.seed() + 3)
    pp = pk.Params(dut)
    off = pk.offsets(pp)[-1]
    b, stream, got = await setup(dut, rng, off, stream_gap=0.4)
    m, takes, left = b.model, Takes(dut), Left(dut)
    rest, segs, want, stops = [], [], [], 0     # words not yet given to the model, (bytes, err) per segment
    allw, first = [], []                        # every word, and each segment's first word in it

    def add_segment():
        beats, data = pk.make_segment(rng, pp, max_len=400)
        words = [wm.Beat(w[0], w[2], w[1]) for w in pk.pack(beats, off, pp.dwb)]
        stream.beats += beats
        first.append(len(allw))
        allw.extend(words)
        rest.extend(words)
        segs.append((len(data), int(any(w.err for w in words))))

    def give(n):
        nonlocal rest
        m.feed(*KEY, rest[:n])
        rest = rest[n:]

    def reported(n0):
        r = m.drops.get(KEY, [])[n0:]
        return [x | {"SEG_BYTES": x["SEG_BYTES"] - off} for x in r]

    ends = 0                                    # segments whose END the model has seen
    for _ in range(80):
        add_segment()
        c = wm.random_cmd(b.p, rng, KEY)
        k = rng.random()
        if k < 0.4:                             # a TRUNC end inside the segment, its tail still coming
            c.update(TRUNC=1, LEN=rng.randint(1, max(1, segs[-1][0])))
        elif k < 0.6 and not c["TRUNC"]:        # an end inside a beat: legal, as the flush follows
            c["LEN"] = min(c["LEN"] + rng.randrange(1, pp.dwb), b.p.max_len)
        c["ADDR"] = min(c["ADDR"], b.p.base + wm.MEM_BYTES - c["LEN"]) & ~(pp.dwb - 1)
        t0 = takes.n
        b.issue(c)
        await ClockCycles(dut.clk, rng.randrange(0, 3 * len(rest) + 12))
        b.src.set_flush({0})
        under = [wm.random_cmd(b.p, rng, KEY) for _ in range(rng.randrange(3))]
        for u in under:
            b.issue(u)
        await b.wait_results()
        n = takes.n - t0
        ends += sum(w.end for w in rest[:n])
        give(n)
        n0 = len(m.drops.get(KEY, []))
        b.want += m.run(c)
        for r in reported(n0):                  # TRUNC inside the END beat: due at once
            want.append({"exact": (r["SEG_BYTES"], r["ERR"])})
        n0 = len(m.drops.get(KEY, []))
        m.flush = {0}
        m.service()
        for r in reported(n0):                  # sent early, with what left the packer as bounds
            assert r["FLUSHED"], r
            want.append({"exact": segs[ends], "lo": r["SEG_BYTES"], "seg": ends})
        if KEY in m._active:
            stops += 1
            b.want += m.run(c)
        for u in under:
            b.want += m.run(u)
        if KEY in m._dropping:                  # the port drops the rest of the segment
            k = next(i for i, w in enumerate(rest) if w.end) + 1
            ends += 1
            give(k)
        assert KEY not in m._dropping
        await ClockCycles(dut.clk, rng.randrange(20))
        b.src.set_flush(set())
        m.flush = set()
        m.service()
        for _ in range(20_000):
            await RisingEdge(dut.clk)
            if len(got) == len(want) and not int(dut.dropping.value):
                break
        else:
            raise AssertionError(f"port still dropping, or {len(got)} of {len(want)} drop reports")
    # one more segment and a TRUNC command, flush released
    add_segment()
    c = dict(wm.random_cmd(b.p, rng, KEY), TRUNC=1)
    b.issue(c)
    n0 = len(m.drops.get(KEY, []))
    give(len(rest))
    b.want += m.run(c)
    for r in reported(n0):
        want.append({"exact": (r["SEG_BYTES"], r["ERR"])})
    await b.wait_results()
    for _ in range(20_000):
        await RisingEdge(dut.clk)
        if len(got) == len(want) and not int(dut.dropping.value):
            break
    else:
        raise AssertionError(f"port still dropping, or {len(got)} of {len(want)} drop reports")
    m.drops.pop(KEY, None)
    early = 0
    for i, (g, w) in enumerate(zip(got, want)):
        seg, err, flushed = g["SEG_BYTES"], g["ERR"], g["FLUSHED"]
        if not flushed:
            assert (seg, err) == w["exact"], f"drop report {i}: {g} != {w['exact']}"
            continue
        assert "lo" in w, f"drop report {i}: {g} early with flush released"
        # the words of its segment that had left the packer when it was cut
        cut, s = left.cuts[early], w["seg"]
        end = first[s + 1] if s + 1 < len(first) else len(allw)
        assert first[s] < cut < end, f"drop report {i}: early, cut at word {cut}, segment {first[s]}..{end}"
        part = allw[first[s]:cut]
        exp = (sum(len(x.data) for x in part) - off, int(any(x.err for x in part)))
        assert (seg, err) == exp and w["lo"] <= seg <= w["exact"][0], f"drop report {i}: early {g} != {exp}"
        early += 1
    assert len(got) == len(want), f"{len(got)} drop reports, {len(want)} owed"
    assert early == len(left.cuts), f"{len(left.cuts)} early reports pushed, {early} seen"
    b.check()
    flushed = sum(r["FLUSHED"] for r in b.res.results)
    dut._log.info(f"{len(b.cmds)} commands, {stops} stopped by flush, {flushed} FLUSHED results, "
                  f"{len(want)} drop reports ({early} early)")
    assert stops and early, "flush paths not exercised"
