# axidmaZero - cocotb tests for rtl/axidmaz_pkt_in.v (packet input port)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""The packet input port against a Python packer (docs/movers.md section 11).

An AXI4-Stream source sends segments with random gaps, partial final beats,
empty TLAST beats after data (folded), empty segments and TUSER errors. The
bench plays the write mover: it takes beats at random, ends TRUNC commands
with src_drop, and pulses the queue's flush. Every beat the mover takes is
compared with the packer's words (RX offset zeros, END, ERR); the words a
TRUNC drop or a resynchronisation skips never reach the mover; every drop
report is compared with the segment it covers.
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
        self.rx_offset = int(dut.RX_OFFSET.value)


async def heartbeat(dut):
    while True:
        await Timer(HEARTBEAT_NS, unit="ns")
        dut._log.info("heartbeat: sim alive")


def make_segment(rng, p, max_len=300):
    """Stream beats (data, err, last) of one segment and its payload."""
    k = rng.random()
    if k < 0.08:
        n = 0
    elif k < 0.4:
        n = rng.randrange(1, 3 * p.dwb + 1)
    elif k < 0.6:
        n = max(1, rng.randrange(1, 6) * p.dwb + rng.choice((-p.stb, 0, p.stb)))
    else:
        n = rng.randrange(1, max(max_len, 12 * p.dwb) + 1)
    data = rng.randbytes(n)
    beats = [(data[i:i + p.stb], rng.random() < 0.03, False) for i in range(0, n, p.stb)]
    fold = n and n % p.stb == 0 and rng.random() < 0.3
    if not beats or fold:
        beats.append((b"", rng.random() < 0.2, True))       # empty segment, or a folded TLAST
    else:
        d, _, _ = beats[-1]
        beats[-1] = (d, rng.random() < 0.15, True)
    return beats, data


def pack(beats, off, dwb):
    """The packer: words [data, err, end] of one segment."""
    words, cur, cerr = [], bytearray(off), False
    for data, err, last in beats:
        if data:
            cur += data
            cerr |= err
            if len(cur) == dwb and not last:
                words.append([bytes(cur), cerr, False])
                cur, cerr = bytearray(), False
        elif not cur and words:
            words[-1][1] |= err                             # folded onto the held word
            break
        else:
            cerr |= err
        if last:
            words.append([bytes(cur), cerr, False])
    words[-1][2] = True
    return words


class Segment:
    def __init__(self, beats, data, off, dwb):
        self.beats, self.data, self.off = beats, data, off
        self.words = pack(beats, off, dwb)
        self.err = any(e for _, e, _ in beats)


class Bench:
    def __init__(self, dut, p, rng, segs, off, gap=0.2, ready=0.7, drop=0.05, flush=0.004, accept=0.9):
        self.dut, self.p, self.rng = dut, p, rng
        self.segs, self.off = segs, off
        self.gap, self.ready, self.drop, self.flush, self.accept = gap, ready, drop, flush, accept
        self.si, self.wi = 0, 0             # next word the mover sees
        self.cons_pay, self.cons_err = 0, False
        self.want, self.got = [], []        # drop reports
        self.taken, self.stalls, self.flush_left = 0, 0, 0
        self.resyncs = 0
        self.flush_takes = 0                # takes of a segment's first or END word under flush
        self.force_drop = False
        self.limit = 1 << 30                # stream beats the source may send
        self.rep_ready = 0.7                # drop report READY probability
        # words that left the output register, taken or dropped (what left the
        # packer), and the count each early drop report was cut at
        self.first = [sum(len(s.words) for s in segs[:i]) for i in range(len(segs))]
        self.left, self.cuts = 0, []
        dut.rx_offset.value = off
        self.tasks = [cocotb.start_soon(c) for c in (self.stream(), self.mover(), self.reports(), self.out())]

    async def out(self):
        d = self.dut
        while True:
            await RisingEdge(d.clk)
            take = int(d.o_take.value)
            if int(d.rep_push.value) and int(d.rep_early.value):
                self.cuts.append(self.left + take)     # a word leaving at that edge counts
            self.left += take

    def stop(self):
        for task in self.tasks:
            task.cancel()
        for name in ("s_axis_tvalid", "flush", "src_ready", "src_drop", "drop_ready"):
            getattr(self.dut, name).value = 0

    async def stream(self):
        d, p, rng = self.dut, self.p, self.rng
        beats = [b for s in self.segs for b in s.beats]
        i, shown = 0, False
        while True:
            await RisingEdge(d.clk)
            if shown:
                if int(d.s_axis_tready.value):
                    i += 1
                    self.taken += 1
                    shown = False
                else:
                    self.stalls += 1
            if shown:
                continue                    # VALID and the beat hold until taken
            if i < min(len(beats), self.limit) and rng.random() >= self.gap:
                data, err, last = beats[i]
                d.s_axis_tdata.value = int.from_bytes(data + rng.randbytes(p.stb - len(data)), "little")
                d.s_axis_tkeep.value = (1 << len(data)) - 1
                d.s_axis_tlast.value = int(last)
                d.s_axis_tuser.value = int(err)
                d.s_axis_tvalid.value = 1
                shown = True
            else:
                d.s_axis_tvalid.value = 0

    def _skip(self):
        self.si, self.wi = self.si + 1, 0
        self.cons_pay, self.cons_err = 0, False

    def _take(self, nb, data, end, err, drop):
        assert self.si < len(self.segs), "beat after the last segment"
        s = self.segs[self.si]
        w = s.words[self.wi]
        where = f"segment {self.si} word {self.wi}"
        assert (nb, end, err) == (len(w[0]), int(w[2]), int(w[1])), \
            f"{where}: NBYTES/END/ERR {(nb, end, err)} != {(len(w[0]), int(w[2]), int(w[1]))}"
        assert data[:nb] == w[0], f"{where}: data differs"
        self.cons_pay += nb - (s.off if self.wi == 0 else 0)
        self.cons_err |= bool(err)
        self.wi += 1
        if end:
            if drop:
                self.want.append({"exact": (len(s.data), int(s.err)), "flushed": None})
            self._skip()
        elif drop:
            self.want.append({"exact": (len(s.data), int(s.err)), "flushed": None,
                              "range": (self.cons_pay, len(s.data), self.cons_err, s.err), "si": self.si})
            self._skip()

    async def mover(self):
        d, p, rng = self.dut, self.p, self.rng
        held, fl = None, 0                  # a beat shown without READY, flush, at the last edge
        while True:
            await RisingEdge(d.clk)
            if held is not None and not fl:
                # VALID never waits for READY, and a shown beat holds until taken
                # (only a flush may withdraw it, to resynchronise)
                now = (int(d.src_valid.value), int(d.src_data.value), int(d.src_beat.value))
                assert now == (1, *held), "source beat withdrawn or changed while not taken"
            held = None
            if int(d.src_valid.value) and not int(d.src_ready.value):
                held = (int(d.src_data.value), int(d.src_beat.value))
            fl = int(d.flush.value)
            assert not int(d.resync.value) or int(d.dropping.value), "RESYNC while not dropping"
            if fl:
                for w in self.want:
                    if "range" in w and w["flushed"] is None:
                        w["flushed"] = True     # an owed report may now be sent early
            if int(d.src_valid.value) and int(d.src_ready.value):
                beat = int(d.src_beat.value)
                data = int(d.src_data.value).to_bytes(p.dwb, "little")
                drop = int(d.src_drop.value)
                if drop:
                    self.force_drop = False
                if fl and (self.wi == 0 or beat >> 7 & 1):
                    self.flush_takes += 1
                self._take(beat & 0x7F, data, beat >> 7 & 1, beat >> 8 & 1, drop)
            if fl and self.wi > 0:
                self._skip()                    # resynchronisation to the next END
                self.resyncs += 1
            # the next clock
            rose = False
            if self.flush_left:
                self.flush_left -= 1
            elif rng.random() < self.flush:
                self.flush_left, rose = rng.randrange(1, 12), not fl
            d.flush.value = int(self.flush_left > 0)
            # the command in progress may still take a beat as flush rises
            ready = rng.random() < 0.9 if rose else (rng.random() < self.ready and not self.flush_left)
            drop = ready and (self.force_drop or rng.random() < self.drop)
            d.src_ready.value = int(ready)
            d.src_drop.value = int(drop)
            d.accept_drop.value = int(rng.random() < self.accept)

    async def reports(self):
        d, held = self.dut, None
        while True:
            await RisingEdge(d.clk)
            v = int(d.drop_valid.value)
            data = int(d.drop_data.value) if v else None
            if held is not None:
                assert v and data == held, "drop report withdrawn or changed while not taken"
            held = data if v and not int(d.drop_ready.value) else None
            if v and int(d.drop_ready.value):
                self.got.append((data & 0xFFFFFFFF, data >> 32 & 1, data >> 33 & 1))
            d.drop_ready.value = int(self.rng.random() < self.rep_ready)

    def done(self):
        return self.si == len(self.segs) and not int(self.dut.dropping.value) \
            and not int(self.dut.drop_valid.value)

    async def finish(self, limit=400_000):
        for _ in range(limit):
            await RisingEdge(self.dut.clk)
            if self.done():
                break
        assert self.done(), f"stuck at segment {self.si} word {self.wi} of {len(self.segs)}"
        await ClockCycles(self.dut.clk, 8)
        assert not int(self.dut.resync.value), "RESYNC after the last END"
        self.check()

    def check(self):
        assert len(self.got) == len(self.want), f"{len(self.got)} drop reports, {len(self.want)} owed"
        early = 0
        for n, (g, w) in enumerate(zip(self.got, self.want)):
            seg, err, flushed = g
            if (seg, err, flushed) == (*w["exact"], 0):
                continue
            assert w["flushed"] and flushed, f"drop report {n}: {g} != {w['exact']}"
            lo, hi, elo, ehi = w["range"]
            assert lo <= seg <= hi and elo <= err <= ehi, f"drop report {n}: early {g} outside {w['range']}"
            # exactly the words of its segment that had left the packer when it was cut
            s, cut = self.segs[w["si"]], self.cuts[early] - self.first[w["si"]]
            assert 0 < cut < len(s.words), f"drop report {n}: early, cut at word {cut} of {len(s.words)}"
            part = s.words[:cut]
            exp = (sum(len(x[0]) for x in part) - s.off, int(any(x[1] for x in part)))
            assert (seg, err) == exp, f"drop report {n}: early {g} != {exp}"
            early += 1
        assert early == len(self.cuts), f"{len(self.cuts)} early reports pushed, {early} seen"


async def reset(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    cocotb.start_soon(heartbeat(dut))
    for name in ("s_axis_tvalid", "s_axis_tdata", "s_axis_tkeep", "s_axis_tlast", "s_axis_tuser",
                 "rx_offset", "flush", "src_partial", "accept_drop", "src_ready", "src_drop", "drop_ready"):
        getattr(dut, name).value = 0                # every input defined before the first edge
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    assert not int(dut.resync.value) and not int(dut.dropping.value), "dropping out of reset"


def offsets(p):
    return [o for o in range(0, p.dwb, p.stb)] if p.rx_offset else [0]


def segments(rng, p, n, off, **kw):
    return [Segment(*make_segment(rng, p, **kw), off, p.dwb) for _ in range(n)]


@cocotb.test()
async def random_traffic(dut):
    """Gaps, stalls, TRUNC drops, flushes and held drops, RX offsets."""
    await reset(dut)
    p, rng = Params(dut), random.Random(seed())
    early = resyncs = flush_takes = 0
    for off in sorted(set(rng.sample(offsets(p), min(3, len(offsets(p)))) + [offsets(p)[-1]])):
        b = Bench(dut, p, rng, segments(rng, p, 150, off), off, flush=0.01, accept=0.6)
        await b.finish()
        dut._log.info(f"offset {off}: {len(b.segs)} segments, {len(b.got)} drop reports")
        early += sum(g[2] for g in b.got)
        resyncs += b.resyncs
        flush_takes += b.flush_takes
        b.stop()
        await ClockCycles(dut.clk, 4)
    dut._log.info(f"{early} early drop reports, {resyncs} resynchronisations, "
                  f"{flush_takes} segment-edge takes under flush")
    assert early and resyncs and flush_takes, "flush paths not exercised"


@cocotb.test()
async def full_rate(dut):
    """No gaps or stalls: the port takes one stream beat per clock, waiting
    at most one clock per segment, and the mover sees no bubble inside a
    segment beyond the stream rate."""
    await reset(dut)
    p, rng = Params(dut), random.Random(seed() + 1)
    segs = segments(rng, p, 200, offsets(p)[-1], max_len=600)
    b = Bench(dut, p, rng, segs, offsets(p)[-1], gap=0.0, ready=1.0, drop=0.0, flush=0.0, accept=1.0)
    await b.finish()
    assert b.stalls <= len(segs), f"{b.stalls} stream stalls for {len(segs)} segments"
    dut._log.info(f"{b.taken} stream beats, {b.stalls} stalls")


def fixed_segment(p, data, off=0):
    beats = [(data[i:i + p.stb], False, False) for i in range(0, len(data), p.stb)] or [(b"", False, False)]
    beats[-1] = (beats[-1][0], False, True)
    return Segment(beats, data, off, p.dwb)


@cocotb.test()
async def valid_without_ready(dut):
    """A finished END beat, then a full beat inside a segment, are offered
    while READY stays low, and so is a drop report: VALID does not wait for
    READY (a consumer may raise READY only after seeing VALID)."""
    await reset(dut)
    p, rng = Params(dut), random.Random(seed() + 3)
    segs = [fixed_segment(p, b"abc"), fixed_segment(p, rng.randbytes(10 * p.dwb)),
            fixed_segment(p, rng.randbytes(2 * p.dwb + 1)), fixed_segment(p, rng.randbytes(p.dwb))]
    b = Bench(dut, p, rng, segs, 0, gap=0.0, ready=0.0, drop=0.0, flush=0.0, accept=1.0)
    b.rep_ready = 0.0
    await ClockCycles(dut.clk, 20)
    assert int(dut.src_valid.value) and int(dut.src_beat.value) >> 7 & 1, "END beat not offered without READY"
    b.ready = 1.0
    while b.si < 1:
        await RisingEdge(dut.clk)
    b.ready = 0.0                                   # at most one more word of segment 1 goes
    await ClockCycles(dut.clk, 3 * p.dwb // p.stb + 20)     # the next word packed
    assert int(dut.src_valid.value) and not int(dut.src_beat.value) >> 7 & 1, \
        "beat inside a segment not offered without READY"
    # a TRUNC drop of segment 1: its report is offered with report READY low
    b.force_drop, b.ready = True, 1.0
    while b.si < 2:
        await RisingEdge(dut.clk)
    b.ready = 0.0
    for _ in range(20 * p.dwb // p.stb + 40):
        await RisingEdge(dut.clk)
    assert not int(dut.dropping.value) and int(dut.drop_valid.value), "drop report not offered without READY"
    assert not b.got
    b.ready, b.rep_ready = 1.0, 0.7
    await b.finish()


@cocotb.test()
async def early_report_accepting(dut):
    """Missing TLAST with dropped input accepted (RUNNING): flush still sends
    the owed report at once, FLUSHED, and the END that arrives later sends
    no second one."""
    await reset(dut)
    p, rng = Params(dut), random.Random(seed() + 4)
    seg = fixed_segment(p, rng.randbytes(8 * p.dwb))
    b = Bench(dut, p, rng, [seg, fixed_segment(p, rng.randbytes(2 * p.dwb + 1))], 0,
              gap=0.0, ready=1.0, drop=0.0, flush=0.0, accept=1.0)
    b.limit = 3 * p.dwb // p.stb                    # three words in, no TLAST yet
    b.force_drop = True
    for _ in range(4 * p.dwb // p.stb + 40):
        await RisingEdge(dut.clk)
    assert b.si == 1 and b.taken == b.limit and int(dut.dropping.value), "TRUNC drop not waiting for input"
    assert not b.got, "drop report before the END or a flush"
    b.flush_left = 4
    await ClockCycles(dut.clk, 10)
    assert len(b.got) == 1 and b.got[0][2], "no early FLUSHED report with dropped input accepted"
    assert int(dut.resync.value), "the port stopped dropping after the report"
    b.limit = 1 << 30
    await b.finish()


@cocotb.test()
async def held_drops(dut):
    """With accept_drop low the port holds the stream instead of dropping
    and gives the mover nothing. Flush then sends the owed report at once
    (STOP without DRAIN), and the port keeps dropping as a resynchronisation;
    raising accept_drop finishes the drop."""
    await reset(dut)
    p, rng = Params(dut), random.Random(seed() + 2)
    segs = [Segment(*make_segment(rng, p, max_len=4000), 0, p.dwb) for _ in range(3)]
    while len(segs[0].words) < 20:
        segs[0] = Segment(*make_segment(rng, p, max_len=4000), 0, p.dwb)
    b = Bench(dut, p, rng, segs, 0, gap=0.0, ready=1.0, drop=0.0, flush=0.0, accept=0.0)
    b.force_drop = True
    await ClockCycles(dut.clk, 4 * p.dwb // p.stb + 40)      # A, H and O full
    assert b.si == 1 and int(dut.dropping.value), "TRUNC drop not started"
    n = b.taken
    for _ in range(100):
        await RisingEdge(dut.clk)
        assert not int(dut.src_valid.value), "a beat offered while dropping"
    assert b.taken == n, "stream taken while drops are held"
    assert not b.got and not int(dut.resync.value), "drop report before the END or a flush"
    b.flush_left = 6
    await ClockCycles(dut.clk, 10)
    assert len(b.got) == 1 and b.got[0][2], "no early FLUSHED report while drops are held"
    assert int(dut.dropping.value) and int(dut.resync.value), "the port stopped dropping after the report"
    assert b.taken == n, "stream taken while drops are held"
    b.accept = 1.0
    await b.finish()


@cocotb.test()
async def report_backpressure(dut):
    """Every segment a TRUNC drop with drop report READY low: two reports
    wait in the port, which then holds the mover and the stream instead of
    losing a third; released, every report goes out, in order and exact."""
    await reset(dut)
    p, rng = Params(dut), random.Random(seed() + 5)
    segs = [fixed_segment(p, rng.randbytes((2 + i) * p.dwb + i)) for i in range(6)]
    b = Bench(dut, p, rng, segs, 0, gap=0.0, ready=1.0, drop=1.0, flush=0.0, accept=1.0)
    b.rep_ready = 0.0
    for _ in range(20 * p.dwb // p.stb + 100):
        await RisingEdge(dut.clk)
    assert not b.got and int(dut.drop_valid.value), "no drop report waiting"
    n, si = b.taken, b.si
    for _ in range(50):
        await RisingEdge(dut.clk)
        assert not int(dut.src_valid.value) and b.si == si, "the mover fed past two waiting reports"
    assert b.taken == n and b.si < len(segs), "the port went on with two reports waiting"
    b.rep_ready = 0.7
    await b.finish()
    assert len(b.got) == len(segs), f"{len(b.got)} drop reports for {len(segs)} truncated segments"


@cocotb.test()
async def seg_bytes_saturation(dut):
    """SEG_BYTES saturates at 0xFFFFFFFF and only there: held TRUNC drops
    have their byte count set (white box: 4 GiB will not pass through a
    simulation) just below the top, where the report says 0xFFFFFFFF; just
    below 2^31, where it counts on exactly; and one word below the top with
    only a 1-byte END left, which must not saturate on a whole word. The
    next segment counts from zero again."""
    await reset(dut)
    p, rng = Params(dut), random.Random(seed() + 6)
    top = 0xFFFFFFFF - p.dwb + 1
    cases = ((6 * p.dwb, 0xFFFFFFFC, 0xFFFFFFFF), (6 * p.dwb, 0x80000000 - p.dwb, 0x80000000 + 4 * p.dwb),
             (p.dwb + 1, top, top + 1))
    segs = [fixed_segment(p, rng.randbytes(n)) for n, _, _ in cases] + [fixed_segment(p, rng.randbytes(3 * p.dwb + 1))]
    b = Bench(dut, p, rng, segs, 0, gap=0.0, ready=1.0, drop=0.0, flush=0.0, accept=0.0)
    for k, (_, start, want) in enumerate(cases):
        b.force_drop, b.ready = True, 1.0
        await ClockCycles(dut.clk, 4 * p.dwb // p.stb + 40)  # A, H and O full, the drop held
        assert b.si == k + 1 and int(dut.dropping.value) and int(dut.seg_bytes.value) == p.dwb,             f"segment {k}: TRUNC drop not held"
        dut.seg_bytes.value = start
        await ClockCycles(dut.clk, 2)
        b.want[k]["exact"] = (want, b.want[k]["exact"][1])
        b.ready, b.accept = 0.0, 1.0                        # the rest drops, the next segment waits
        for _ in range(20 * p.dwb // p.stb + 100):
            await RisingEdge(dut.clk)
            if len(b.got) == k + 1 and not int(dut.dropping.value):
                break
        assert len(b.got) == k + 1 and b.got[k][0] == want, f"segment {k}: drop reports {b.got}"
        b.accept = 0.0
    b.force_drop, b.ready, b.accept = True, 1.0, 1.0        # the last segment is truncated too
    await b.finish()
    assert len(b.got) == len(segs) and b.got[-1][0] == len(segs[-1].data), f"drop reports {b.got}"


@cocotb.test()
async def resync_under_flush(dut):
    """RESYNC while flush holds a drop: a TRUNC drop is held with its report
    owed (RESYNC low), then flush rises and stays up; once the early report
    is sent the port is resynchronising, so RESYNC is up on every clock
    while the held tail waits; released, the tail drops and RESYNC falls."""
    await reset(dut)
    p, rng = Params(dut), random.Random(seed() + 7)
    segs = [fixed_segment(p, rng.randbytes(6 * p.dwb)), fixed_segment(p, rng.randbytes(2 * p.dwb + 1))]
    b = Bench(dut, p, rng, segs, 0, gap=0.0, ready=1.0, drop=0.0, flush=0.0, accept=0.0)
    b.force_drop = True
    await ClockCycles(dut.clk, 4 * p.dwb // p.stb + 40)      # A, H and O full, the drop held
    assert b.si == 1 and int(dut.dropping.value), "TRUNC drop not held"
    assert not int(dut.resync.value), "RESYNC with the TRUNC drop report owed"
    b.ready, b.flush_left = 0.0, 1 << 30                     # flush up from the next clock on
    for _ in range(200):
        await RisingEdge(dut.clk)
        if b.got:
            break
    assert b.got and b.got[0][2], f"no early drop report under flush: {b.got}"
    for _ in range(50):
        await RisingEdge(dut.clk)
        assert int(dut.resync.value) and int(dut.dropping.value), "RESYNC low while flush holds the tail"
    b.flush_left, b.ready, b.accept = 0, 1.0, 1.0
    await b.finish()
    assert len(b.got) == 1, f"drop reports {b.got}"
