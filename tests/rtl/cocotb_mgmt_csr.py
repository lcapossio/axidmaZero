# axidmaZero - cocotb tests for rtl/axidmaz_mgmt_csr.v
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Register contract checks against the ABI (docs/abi.md sections 5 and 6)."""

import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge, Timer
from cocotbext.axi import AxiLiteBus, AxiLiteMaster

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "model"))
from axidmazero_model import load_abi  # noqa: E402

ABI = load_abi()
HEARTBEAT_NS = 10_000


def reg(name):
    return ABI.mreg(name).offset


async def heartbeat(dut):
    while True:
        await Timer(HEARTBEAT_NS, unit="ns")
        dut._log.info("heartbeat: sim alive")


CORE_INPUTS = ("reset_busy", "any_fault", "all_disabled", "q_irq", "q_rd_data", "rec_valid", "rec_n",
               "rec_class", "rec_resp", "rec_has_seq", "rec_seq", "rec_addr")


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    cocotb.start_soon(heartbeat(dut))
    for s in CORE_INPUTS:
        getattr(dut, s).value = 0
    axil = AxiLiteMaster(AxiLiteBus.from_prefix(dut, "s_axil"), dut.clk, dut.rst_n, reset_active_level=False)
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    return axil


async def rd(axil, addr):
    resp = await axil.read(addr, 4)
    assert resp.resp == 0, f"read {addr:#x}: resp {resp.resp}"
    return int.from_bytes(resp.data, "little")


async def wr(axil, addr, value, nbytes=4):
    resp = await axil.write(addr, value.to_bytes(nbytes, "little"))
    assert resp.resp == 0, f"write {addr:#x}: resp {resp.resp}"


def params(dut):
    return {k: int(getattr(dut, k).value)
            for k in ("NUM_QUEUES", "NUM_VECTORS", "MAX_LEN", "CAPS0", "HAS_FRAME", "FORMATS",
                      "FRAME_MAX_LINE_BYTES", "FRAME_MAX_LINES", "Q_ADDR_BITS", "P_ADDR_BITS",
                      "MM_BYTES_LOG2", "ST_BYTES_LOG2", "RING_LOG2_MAX", "COUNTER_BITS")}


@cocotb.test()
async def identification(dut):
    axil = await setup(dut)
    assert await rd(axil, reg("ID")) == ABI.meta["id"]
    assert (await rd(axil, reg("ID"))).to_bytes(4, "big") == b"AXDZ"
    assert await rd(axil, reg("VERSION")) == ABI.version_word()
    assert await rd(axil, reg("CAPS1")) == 0


@cocotb.test()
async def limits_follow_parameters(dut):
    axil = await setup(dut)
    p = params(dut)
    qi = ABI.mreg("QUEUE_INFO")
    word = await rd(axil, reg("QUEUE_INFO"))
    assert qi.field("NUM_QUEUES").get(word) == p["NUM_QUEUES"]
    assert qi.field("NUM_VECTORS").get(word) == p["NUM_VECTORS"]
    assert await rd(axil, reg("MAX_LEN")) == p["MAX_LEN"]
    assert await rd(axil, reg("CAPS0")) == p["CAPS0"]
    bi = ABI.mreg("BUS_INFO")
    word = await rd(axil, reg("BUS_INFO"))
    for name in ("Q_ADDR_BITS", "P_ADDR_BITS", "MM_BYTES_LOG2", "ST_BYTES_LOG2"):
        assert bi.field(name).get(word) == p[name], name
    ci = ABI.mreg("COUNTER_INFO")
    assert ci.field("COUNTER_BITS").get(await rd(axil, reg("COUNTER_INFO"))) == p["COUNTER_BITS"]
    ri = ABI.mreg("RING_INFO")
    word = await rd(axil, reg("RING_INFO"))
    assert ri.field("LOG2_MIN").get(word) == ABI.meta["ring_log2_min"]
    assert ri.field("LOG2_MAX").get(word) == p["RING_LOG2_MAX"]
    assert 1 << ri.field("SQ_LOG2_BYTES").get(word) == ABI.pkt_sq.nbytes
    di = ABI.mreg("DESC_INFO")
    word = await rd(axil, reg("DESC_INFO"))
    assert di.field("PKT_SQ_REV").get(word) == ABI.pkt_sq.rev
    frame = p["HAS_FRAME"] != 0
    assert di.field("FRAME_SQ_REV").get(word) == (ABI.frame_sq.rev if frame else 0)
    assert di.field("FRAME_CQ_REV").get(word) == (ABI.frame_cq.rev if frame else 0)
    for name in ("FORMATS", "FRAME_MAX_LINE_BYTES", "FRAME_MAX_LINES"):
        assert await rd(axil, reg(name)) == (p[name] if frame else 0), name


@cocotb.test()
async def reserved_offsets_read_zero_and_ignore_writes(dut):
    axil = await setup(dut)
    rng = random.Random(0x0AD2)
    defined = {r.offset for r in ABI.mgmt_regs}
    nq = int(dut.NUM_QUEUES.value)
    probes = [0x02C, 0x03C, 0x0FC, 0x0FFC, 0x1000 + nq * 0x400, 0x4FFC, 0xFFFC]
    probes += [rng.randrange(0x200, 0x10000) & ~3 for _ in range(16)]
    for a in probes:
        if a in defined or 0x1000 <= a < 0x1000 + nq * 0x400:
            continue
        await wr(axil, a, 0xFFFFFFFF)
        assert await rd(axil, a) == 0, f"{a:#x}"
    assert await rd(axil, reg("ID")) == ABI.meta["id"]
    assert int(dut.irq_en.value) == 0


@cocotb.test()
async def id_is_read_only(dut):
    axil = await setup(dut)
    await wr(axil, reg("ID"), 0)
    await wr(axil, reg("VERSION"), 0)
    assert await rd(axil, reg("ID")) == ABI.meta["id"]
    assert await rd(axil, reg("VERSION")) == ABI.version_word()


@cocotb.test()
async def global_ctrl_needs_full_word_write(dut):
    axil = await setup(dut)
    gc = reg("GLOBAL_CTRL")
    irq = ABI.mreg("GLOBAL_CTRL").field("IRQ_EN").mask
    await wr(axil, gc, irq, nbytes=1)                       # WSTRB = 0x1: ignored
    assert await rd(axil, gc) == 0 and int(dut.irq_en.value) == 0
    await wr(axil, gc, irq)
    assert await rd(axil, gc) == irq and int(dut.irq_en.value) == 1
    await wr(axil, gc, 0, nbytes=2)                         # WSTRB = 0x3: ignored
    assert int(dut.irq_en.value) == 1
    await wr(axil, gc, 0)
    assert int(dut.irq_en.value) == 0


@cocotb.test()
async def soft_reset_is_one_cycle_pulse(dut):
    axil = await setup(dut)
    rst = ABI.mreg("GLOBAL_CTRL").field("RESET").mask
    pulses = 0

    async def count():
        nonlocal pulses
        while True:
            await RisingEdge(dut.clk)
            await ReadOnly()
            pulses += int(dut.soft_reset.value)

    mon = cocotb.start_soon(count())
    await wr(axil, reg("GLOBAL_CTRL"), rst)
    await ClockCycles(dut.clk, 5)
    mon.cancel()
    assert pulses == 1
    assert await rd(axil, reg("GLOBAL_CTRL")) == 0           # RESET reads 0
    # written while a reset runs: part of it, no pulse; IRQ_EN still applies
    irq = ABI.mreg("GLOBAL_CTRL").field("IRQ_EN").mask
    dut.reset_busy.value = 1
    pulses = 0
    mon = cocotb.start_soon(count())
    await wr(axil, reg("GLOBAL_CTRL"), rst | irq)
    await ClockCycles(dut.clk, 5)
    mon.cancel()
    dut.reset_busy.value = 0
    assert pulses == 0 and int(dut.irq_en.value) == 1


async def raw_write(dut, addr, data, w_first, gap):
    """Drive AW and W by hand, in a chosen order, `gap` cycles apart."""
    dut.s_axil_bready.value = 0

    async def chan(valid, ready, assign):
        assign()
        valid.value = 1
        while True:
            await RisingEdge(dut.clk)
            if int(ready.value):
                break
        valid.value = 0

    def aw():
        dut.s_axil_awaddr.value = addr

    def w():
        dut.s_axil_wdata.value = data
        dut.s_axil_wstrb.value = 0xF

    first = (dut.s_axil_wvalid, dut.s_axil_wready, w) if w_first else (dut.s_axil_awvalid, dut.s_axil_awready, aw)
    second = (dut.s_axil_awvalid, dut.s_axil_awready, aw) if w_first else (dut.s_axil_wvalid, dut.s_axil_wready, w)
    t1 = cocotb.start_soon(chan(*first))
    await ClockCycles(dut.clk, gap)
    t2 = cocotb.start_soon(chan(*second))
    await t1
    await t2
    while not int(dut.s_axil_bvalid.value):
        await RisingEdge(dut.clk)
    assert int(dut.s_axil_bresp.value) == 0
    await ClockCycles(dut.clk, 2)                            # B held while not ready
    assert int(dut.s_axil_bvalid.value) == 1
    dut.s_axil_bready.value = 1
    await RisingEdge(dut.clk)
    dut.s_axil_bready.value = 0


@cocotb.test()
async def aw_and_w_in_any_order(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    cocotb.start_soon(heartbeat(dut))
    for s in ("s_axil_awvalid", "s_axil_wvalid", "s_axil_arvalid", "s_axil_bready", "s_axil_rready") + CORE_INPUTS:
        getattr(dut, s).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    gc = reg("GLOBAL_CTRL")
    irq = ABI.mreg("GLOBAL_CTRL").field("IRQ_EN").mask
    for w_first, gap, value in ((True, 3, irq), (False, 3, 0), (True, 0, irq), (False, 5, 0)):
        await raw_write(dut, gc, value, w_first, gap)
        assert int(dut.irq_en.value) == (value & irq), (w_first, gap)


class QueuePort:
    """The queue blocks' side: logs q_wr_en clocks, answers reads with bit 31 | (q << 16) | addr."""

    def __init__(self, dut):
        self.dut = dut
        self.writes = []
        cocotb.start_soon(self.run())

    async def run(self):
        d = self.dut
        while True:
            await FallingEdge(d.clk)
            d.q_rd_data.value = 0x8000_0000 | (int(d.q_rd_q.value) << 16) | int(d.q_rd_addr.value)
            if int(d.q_wr_en.value):
                self.writes.append((int(d.q_wr_q.value), int(d.q_wr_addr.value),
                                    int(d.q_wr_data.value), int(d.q_wr_strb.value)))


@cocotb.test()
async def queue_apertures(dut):
    axil = await setup(dut)
    qp = QueuePort(dut)
    nq = int(dut.NUM_QUEUES.value)
    rng = random.Random(0x0A9E)
    for q in range(16):
        off = rng.randrange(0, 0x400) & ~3
        a = 0x1000 + q * 0x400 + off
        qp.writes.clear()
        v = rng.getrandbits(32)
        await wr(axil, a, v)
        await ClockCycles(dut.clk, 2)
        got = await rd(axil, a)
        if q < nq:
            assert qp.writes == [(q, off, v, 0xF)], (q, qp.writes)
            assert got == 0x8000_0000 | (q << 16) | off, f"queue {q}: {got:#x}"
        else:
            assert qp.writes == [] and got == 0, (q, qp.writes, got)
    # byte strobes pass through
    qp.writes.clear()
    await axil.write(0x1000 + 0x12, bytes([0xAB]))
    await ClockCycles(dut.clk, 2)
    assert qp.writes == [(0, 0x10, 0xAB << 16, 0x4)], qp.writes


@cocotb.test()
async def queue_write_waits_for_reset(dut):
    axil = await setup(dut)
    qp = QueuePort(dut)
    dut.reset_busy.value = 1
    t = cocotb.start_soon(wr(axil, 0x1000 + 0x40, 0x1234))
    await ClockCycles(dut.clk, 30)
    assert qp.writes == [] and not t.done()
    assert await rd(axil, reg("GLOBAL_STATUS")) & 1 == 1      # reads go on
    dut.reset_busy.value = 0
    await t
    await ClockCycles(dut.clk, 2)
    assert qp.writes == [(0, 0x40, 0x1234, 0xF)]


@cocotb.test()
async def status_irq_and_watchdog(dut):
    axil = await setup(dut)
    nq = int(dut.NUM_QUEUES.value)
    gs = ABI.mreg("GLOBAL_STATUS")
    for busy, flt, dis in ((1, 0, 0), (0, 1, 0), (0, 0, 1), (1, 1, 1)):
        dut.reset_busy.value, dut.any_fault.value, dut.all_disabled.value = busy, flt, dis
        w = await rd(axil, reg("GLOBAL_STATUS"))
        got = (gs.field("RESET_BUSY").get(w), gs.field("ANY_FAULT").get(w), gs.field("ALL_DISABLED").get(w))
        assert got == (busy, flt, dis), hex(w)
    dut.reset_busy.value = dut.any_fault.value = dut.all_disabled.value = 0
    top = 1 << (nq - 1)
    dut.q_irq.value = top
    await ClockCycles(dut.clk, 1)
    assert await rd(axil, reg("IRQ_PENDING")) == top
    assert int(dut.irq.value) == 0                              # IRQ_EN clear
    await wr(axil, reg("GLOBAL_CTRL"), ABI.mreg("GLOBAL_CTRL").field("IRQ_EN").mask)
    assert int(dut.irq.value) == 1
    dut.q_irq.value = 0
    await ClockCycles(dut.clk, 1)
    assert int(dut.irq.value) == 0
    wd = reg("WATCHDOG_US")
    if params(dut)["CAPS0"] >> ABI.caps["WATCHDOG"] & 1:
        assert await rd(axil, wd) == ABI.mreg("WATCHDOG_US").reset
        await wr(axil, wd, 0x12345678)
        await axil.write(wd + 1, bytes([0]))                    # byte strobe
        assert await rd(axil, wd) == 0x12340078 == int(dut.watchdog_us.value)
    else:                                                       # absent: reads 0, writes ignored, off
        assert await rd(axil, wd) == 0 == int(dut.watchdog_us.value)
        await wr(axil, wd, 0x12345678)
        await axil.write(wd + 1, bytes([0xFF]))
        assert await rd(axil, wd) == 0 == int(dut.watchdog_us.value)


@cocotb.test()
async def irq_vector_routing(dut):
    axil = await setup(dut)
    p = params(dut)
    nv, last = p["NUM_VECTORS"], p["NUM_QUEUES"] - 1
    gc, route0, route1 = (reg(name) for name in ("GLOBAL_CTRL", "IRQ_ROUTE0", "IRQ_ROUTE1"))
    irq_en = ABI.mreg("GLOBAL_CTRL").field("IRQ_EN").mask
    reset = ABI.mreg("GLOBAL_CTRL").field("RESET").mask
    pending = 1 | (1 << last)
    dut.q_irq.value = pending
    assert await rd(axil, reg("IRQ_PENDING")) == pending
    assert await rd(axil, route0) == await rd(axil, route1) == int(dut.irq_vector.value) == 0
    await wr(axil, gc, irq_en)
    assert int(dut.irq_vector.value) == int(dut.irq.value) == 1
    if not p["CAPS0"] >> ABI.caps["IRQ_ROUTING"] & 1 or nv == 1:
        await wr(axil, route0, 0xffffffff)
        await wr(axil, route1, 0xffffffff)
        assert await rd(axil, route0) == await rd(axil, route1) == 0
        assert int(dut.irq_vector.value) == 1
        return

    # Share vector 1. A write to the first byte sets two adjacent routes.
    await wr(axil, route0, 0x11, nbytes=1)
    last_word = route0 if last < 8 else route1
    last_byte = last_word + (last % 8) // 2
    if last_byte != route0:
        await wr(axil, last_byte, 1 << (4 * (last % 2)), nbytes=1)
    assert int(dut.irq_vector.value) == 2

    # Move only queue 0 while its interrupt is live. A selector above the
    # vector count in the same byte leaves queue 1's route intact.
    moved = 0 if nv == 2 else nv - 1
    await wr(axil, route0, (0xf0 if nv < 16 else 0x10) | moved, nbytes=1)
    assert (await rd(axil, route0) & 0xff) == (0x10 | moved)
    assert int(dut.irq_vector.value) == ((1 << moved) | 2)
    assert int(dut.irq.value) == 1
    assert await rd(axil, reg("IRQ_PENDING")) == pending

    if last < 8:
        await wr(axil, route1, 0x11111111)
        assert await rd(axil, route1) == 0
    elif last < 15:
        mask = (1 << (4 * (last - 7))) - 1
        assert await rd(axil, route1) == 1 << (4 * (last - 8))
        await wr(axil, route1, 0x11111111)
        assert await rd(axil, route1) == (0x11111111 & mask)

    before_reset = (await rd(axil, route0), await rd(axil, route1))
    await wr(axil, gc, reset)
    assert int(dut.irq_vector.value) == int(dut.irq.value) == 0
    assert await rd(axil, reg("IRQ_PENDING")) == pending
    assert (await rd(axil, route0), await rd(axil, route1)) == before_reset
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    assert await rd(axil, route0) == await rd(axil, route1) == 0


async def fault(dut, events):
    """Drive one clock of fault events: {queue: (n, class, resp, seq or None, addr)}."""
    await FallingEdge(dut.clk)
    nq = int(dut.NUM_QUEUES.value)
    v = n = c = r = h = sq = ad = 0
    for q, (k, cls, resp, seq, addr) in events.items():
        v |= 1 << q
        n |= k << (3 * q)
        c |= cls << (8 * q)
        r |= resp << (2 * q)
        h |= (seq is not None) << q
        sq |= (0xDEAD if seq is None else seq) << (32 * q)
        ad |= addr << (64 * q)
    assert v < 1 << nq
    dut.rec_valid.value, dut.rec_n.value, dut.rec_class.value, dut.rec_resp.value = v, n, c, r
    dut.rec_has_seq.value, dut.rec_seq.value, dut.rec_addr.value = h, sq, ad
    await FallingEdge(dut.clk)
    dut.rec_valid.value = 0


@cocotb.test()
async def fault_record(dut):
    axil = await setup(dut)
    nq = int(dut.NUM_QUEUES.value)
    fi = ABI.mreg("FAULT_INFO")
    VALID, OVF = fi.field("VALID").mask, fi.field("OVERFLOW").mask

    async def info():
        w = await rd(axil, reg("FAULT_INFO"))
        return (w & VALID != 0, w & OVF != 0, fi.field("QUEUE").get(w), fi.field("RESP").get(w),
                fi.field("CLASS").get(w), await rd(axil, reg("FAULT_SEQ")))

    async def addr():
        return await rd(axil, reg("FAULT_ADDR_LO")) | await rd(axil, reg("FAULT_ADDR_HI")) << 32

    q1 = nq - 1
    assert await info() == (False, False, 0, 0, 0, 0)
    if not params(dut)["CAPS0"] >> ABI.caps["FAULT_DETAIL"] & 1:
        # absent: events, W1C and SNAPSHOT leave every word 0
        await fault(dut, {q1: (1, 0x22, 2, None, 0x1_2345_6780)})
        await fault(dut, {0: (2, 0x10, 3, 7, 0x40)})
        for name, v in (("FAULT_INFO", VALID | OVF), ("SNAPSHOT", 1), ("FAULT_SEQ", 0xFFFF), ("FAULT_ADDR_LO", 1)):
            await wr(axil, reg(name), v)
        assert await info() == (False, False, 0, 0, 0, 0) and await addr() == 0
        return
    await fault(dut, {q1: (1, 0x22, 2, None, 0x1_2345_6780)})
    assert await info() == (True, False, q1, 2, 0x22, 0)
    assert await addr() == 0                                    # not yet snapshotted
    await wr(axil, reg("SNAPSHOT"), 1)
    assert await addr() == 0x1_2345_6780
    # a later fault only sets OVERFLOW; the record and the snapshot stay
    await fault(dut, {0: (1, 0x10, 0, 7, 0x40)})
    assert await info() == (True, True, q1, 2, 0x22, 0)
    await wr(axil, reg("SNAPSHOT"), 1)
    assert await addr() == 0x1_2345_6780
    # clearing VALID re-arms and leaves OVERFLOW; the fields stay
    await wr(axil, reg("FAULT_INFO"), VALID)
    assert await info() == (False, True, q1, 2, 0x22, 0)
    await wr(axil, reg("FAULT_INFO"), OVF)
    assert await info() == (False, False, q1, 2, 0x22, 0)
    # same clock: the lowest queue wins, the other sets OVERFLOW
    ev = {0: (1, 0x21, 3, 0x1111, 0x88)}
    if nq > 1:
        ev[q1] = (1, 0x23, 2, None, 0x99)
    await fault(dut, ev)
    assert await info() == (True, nq > 1, 0, 3, 0x21, 0x1111)
    await wr(axil, reg("SNAPSHOT"), 1)
    assert await addr() == 0x88
    # one queue, two events on one clock: recorded, and OVERFLOW
    await wr(axil, reg("FAULT_INFO"), VALID | OVF)
    await fault(dut, {q1: (2, 0x30, 0, None, 0)})
    assert await info() == (True, True, q1, 0, 0x30, 0)
    # a write without byte 0 clears nothing
    await axil.write(reg("FAULT_INFO") + 2, bytes([0xFF]))
    assert (await info())[:2] == (True, True)
