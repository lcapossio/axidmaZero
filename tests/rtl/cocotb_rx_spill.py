# axidmaZero - RX packet spill through the queue frontend and write mover
# Copyright (c) 2026 Leonardo Capossio - bard0 design - hello@bard0.com
# SPDX-License-Identifier: Apache-2.0

import random

import cocotb
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge

from cocotb_rxq import ABI, ERR, GUARD, PAY_BASE, QST, Bench, SPacket, seed, sfield, start


class EmptyLastPacket(SPacket):
    def beats(self, stb):
        assert len(self.data) % stb == 0
        return [(data, False) for data, _ in super().beats(stb)] + [(b"", True)]


class SpillBench(Bench):
    @property
    def dre(self):
        return "DRE" in self.p.caps

    async def submit(self, lengths, offset=0):
        for length in lengths:
            assert self.prod - self.cons < 1 << self.sq_log2
            assert length > self.off
            seq = self.prod
            addr = PAY_BASE + seq * self.p.slot + self.p.dwb + (offset if self.dre else 0)
            self.mem.write(addr - 1, bytes([GUARD]) * (length + 2))
            cookie = 0xAC000000 + seq
            self.write_entry(seq, addr, length, cookie)
            self.bufs.append((addr, length, cookie))
            self.prod += 1
        await self.wreg("SQ_PRODUCER", self.prod)

    def packet(self, length, *, err_at=None, empty_last=False):
        typ = EmptyLastPacket if empty_last else SPacket
        pk = typ(len(self.packets), self.rng.randbytes(length), err_at)
        self.packets.append(pk)
        self.src.queue.append(pk)
        return pk

    def check_entry(self, seq, entry):
        _, _, cookie = self.bufs[seq]
        assert entry["SQ_SEQ"] == entry["CQ_SEQ"] == seq, entry
        assert entry["COOKIE"] == cookie and entry["EPOCH"] == self.epoch, entry
        assert entry["METADATA"] == 0, entry
        self.ents[seq] = entry

    async def results(self, total):
        await self.wait_for(f"{total} completions", lambda _: self.cons == total, limit=30000)
        self.check_status_record()

    def check(self, seq, data, *, sof, eof, seen=0, bad=False, truncated=False, aborted=False, error=0):
        entry = self.ents[seq]
        assert entry["ACTUAL_BYTES"] == len(data) and entry["PACKET_BYTES"] == seen, entry
        flags = entry["STATUS"]
        assert tuple(sfield(flags, field) for field in
                     ("SOF", "EOF", "BAD_FRAME", "TRUNCATED", "ABORTED", "ERROR", "CLASS")) == (
                         sof, eof, bad, truncated, aborted, bool(error), error), entry
        if error:
            return
        addr, length, _ = self.bufs[seq]
        stored = bytes(self.off if sof else 0) + data
        assert self.mem.read(addr, len(stored)) == stored, (seq, entry)
        assert self.mem.read(addr - 1, 1) == bytes([GUARD])
        assert self.mem.read(addr + len(stored), length - len(stored) + 1) == bytes([GUARD]) * (
            length - len(stored) + 1)


@cocotb.test()
async def fragmented_packets(dut):
    """Arbitrary buffer boundaries, first-buffer offset and EOF metadata."""
    await start(dut)
    b = SpillBench(dut, random.Random(seed()))
    d = b.p.dwb
    await b.configure(drain=False, max_packet=0, spill=True, offset=2)
    for offset in range(d if b.dre else 2):
        seq = b.prod
        one, two, three = (3 * d + 3, 3, 2 * d) if b.dre else (3 * d, 2 * d, 2 * d)
        await b.submit((one, two, three), offset=offset)
        n1 = one - b.off
        pk = b.packet(n1 + two + three - 1, err_at=2 if offset & 1 else None)
        await b.results(seq + 3)
        b.check(seq, pk.data[:n1], sof=True, eof=False)
        b.check(seq + 1, pk.data[n1:n1 + two], sof=False, eof=False)
        b.check(seq + 2, pk.data[n1 + two:], sof=False, eof=True,
                seen=len(pk.data), bad=bool(offset & 1))


@cocotb.test()
async def exact_and_limited(dut):
    """End at exactly capacity, then empty and longer-than-MAX_PACKET frames."""
    await start(dut)
    b = SpillBench(dut, random.Random(seed()))
    d = b.p.dwb
    limit = d * 4 + 3
    await b.configure(drain=False, max_packet=limit, spill=True, offset=2)
    await b.submit((d * 3, d * 3, d * 3, d * 2))
    exact = b.packet(d * 3 - b.off, empty_last=True)
    b.packet(0)
    long = b.packet(limit + 13)
    await b.results(4)
    b.check(0, exact.data, sof=True, eof=True, seen=len(exact.data))
    b.check(1, b"", sof=True, eof=True, bad=True)
    n1 = d * 3 - b.off
    b.check(2, long.data[:n1], sof=True, eof=False)
    b.check(3, long.data[n1:limit], sof=False, eof=True, seen=len(long.data), truncated=True)


@cocotb.test()
async def completion_credit(dut):
    """Continue a packet after its initial completions fill the CQ."""
    await start(dut)
    b = SpillBench(dut, random.Random(seed()))
    d = b.p.dwb
    await b.configure(drain=True, max_packet=0, spill=True, offset=0, rings=(5, 4))
    await b.submit([d] * 22, offset=1)
    started = b.cycle
    while await b.rreg("SQ_CONSUMER") == 0:
        assert b.cycle - started < 20000, "no SQ fetch"
        await ClockCycles(dut.clk, 10)
    await ClockCycles(dut.clk, 30)
    pk = b.packet(21 * d + 1)
    for _ in range(2000):
        cq_prod = await b.rreg("CQ_PRODUCER")
        if cq_prod == 16:
            break
        await ClockCycles(dut.clk, 20)
    else:
        assert False, (f"full intermediate buffers were not published: CQ_PRODUCER={cq_prod}, "
                       f"SQ_CONSUMER={await b.rreg('SQ_CONSUMER')}, state={await b.qstatus():#x}, "
                       f"input accepted {pk.taken}/{len(pk.data)}")
    await ClockCycles(dut.clk, 100)
    assert await b.rreg("CQ_PRODUCER") == 16
    await b.results(22)
    assert b.drops == 0
    for seq in range(22):
        b.check(seq, pk.data[seq * d:(seq + 1) * d], sof=seq == 0, eof=seq == 21,
                seen=len(pk.data) if seq == 21 else 0)


@cocotb.test()
@cocotb.parametrize(fault=[False, True])
async def cut_without_successor(dut, fault):
    """A cut flushes a parked partial beat and resyncs past the unfinished packet."""
    await start(dut)
    b = SpillBench(dut, random.Random(seed()))
    d = b.p.dwb
    length = d + int(b.dre)
    await b.configure(drain=False, max_packet=0, spill=True, offset=0)
    await b.submit((length,), offset=1)
    pk = b.packet(b.p.max_len)
    await b.results(1)
    b.check(0, pk.data[:length], sof=True, eof=False)
    if fault:
        await b.wreg("CQ_CONSUMER", b.cons + 1)
        state = "FAULT"
    else:
        await b.cmd("STOP")
        state = "QUIESCENT"
    qs = await b.wait_for(state, lambda qs: b.st(qs) == QST[state] and b.qfield(qs, "MEM_QUIESCENT"), limit=20000)
    assert b.qfield(qs, "RESYNC") and b.qfield(qs, "BUF_EMPTY")
    assert b.cons == 1

    if fault:
        assert b.qfield(qs, "FAULT_CLASS") == ERR["SEQ_ILLEGAL"]
        await b.cmd("RESET", "DISABLED")
        await b.configure(drain=False, max_packet=0, spill=True, offset=0)
    else:
        await b.cmd("ENABLE", "RUNNING")
    seq = b.cons
    await b.submit((2 * d,), offset=3)
    fresh = b.packet(d + 1)
    await b.results(seq + 1)
    b.check(seq, fresh.data, sof=True, eof=True, seen=len(fresh.data))


@cocotb.test()
async def stop_at_full_word(dut):
    """STOP while the packer has released its last full word ahead of TLAST."""
    await start(dut)
    b = SpillBench(dut, random.Random(seed()))
    d = b.p.dwb
    empty_end = False

    async def watch():
        nonlocal empty_end
        while True:
            await RisingEdge(dut.clk)
            await ReadOnly()
            empty_end |= int(dut.u_q.u_sched.i_empty_end.value) == 1

    cocotb.start_soon(watch())
    b.src.slow = 0
    for lead in range(d - 5, d + 4):
        await b.configure(drain=False, max_packet=0, spill=True, offset=0)
        await b.submit((d,))
        pk = b.packet(d + 1)
        while pk.taken == 0:
            await RisingEdge(dut.clk)
        await ClockCycles(dut.clk, lead)
        await b.cmd("STOP")
        qs = await b.wait_for("QUIESCENT", lambda qs: b.st(qs) == QST["QUIESCENT"], limit=20000)
        await b.consume()
        assert b.qfield(qs, "BUF_EMPTY") and b.cons == 1
        if empty_end:
            b.check(0, pk.data[:d], sof=True, eof=True, seen=d, truncated=True, aborted=True)
            break
        await b.global_reset()
    assert empty_end, "STOP sweep did not reach a separate zero-byte END at capacity"


@cocotb.test()
async def payload_errors(dut):
    """A NONHALT write error reports its own fragment while an ordinary error stops."""
    await start(dut)
    b = SpillBench(dut, random.Random(seed()))
    d = b.p.dwb
    length = d + int(b.dre)
    await b.configure(drain=False, max_packet=0, spill=True, offset=0, nonhalt=True)
    await b.submit((length, 2 * d), offset=1)
    addr, _, _ = b.bufs[0]
    b.mem.wr_err.append((addr, addr + length))
    pk = b.packet(length + d)
    await b.results(2)
    b.check(0, pk.data[:length], sof=True, eof=False, error=ERR["AXI_WR_PAYLOAD"])
    b.check(1, pk.data[length:], sof=False, eof=True, seen=len(pk.data))
    assert b.st(await b.qstatus()) == QST["RUNNING"]

    await b.cmd("STOP")
    await b.wait_for("QUIESCENT", lambda qs: b.st(qs) == QST["QUIESCENT"], limit=20000)
    await b.cmd("RESET", "DISABLED")
    await b.configure(drain=False, max_packet=0, spill=True, offset=0)
    await b.submit((length, 2 * d), offset=1)
    pk = b.packet(b.p.max_len)
    await b.wait_for("FAULT and MEM_QUIESCENT", lambda qs: b.st(qs) == QST["FAULT"] and
                     b.qfield(qs, "MEM_QUIESCENT"), limit=20000)
    await b.consume()
    assert b.cons == 1 and sfield(b.ents[0]["STATUS"], "CLASS") == ERR["AXI_WR_PAYLOAD"]
    assert b.ents[0]["ACTUAL_BYTES"] == length
    await b.cmd("RESET", "DISABLED")
    b.mem.wr_err.clear()
    await b.configure(drain=False, max_packet=0, spill=True, offset=0)
    await b.submit((2 * d,), offset=3)
    fresh = b.packet(d + 1)
    await b.results(1)
    b.check(0, fresh.data, sof=True, eof=True, seen=len(fresh.data))
