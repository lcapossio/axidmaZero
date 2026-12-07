# axidmaZero - cocotb tests for one PKT_TX queue block with its movers
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""tests/rtl/axidmaz_tb_txq.v: rtl/axidmaz_txq.v with a read mover, a
write mover and their arbiters, against an AXI memory and a stream sink.

A driver written to the ABI (abi.md sections 7 to 12) runs queue
lifetimes: CONFIGURE, ENABLE, packets posted in SQ order (gathers when
built), doorbells, CQ consumption, and one event per lifetime: none,
STOP/ENABLE (a packet cut by STOP is rewritten from its first unfetched
entry, abi.md section 9), a payload read error, a rejected entry, a failed
SQ fetch, a failed CQ or status write, an illegal doorbell, or a global
reset. Checked: every packet on the stream against its segments in
memory, in SQ order; every published CQ entry (COOKIE, sequences, bytes,
EPOCH, flags, class) against what its packet did on the stream; the
status record against CQ_PRODUCER; Q_STATUS (state, FAULT_CLASS,
MEM_QUIESCENT) and the fault record; after a fault: owed entries
published up to the boundary (abi.md section 12) and nothing younger
on the stream; RESET then a new lifetime. The blocks themselves are
scoreboarded against the model in their own benches; this one checks
the wiring and the queue as software sees it.
"""

import os
import random
import sys
from collections import deque
from pathlib import Path
from types import SimpleNamespace

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "model"))
from axidmazero_model import load_abi  # noqa: E402

ABI = load_abi()
M32 = (1 << 32) - 1
QCMD = ABI.enums["qcmd"]
QST = ABI.enums["qstate"]
ERR = ABI.enums["errclass"]
OPC = ABI.enums["opcode"]
HEARTBEAT_NS = 200_000
MEM_BYTES = 1 << 20
SQ_BASE, CQ_BASE, ST_BASE, PAY_BASE = 0x1000, 0x8000, 0xF000, 0x10000
SLVERR = 2


def seed():
    return int(os.environ.get("AXDZ_SEED", "1"))


def one(sig):
    """The signal is 1 (X and Z read as 0)."""
    v = sig.value
    return v.is_resolvable and int(v) != 0


def qoff(name):
    return ABI.qreg(name).offset


def sfield(word, name):
    return ABI.field_of(ABI.cq_status, name).get(word)


class Params:
    def __init__(self, dut):
        g = lambda n: int(getattr(dut, n).value)           # noqa: E731
        self.dwb = 1 << g("MM_BYTES_LOG2")
        self.stb = 1 << g("ST_BYTES_LOG2")
        self.max_len, self.max_gather = g("MAX_LEN"), g("MAX_GATHER")
        self.log2_max = g("RING_LOG2_MAX")
        self.saf = g("SAF")
        self.caps = frozenset(n for n, b in ABI.caps.items() if g("CAPS0") >> b & 1)
        self.slot = -(-self.max_len // 64) * 64             # payload bytes per SQ slot


class Memory:
    """Byte memory with error regions: an access that touches one gets
    SLVERR (reads per beat, writes per burst)."""

    def __init__(self):
        self.b = bytearray(MEM_BYTES)
        self.rd_err = []                # (lo, hi) half open
        self.wr_err = []

    def bad(self, regions, lo, hi):
        return any(lo < h and l < hi for l, h in regions)

    def read(self, a, n):
        assert 0 <= a and a + n <= MEM_BYTES, f"read outside memory {a:#x}+{n}"
        return bytes(self.b[a:a + n])

    def write(self, a, data):
        assert 0 <= a and a + len(data) <= MEM_BYTES, f"write outside memory {a:#x}"
        self.b[a:a + len(data)] = data


class Axi:
    """AXI4 slave on m_axi_*: random ready, gaps and latency; one ID, in
    order."""

    def __init__(self, dut, mem, p, rng, prefix="m_axi"):
        names = ("arready", "arvalid", "araddr", "arlen", "arsize",
                 "rdata", "rresp", "rlast", "rvalid", "rready",
                 "awready", "awvalid", "awaddr", "awlen", "awsize",
                 "wdata", "wstrb", "wlast", "wvalid", "wready", "bresp", "bready", "bvalid")
        self.dut = SimpleNamespace(clk=dut.clk, **{f"m_axi_{n}": getattr(dut, f"{prefix}_{n}") for n in names})
        self.mem, self.p, self.rng = mem, p, rng
        self.ar, self.aw, self.wq = deque(), deque(), deque()
        self.n_ar = self.n_aw = 0
        self.slow = 0.3
        self.aw_hold = False            # hold AWREADY low while W is still serviced
        self.w_hold = False             # hold WREADY low while AW is still serviced
        self.b_hold = False             # hold back write responses (released back to back)
        self.ar_stall_at = None         # ARREADY low once this many ARs are taken
        self.offered = set()            # addresses offered on AR (ARVALID seen)
        for s in ("arready", "rvalid", "awready", "wready", "bvalid"):
            getattr(self.dut, "m_axi_" + s).value = 0
        self.dut.m_axi_rlast.value = 0
        self.dut.m_axi_rresp.value = 0
        self.dut.m_axi_bresp.value = 0
        for f in (self.ar_loop, self.r_loop, self.aw_loop, self.w_loop, self.b_loop):
            cocotb.start_soon(f())

    def go(self):
        return self.rng.random() >= self.slow

    async def ar_loop(self):
        d = self.dut
        while True:
            await RisingEdge(d.clk)
            d.m_axi_arready.value = int(self.go() and (self.ar_stall_at is None or self.n_ar < self.ar_stall_at))
            await ReadOnly()
            if one(d.m_axi_arvalid):
                self.offered.add(int(d.m_axi_araddr.value))
            if one(d.m_axi_arvalid) and one(d.m_axi_arready):
                self.n_ar += 1
                self.ar.append((int(d.m_axi_araddr.value), int(d.m_axi_arlen.value) + 1,
                                int(d.m_axi_arsize.value)))

    async def r_loop(self):
        d, dwb = self.dut, self.p.dwb
        cur, i, held, ready = None, 0, False, False
        while True:
            await RisingEdge(d.clk)
            if held and ready:
                held = False
                i += 1
                if i == cur[1]:
                    cur = None
            if cur is None and self.ar:
                cur, i = self.ar.popleft(), 0
            if not held and cur is not None and self.go():
                a0, n, size = cur
                a = (a0 + (i << size)) & ~(dwb - 1)
                d.m_axi_rdata.value = int.from_bytes(self.mem.read(a, dwb), "little")
                lo = a0 + (i << size) if i else a0
                hi = ((a0 >> size) + i + 1) << size
                d.m_axi_rresp.value = SLVERR if self.mem.bad(self.mem.rd_err, lo, hi) else 0
                d.m_axi_rlast.value = int(i == n - 1)
                held = True
            d.m_axi_rvalid.value = int(held)
            await ReadOnly()
            ready = one(d.m_axi_rready)

    async def aw_loop(self):
        d = self.dut
        while True:
            await RisingEdge(d.clk)
            d.m_axi_awready.value = int(self.go() and not self.aw_hold)
            await ReadOnly()
            if one(d.m_axi_awvalid) and one(d.m_axi_awready):
                self.n_aw += 1
                self.aw.append((int(d.m_axi_awaddr.value), int(d.m_axi_awlen.value) + 1,
                                int(d.m_axi_awsize.value)))

    async def w_loop(self):
        d, dwb = self.dut, self.p.dwb
        beats, wi = [], 0
        while True:
            await RisingEdge(d.clk)
            d.m_axi_wready.value = int(self.go() and not self.w_hold)
            await ReadOnly()
            if one(d.m_axi_wvalid) and one(d.m_axi_wready):
                value = d.m_axi_wdata.value
                strb = int(d.m_axi_wstrb.value)
                data = int(value) if value.is_resolvable else sum(
                    int(value[8*j + 7:8*j]) << (8*j) for j in range(dwb) if strb >> j & 1)
                beats.append((data, strb, int(d.m_axi_wlast.value)))
                if beats[-1][2]:
                    self.wq.append(beats)
                    beats = []

    async def b_loop(self):
        d, dwb = self.dut, self.p.dwb
        held, ready = False, False
        while True:
            await RisingEdge(d.clk)
            if held and ready:
                held = False
            if not held and not self.b_hold and self.aw and self.wq and self.go():
                (a0, n, size), beats = self.aw.popleft(), self.wq.popleft()
                assert len(beats) == n, f"AW len {n} with {len(beats)} W beats"
                bad = self.mem.bad(self.mem.wr_err, a0, a0 + (n << size))
                for k, (data, strb, _) in enumerate(beats):
                    a = (a0 + (k << size)) & ~(dwb - 1)
                    raw = data.to_bytes(dwb, "little")
                    if not bad:
                        for j in range(dwb):
                            if strb >> j & 1:
                                self.mem.b[a + j] = raw[j]
                d.m_axi_bresp.value = SLVERR if bad else 0
                held = True
            d.m_axi_bvalid.value = int(held)
            await ReadOnly()
            ready = one(d.m_axi_bready)


class Sink:
    """m_axis: random TREADY; packets in arrival order as (bytes, tuser)."""

    def __init__(self, dut, p, rng):
        self.dut, self.p, self.rng = dut, p, rng
        self.packets, self.cur, self.user = [], bytearray(), False
        self.slow = 0.3
        self.last_beat = 0
        cocotb.start_soon(self.loop())

    def drop_partial(self):
        self.cur, self.user = bytearray(), False

    async def loop(self):
        d, stb = self.dut, self.p.stb
        cycle = 0
        while True:
            await RisingEdge(d.clk)
            cycle += 1
            d.m_axis_tready.value = int(self.rng.random() >= self.slow)
            await ReadOnly()
            if one(d.m_axis_tvalid) and one(d.m_axis_tready):
                self.last_beat = cycle
                keep = int(d.m_axis_tkeep.value)
                data = int(d.m_axis_tdata.value).to_bytes(stb, "little")
                n = bin(keep).count("1")
                assert keep == (1 << n) - 1, f"TKEEP {keep:#x} not contiguous from lane 0"
                self.cur += data[:n]
                self.user |= one(d.m_axis_tuser)
                if one(d.m_axis_tlast):
                    self.packets.append((bytes(self.cur), self.user))
                    self.drop_partial()


class Packet:
    def __init__(self, segs, meta):
        self.segs = segs                # [(seq, addr, len, cookie)]
        self.meta = meta
        self.data = b""                 # its segments' bytes
        self.wire = b""                 # what the stream should carry
        self.kind = "normal"            # or "reject"
        self.cuts = []                  # segments a STOP rewrote as a new SOP
        self.cq = {}                    # segment -> published CQ entry
        self.streamed, self.user = False, False

    @property
    def total(self):
        return sum(s[2] for s in self.segs)


class Bench:
    def __init__(self, dut, rng):
        self.dut, self.rng = dut, rng
        self.p = Params(dut)
        self.mem = Memory()
        self.axi = Axi(dut, self.mem, self.p, rng)
        self.sink = Sink(dut, self.p, rng)
        self.cycle = 0
        self.records = []
        cocotb.start_soon(self.watch())

    async def watch(self):
        d = self.dut
        # handshakes at the bench's boundaries must never be X
        xs = ("rm_cmd_valid", "rm_cmd_ready", "rm_res_valid", "wm_cmd_valid", "wm_cmd_ready",
              "m_axi_arvalid", "m_axi_rready", "m_axi_awvalid", "m_axi_wvalid", "m_axi_bready",
              "m_axis_tvalid", "irq")
        while True:
            await RisingEdge(d.clk)
            self.cycle += 1
            await ReadOnly()
            if one(d.rst_n):
                for n in xs:
                    assert getattr(d, n).value.is_resolvable, f"X on {n} at cycle {self.cycle}"
            if one(d.rec_valid):
                has_seq = int(d.rec_has_seq.value)
                self.records.append((int(d.rec_class.value), int(d.rec_n.value), has_seq,
                                     int(d.rec_seq.value) if has_seq else None, int(d.rec_resp.value)))

    # -- register port -------------------------------------------------
    async def wreg(self, name, val):
        d = self.dut
        await RisingEdge(d.clk)
        d.wr_addr.value = qoff(name)
        d.wr_data.value = val & M32
        d.wr_strb.value = 0xF
        d.wr_en.value = 1
        await RisingEdge(d.clk)
        d.wr_en.value = 0
        await RisingEdge(d.clk)

    async def rreg(self, name):
        d = self.dut
        await RisingEdge(d.clk)
        d.rd_addr.value = qoff(name)
        await RisingEdge(d.clk)
        await RisingEdge(d.clk)
        await ReadOnly()
        v = int(d.rd_data.value)
        await RisingEdge(d.clk)
        return v

    async def qstatus(self):
        return await self.rreg("Q_STATUS")

    def st(self, qs):
        return ABI.field_of(ABI.qreg("Q_STATUS").fields, "STATE").get(qs)

    def fclass(self, qs):
        return ABI.field_of(ABI.qreg("Q_STATUS").fields, "FAULT_CLASS").get(qs)

    def memq(self, qs):
        return ABI.field_of(ABI.qreg("Q_STATUS").fields, "MEM_QUIESCENT").get(qs)

    async def cmd(self, name, expect=None):
        await self.wreg("Q_CMD", QCMD[name])
        qs = await self.qstatus()
        if expect is not None:
            assert self.st(qs) == QST[expect], \
                f"{name}: state {QST.name_of(self.st(qs))}, expected {expect} (Q_STATUS {qs:#x})"
        return qs

    # -- lifetime --------------------------------------------------------
    async def configure(self):
        p, rng = self.p, self.rng
        self.sq_log2 = rng.randint(4, min(p.log2_max, 6))
        self.cq_log2 = rng.randint(4, min(p.log2_max, 6))
        epoch = rng.getrandbits(32)
        self.epoch = epoch if "EPOCH_ECHO" in p.caps else 0     # ignored without EPOCH_ECHO
        self.mem.write(SQ_BASE, bytes(32 << self.sq_log2))
        self.mem.write(CQ_BASE, bytes(32 << self.cq_log2))
        self.mem.write(ST_BASE, bytes(64))
        for name, v in (("SQ_BASE_LO", SQ_BASE), ("SQ_BASE_HI", 0), ("CQ_BASE_LO", CQ_BASE), ("CQ_BASE_HI", 0),
                        ("STATUS_ADDR_LO", ST_BASE), ("STATUS_ADDR_HI", 0),
                        ("RING_SIZE", self.sq_log2 | self.cq_log2 << 8), ("EPOCH", epoch),
                        ("MAX_PACKET", 0), ("Q_CFG", 0)):
            await self.wreg(name, v)
        await self.cmd("CONFIGURE", "CONFIGURED")
        await self.cmd("ENABLE", "RUNNING")
        self.prod = 0                   # SQ producer (sequence)
        self.cons = 0                   # CQ consumer
        self.entries = []               # per sequence: (packet index, segment index)
        self.packets = []
        self.sent0 = len(self.sink.packets)
        self.arm = None                 # called with the new packets before their doorbell

    def seg_limit(self):
        return min(self.p.max_gather, 1 << self.sq_log2, 1 << self.cq_log2, self.rng.choice([1, 2, 4, 16]))

    def new_packet(self, bad=False):
        """Writes one packet's SQ entries and payload; returns it."""
        p, rng = self.p, self.rng
        n = rng.randint(1, self.seg_limit())
        segs, left = [], p.max_len
        meta = rng.getrandbits(32)
        for k in range(n):
            last = k == n - 1
            words_left = (left - 1) // p.dwb
            if not last and words_left >= 1:
                ln = p.dwb * rng.randint(1, min(words_left, rng.choice([1, 4, 64, 1 << 10])))
            else:
                last = True
                ln = rng.choice([1, rng.randint(1, min(64, left)), rng.randint(1, left)])
            left -= ln
            seq = self.prod + len(segs)
            slot = seq & ((1 << self.sq_log2) - 1)
            off = p.dwb * rng.randint(0, (p.slot - ln) // p.dwb)
            addr = PAY_BASE + slot * p.slot + off
            segs.append((seq, addr, ln, rng.getrandbits(32)))
            if last:
                break
        pk = Packet(segs, meta)
        for k, (seq, addr, ln, cookie) in enumerate(segs):
            self.mem.write(addr, bytes(rng.getrandbits(8) for _ in range(ln)))
            # without TX_METADATA segments may differ: METADATA is ignored
            m = meta if k == 0 or "TX_METADATA" in p.caps else rng.getrandbits(32)
            self.write_entry(seq, addr, ln, cookie, k == 0, k == len(segs) - 1, m)
        pk.data = pk.wire = b"".join(self.mem.read(a, ln) for _, a, ln, _ in segs)
        if bad:
            k = rng.randrange(len(segs))
            pk.bad, pk.kind, pk.wire = k, "reject", None
            self.write_entry(segs[k][0], segs[k][1], 0, segs[k][3], k == 0, k == len(segs) - 1, meta)
        for k in range(len(segs)):
            self.entries.append((len(self.packets), k))
        self.packets.append(pk)
        self.prod += len(segs)
        return pk

    def write_entry(self, seq, addr, ln, cookie, sop, eop, meta):
        ctrl = OPC["PKT"] | (sop << 8) | (eop << 9)
        e = ABI.pkt_sq.pack({"SRC_ADDR": addr, "DST_ADDR": 0, "LENGTH": ln, "COOKIE": cookie,
                             "CONTROL": ctrl, "METADATA": meta})
        self.mem.write(SQ_BASE + 32 * (seq & ((1 << self.sq_log2) - 1)), e)

    def room(self):
        """Entries that can be posted: a slot (and its payload buffer) is
        reused only once its CQ entry is consumed."""
        return (1 << self.sq_log2) - (self.prod - self.cons)

    async def post(self, count, bad_at=None):
        """Posts up to count packets whose entries fit, then rings."""
        posted = 0
        while posted < count and self.room() >= min(self.p.max_gather, 1 << self.sq_log2, 1 << self.cq_log2):
            self.new_packet(bad=bad_at == posted)
            posted += 1
        if posted:
            if self.arm is not None and self.arm(self.packets[-posted:]):
                self.arm = None
            await self.wreg("SQ_PRODUCER", self.prod)
        return posted

    async def consume(self):
        """Reads the published entries; returns how many."""
        prod = await self.rreg("CQ_PRODUCER")
        n = (prod - self.cons) & M32
        assert n <= 1 << self.cq_log2, f"CQ_PRODUCER {prod} with consumer {self.cons}"
        assert self.cons + n <= self.prod, f"CQ_PRODUCER {prod} past the SQ producer {self.prod}"
        for seq in range(self.cons, self.cons + n):
            raw = self.mem.read(CQ_BASE + 32 * (seq & ((1 << self.cq_log2) - 1)), 32)
            self.check_entry(seq, ABI.pkt_cq.unpack(raw))
        if n:
            self.cons += n
            await self.wreg("CQ_CONSUMER", self.cons)
        return n

    def check_entry(self, seq, e):
        k, si = self.entries[seq]
        pk = self.packets[k]
        sq, addr, ln, cookie = pk.segs[si]
        assert sq == seq
        where = f"CQ entry {seq} (packet {k} segment {si}/{len(pk.segs)})"
        assert e["COOKIE"] == cookie, f"{where}: COOKIE {e['COOKIE']:#x}, expected {cookie:#x}"
        assert e["SQ_SEQ"] == seq and e["CQ_SEQ"] == seq, f"{where}: sequences {e['SQ_SEQ']}/{e['CQ_SEQ']}"
        assert e["EPOCH"] == self.epoch, f"{where}: EPOCH {e['EPOCH']:#x}"
        assert e["METADATA"] == 0, f"{where}: METADATA {e['METADATA']:#x}"
        s = e["STATUS"]
        sop, eop = si == 0 or si in pk.cuts, si == len(pk.segs) - 1
        assert sfield(s, "SOF") == sop and sfield(s, "EOF") == eop, f"{where}: STATUS {s:#x} SOF/EOF"
        assert not sfield(s, "BAD_FRAME") and not sfield(s, "TRUNCATED"), f"{where}: STATUS {s:#x}"
        pk.cq[si] = e

    # -- checks against the stream --------------------------------------
    def sent(self):
        return self.sink.packets[self.sent0:]

    def stream_order(self):
        """The stream carried the posted packets that go on it in SQ order,
        each exactly once: a prefix of them (a fault drops the rest)."""
        sent = self.sent()
        expect = [pk for pk in self.packets if pk.kind == "normal"]
        for i, (data, user) in enumerate(sent):
            assert i < len(expect), f"stream packet {i} ({len(data)} bytes) was never posted"
            pk = expect[i]
            assert data == pk.wire, \
                f"stream packet {i}: {len(data)} bytes, expected {len(pk.wire)} (segments {pk.segs})"
            pk.streamed, pk.user = True, user
        return sent

    def check_clean(self):
        """No fault: every packet sent once and completed OK."""
        sent = self.stream_order()
        for k, pk in enumerate(self.packets):
            assert pk.streamed, f"packet {k} not on the stream"
            assert not pk.user, f"packet {k} has TUSER"
        for seq in range(self.cons):
            k, si = self.entries[seq]
            pk = self.packets[k]
            e = pk.cq[si]
            s = e["STATUS"]
            if pk.cuts and si < pk.cuts[-1]:
                assert sfield(s, "ABORTED") and not sfield(s, "ERROR"), \
                    f"entry {seq}: cut by STOP, STATUS {s:#x}"
                continue
            assert not sfield(s, "ABORTED") and not sfield(s, "ERROR"), f"entry {seq}: STATUS {s:#x}"
            assert e["ACTUAL_BYTES"] == pk.segs[si][2], f"entry {seq}: ACTUAL_BYTES {e['ACTUAL_BYTES']}"
            want = len(pk.wire) if si == len(pk.segs) - 1 else 0
            assert e["PACKET_BYTES"] == want, f"entry {seq}: PACKET_BYTES {e['PACKET_BYTES']}, expected {want}"
        return sent

    def check_fault(self, fseq, cls, published=True):
        """After a fault: the published entries are contiguous from 0; with
        an entry (fseq) they end with it, ERROR (never ABORTED) and its
        class; without, all of them are completed packets that left the
        stream. A packet on the stream reports its own results; one not on
        it is ABORTED. With an entry nothing younger left the stream;
        without, at most the packet already on it when the fault came,
        unless publication failed (published False): packets completed
        after the failed write are never published."""
        self.stream_order()
        n = self.cons
        if fseq is not None:
            assert n == fseq + 1, f"{n} entries published, the faulting entry is {fseq}"
        for seq in range(n):
            k, si = self.entries[seq]
            pk = self.packets[k]
            e, s = pk.cq[si], pk.cq[si]["STATUS"]
            on = pk.streamed
            if pk.cuts and si < pk.cuts[-1]:
                assert sfield(s, "ABORTED") and not sfield(s, "ERROR"), f"entry {seq}: cut by STOP, STATUS {s:#x}"
                continue
            if seq == fseq:
                assert sfield(s, "ERROR") and sfield(s, "CLASS") == cls and not sfield(s, "ABORTED"), \
                    f"faulting entry {seq}: STATUS {s:#x}, expected ERROR class {cls:#x}"
                continue
            assert not sfield(s, "ERROR"), f"entry {seq}: STATUS {s:#x}"
            if fseq is None:
                assert on and not sfield(s, "ABORTED"), f"entry {seq} (no-entry fault): STATUS {s:#x}, on {on}"
            else:
                assert bool(sfield(s, "ABORTED")) == (not on), f"entry {seq}: STATUS {s:#x}, on the stream {on}"
            if on:
                assert e["ACTUAL_BYTES"] == pk.segs[si][2], f"entry {seq}: ACTUAL_BYTES {e['ACTUAL_BYTES']}"
                want = len(pk.wire) if si == len(pk.segs) - 1 else 0
                assert e["PACKET_BYTES"] == want, f"entry {seq}: PACKET_BYTES {e['PACKET_BYTES']}"
        if fseq is not None:
            kf = self.entries[fseq][0]
            for k, pk in enumerate(self.packets[kf + 1:], kf + 1):
                assert not pk.streamed, f"packet {k} is past the boundary but on the stream"
        elif published:
            last = self.entries[n - 1][0] if n else -1
            streamed = [k for k, pk in enumerate(self.packets) if pk.streamed]
            assert all(k <= last + 1 for k in streamed), f"packets {streamed} streamed, {last} published"


    def check_status_record(self):
        """The record matches what was consumed (nothing published: never
        written)."""
        if self.cons == 0:
            return
        st = ABI.status_record.unpack(self.mem.read(ST_BASE, 64))
        assert st["CQ_PRODUCER"] == self.cons, f"status record CQ_PRODUCER {st['CQ_PRODUCER']}, CQ {self.cons}"
        assert st["EPOCH"] == self.epoch, f"status record EPOCH {st['EPOCH']:#x}"

    async def idle_stream(self, cycles=64):
        while self.cycle - self.sink.last_beat < cycles or one(self.dut.m_axis_tvalid):
            await RisingEdge(self.dut.clk)

    async def wait_for(self, what, pred, limit=200_000):
        t0 = self.cycle
        while True:
            await self.consume()
            qs = await self.qstatus()
            if pred(qs):
                return qs
            assert self.cycle - t0 < limit, f"timeout waiting for {what} (Q_STATUS {qs:#x})"
            await ClockCycles(self.dut.clk, self.rng.randint(1, 40))

    async def global_reset(self):
        d = self.dut
        await RisingEdge(d.clk)
        d.g_cancel.value = 1
        self.sink.drop_partial()
        t0, calm = self.cycle, 0
        while calm < 4:
            await RisingEdge(d.clk)
            await ReadOnly()
            calm = calm + 1 if (one(d.g_quiet) and one(d.g_idle)) else 0
            assert self.cycle - t0 < 100_000, "global reset never quiet"
        await RisingEdge(d.clk)
        d.g_done.value = 1
        await RisingEdge(d.clk)
        d.g_done.value = 0
        d.g_cancel.value = 0
        self.sink.drop_partial()
        await ClockCycles(d.clk, 4)
        qs = await self.qstatus()
        assert self.st(qs) == QST["DISABLED"], f"after a global reset: Q_STATUS {qs:#x}"
        assert await self.rreg("SQ_CONSUMER") == 0 and await self.rreg("CQ_PRODUCER") == 0


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())

    async def heartbeat():
        while True:
            await Timer(HEARTBEAT_NS, unit="ns")
            dut._log.info("heartbeat: sim alive")
    cocotb.start_soon(heartbeat())
    for s in ("wr_en", "wr_addr", "wr_data", "wr_strb", "rd_addr", "g_cancel", "g_done", "tick_us", "watchdog_us", "m_axis_tready",
              "m_axi_arready", "m_axi_rvalid", "m_axi_rdata", "m_axi_rresp", "m_axi_rlast", "m_axi_awready",
              "m_axi_wready", "m_axi_bvalid", "m_axi_bresp"):
        getattr(dut, s).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


EVENTS = ("none", "none", "stop", "payload", "reject", "fetch", "cq", "status", "bell", "greset")


async def lifetime(b, event):
    rng = b.rng
    await b.configure()
    b.records.clear()
    target = rng.randint(4, 40)
    fault = {}                          # fseq, cls once armed

    def arm(new):
        """Installs the lifetime's error on the newest packets, before
        their doorbell; True once installed."""
        if len(b.packets) < target // 2:
            return False
        pk = new[-1]
        if event == "reject":
            pk = next((q for q in new if q.kind == "reject"), None)
            if pk is None:
                return False
            fault.update(fseq=pk.segs[pk.bad][0], cls=ERR["DESC_MALFORMED"])
        elif event == "payload":
            seq, addr, ln, _ = pk.segs[rng.randrange(len(pk.segs))]
            b.mem.rd_err.append((addr, addr + ln))
            fault.update(fseq=seq, cls=ERR["AXI_RD_PAYLOAD"])
        elif event == "fetch":
            a = SQ_BASE + 32 * (pk.segs[0][0] & ((1 << b.sq_log2) - 1))
            b.mem.rd_err.append((a, a + 32))
            fault.update(fseq=None, cls=ERR["AXI_RD_SQ"])
        elif event == "cq":
            a = CQ_BASE + 32 * (pk.segs[0][0] & ((1 << b.cq_log2) - 1))
            b.mem.wr_err.append((a, a + 32))
            fault.update(fseq=None, cls=ERR["AXI_WR_CQ"])
        else:
            b.mem.wr_err.append((ST_BASE, ST_BASE + 64))
            fault.update(fseq=None, cls=ERR["AXI_WR_STATUS"])
        return True

    if event in ("reject", "payload", "fetch", "cq", "status"):
        b.arm = arm
    posted, t_prog, last = 0, b.cycle, (0, 0)
    while posted < target:
        bad = 0 if event == "reject" and b.arm is not None and len(b.packets) >= target // 2 else None
        posted += await b.post(rng.randint(1, 4), bad_at=bad)
        if (posted, b.cons) != last:
            t_prog, last = b.cycle, (posted, b.cons)
        elif b.cycle - t_prog > 100_000:
            qs = await b.qstatus()
            for seq in range(max(0, b.cons - 2), b.prod):
                k, si = b.entries[seq]
                raw = b.mem.read(SQ_BASE + 32 * (seq & ((1 << b.sq_log2) - 1)), 32)
                b.dut._log.warning(f"seq {seq} packet {k} seg {si} kind {b.packets[k].kind} "
                                   f"cuts {b.packets[k].cuts}: {ABI.pkt_sq.unpack(raw)}")
            b.dut._log.warning(f"records {b.records}; sq_log2 {b.sq_log2} cq_log2 {b.cq_log2}")
            for r in b.records:
                if r[2] and r[3] < len(b.entries):
                    pk = b.packets[b.entries[r[3]][0]]
                    b.dut._log.warning(f"record packet: {[(sq, hex(a), ln) for sq, a, ln, _ in pk.segs]} "
                                       f"total {pk.total}")
            raise AssertionError(f"no progress: posted {posted}, prod {b.prod}, CQ consumer {b.cons}, "
                                 f"SQ_CONSUMER {await b.rreg('SQ_CONSUMER')}, "
                                 f"CQ_PRODUCER {await b.rreg('CQ_PRODUCER')}, Q_STATUS {qs:#x}, "
                                 f"SQ_PRODUCER {await b.rreg('SQ_PRODUCER')}, AR {b.axi.n_ar}, AW {b.axi.n_aw}")
        if event == "bell" and posted >= target // 2 and not fault:
            # an advance past the ring: ignored, SEQ_ILLEGAL
            await b.wreg("SQ_PRODUCER", b.prod + (1 << b.sq_log2) + 1 + rng.randint(0, 5))
            fault.update(fseq=None, cls=ERR["SEQ_ILLEGAL"])
        if event == "greset" and posted >= target // 2:
            await ClockCycles(b.dut.clk, rng.randint(0, 300))
            await b.global_reset()
            return
        if event == "stop" and rng.random() < 0.3:
            await stop_enable(b)
        await ClockCycles(b.dut.clk, rng.randint(0, 200))
        await b.consume()
        if fault and b.st(await b.qstatus()) == QST["FAULT"]:
            break
    if not fault:
        await b.wait_for("all completions", lambda qs: b.cons == b.prod)
        await b.idle_stream()
        b.check_clean()
        b.check_status_record()
        await b.cmd("STOP")
        await b.wait_for("QUIESCENT", lambda qs: b.st(qs) == QST["QUIESCENT"])
        await b.cmd("RESET", "DISABLED")
        return
    # a fault: consume until memory-quiescent, then RESET
    fseq, cls = fault["fseq"], fault["cls"]
    qs = await b.wait_for("FAULT and MEM_QUIESCENT", lambda qs: b.st(qs) == QST["FAULT"] and b.memq(qs))
    await ClockCycles(b.dut.clk, 50)
    await b.consume()
    await b.idle_stream()
    assert b.fclass(qs) == cls, f"FAULT_CLASS {b.fclass(qs):#x}, expected {cls:#x} ({event})"
    b.check_fault(fseq, cls, published=event not in ("cq", "status"))
    if event not in ("cq", "status"):
        b.check_status_record()
    assert any(r[0] == cls for r in b.records), f"no fault record of class {cls:#x}: {b.records}"
    for r in b.records:
        if r[0] in (ERR["AXI_RD_PAYLOAD"], ERR["AXI_RD_SQ"], ERR["AXI_WR_CQ"], ERR["AXI_WR_STATUS"]):
            assert r[4] == SLVERR, f"fault record RESP {r[4]}"
        if r[0] == cls and fseq is not None:
            assert r[2] and r[3] == fseq, f"fault record sequence {r}"
    b.mem.rd_err.clear()
    b.mem.wr_err.clear()
    b.arm = None
    await b.cmd("RESET", "DISABLED")


async def stop_enable(b):
    """STOP; consume until QUIESCENT; rewrite a packet cut by STOP from its
    first unfetched entry (abi.md section 9: a continuation without SOP
    would be DESC_MALFORMED); ENABLE."""
    await b.cmd("STOP")
    await b.wait_for("QUIESCENT", lambda qs: b.st(qs) == QST["QUIESCENT"])
    fetched = await b.rreg("SQ_CONSUMER")
    assert fetched <= b.prod
    if fetched < b.prod:
        k, si = b.entries[fetched]
        pk = b.packets[k]
        if si:
            # the fetched head completes ABORTED and never leaves; the rest
            # becomes its own packet
            pk.cuts.append(si)
            rest = pk.segs[si:]
            for j, (seq, addr, ln, cookie) in enumerate(rest):
                b.write_entry(seq, addr, ln, cookie, j == 0, j == len(rest) - 1, pk.meta)
            pk.wire = b"".join(b.mem.read(a, ln) for _, a, ln, _ in rest)
    await b.cmd("ENABLE", "RUNNING")


@cocotb.test()
async def lifetimes(dut):
    """Queue lifetimes with one event each (none, STOP/ENABLE, faults,
    global reset) against the ABI as software sees it."""
    await start(dut)
    rng = random.Random(seed())
    b = Bench(dut, rng)
    order = list(EVENTS) * 2
    rng.shuffle(order)
    for i, event in enumerate(order):
        b.axi.slow = rng.choice([0.0, 0.3, 0.7])
        b.sink.slow = rng.choice([0.0, 0.3, 0.9])
        dut._log.info(f"lifetime {i}: {event} (AXI slow {b.axi.slow}, sink slow {b.sink.slow})")
        await lifetime(b, event)
