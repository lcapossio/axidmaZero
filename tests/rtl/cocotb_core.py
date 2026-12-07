# axidmaZero - cocotb tests for the stage 1 core (rtl/axidmaz_core.v)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""rtl/axidmaz_core.v as software and the stream peers see it: the
AXI4-Lite slave, queue 0 PKT_TX on m_axis, queue 1 PKT_RX on s_axis, one
AXI4 master on a random-latency memory with error regions.

The queue blocks are checked lifetime by lifetime in their own benches;
this one checks what the core adds: the register apertures, the shared
movers and arbiters with both queues busy at once, the global reset
(GLOBAL_CTRL.RESET, RESET_BUSY, the stream reset), the watchdog against
WATCHDOG_US and the microsecond tick, the fault record (queue, class,
FAULT_SEQ, FAULT_ADDR, OVERFLOW, W1C), IRQ_PENDING and the irq output,
and the counters. Tests:

  - traffic: TX packets and RX packets at the same time, every packet
    on the stream and in its buffer, every CQ entry, the status records,
    the counters, GLOBAL_STATUS.
  - interrupts: a CQ notification armed with IRQ_ARM and a FAULT cause,
    IRQ_PENDING, IRQ_EN, W1C.
  - global_reset_mid_traffic: RESET while both queues move data; queue
    writes wait for RESET_BUSY; both queues DISABLED with their indices
    and counters cleared; stream_rst; no fault recorded; a clean lifetime
    after it.
  - watchdog: idle RUNNING queues never fault; a sink that stops taking
    data faults queue 0, a packet without TLAST faults queue 1, both
    with WATCHDOG, FAULT_ADDR 0, around WATCHDOG_US.
  - fault_record: an RX entry rejected (DESC_MALFORMED, its SQ slot as
    FAULT_ADDR), then a TX payload read error while the record is held
    (OVERFLOW, record unchanged), W1C, a TX payload read error recorded
    with its first failing byte.
"""

import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer, with_timeout
from cocotbext.axi import AxiLiteBus, AxiLiteMaster

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cocotb_txq import ABI, ERR, M32, QCMD, QST, Axi, Memory, Sink, one, qoff, seed, sfield  # noqa: E402
from cocotb_rxq import ID_TAG, GUARD, Source, SPacket  # noqa: E402

OPC = ABI.enums["opcode"]
HEARTBEAT_NS = 200_000
TXQ, RXQ = 0, 1
# per queue: SQ, CQ, status record, payload slots
BASES = {TXQ: (0x1000, 0x2000, 0x3000, 0x10000), RXQ: (0x4000, 0x5000, 0x3040, 0x80000)}
LOG2 = 4                                # ring entries, log2
RUN_LIMIT = 3_000_000                   # clocks for one run of traffic
CNT_NAMES = [c["name"] for c in ABI.counters["names"]]


def mreg(name):
    return ABI.mreg(name).offset


def mfield(reg, name, word):
    return ABI.mreg(reg).field(name).get(word)


def mput(reg, name, v):
    return ABI.mreg(reg).field(name).put(v)


def qfield(name, word):
    return ABI.field_of(ABI.qreg("Q_STATUS").fields, name).get(word)


def irq_bit(name):
    return ABI.field_of(ABI.qreg("IRQ_STATUS").fields, name).put(1)


class Params:
    def __init__(self, dut):
        g = lambda n: int(getattr(dut, n).value)           # noqa: E731
        self.dwb = 1 << g("MM_BYTES_LOG2")
        self.stb = 1 << g("ST_BYTES_LOG2")
        self.max_len = g("MAX_LEN")
        self.counter_bits = g("COUNTER_BITS")
        self.clk_hz = g("CLK_HZ")
        self.caps = frozenset(n for n, b in ABI.caps.items() if g("CAPS0") >> b & 1)
        self.tx_slot = -(-self.max_len // 64) * 64
        self.rx_slot = -(-(self.max_len + 2 * self.dwb + 64) // 64) * 64


class TxSide:
    """Queue 0: single-entry packets posted in SQ order."""

    def __init__(self, b):
        self.b = b

    def configure_state(self):
        self.prod = self.cons = 0
        self.packets = []               # per sequence: (addr, len, cookie, data)
        self.sent0 = len(self.b.sink.packets)

    def room(self):
        return (1 << LOG2) - (self.prod - self.cons)

    def new_packet(self, n=None):
        b, p, rng = self.b, self.b.p, self.b.rng
        sq, _, _, pay = BASES[TXQ]
        seq = self.prod
        slot = seq & ((1 << LOG2) - 1)
        if n is None:
            n = rng.choice([rng.randint(1, 64), rng.randint(1, p.max_len)])
        addr = pay + slot * p.tx_slot + p.dwb * rng.randint(0, (p.tx_slot - n) // p.dwb)
        data = bytes(rng.getrandbits(8) for _ in range(n))
        b.mem.write(addr, data)
        cookie = rng.getrandbits(32)
        e = ABI.pkt_sq.pack({"SRC_ADDR": addr, "DST_ADDR": 0, "LENGTH": n, "COOKIE": cookie,
                             "CONTROL": OPC["PKT"] | 1 << 8 | 1 << 9, "METADATA": rng.getrandbits(32)})
        b.mem.write(sq + 32 * slot, e)
        self.packets.append((addr, n, cookie, data))
        self.prod += 1
        return seq

    async def ring(self):
        await self.b.qw(TXQ, "SQ_PRODUCER", self.prod)

    async def consume(self, check=True):
        b = self.b
        _, cq, _, _ = BASES[TXQ]
        prod = await b.qr(TXQ, "CQ_PRODUCER")
        n = (prod - self.cons) & M32
        assert self.cons + n <= self.prod, f"TX CQ_PRODUCER {prod} past the SQ producer {self.prod}"
        for seq in range(self.cons, self.cons + n):
            e = ABI.pkt_cq.unpack(b.mem.read(cq + 32 * (seq & ((1 << LOG2) - 1)), 32))
            if check:
                addr, ln, cookie, _ = self.packets[seq]
                s = e["STATUS"]
                where = f"TX CQ entry {seq}"
                assert e["COOKIE"] == cookie and e["SQ_SEQ"] == seq, f"{where}: {e}"
                assert e["EPOCH"] == b.epoch[TXQ], f"{where}: EPOCH {e['EPOCH']:#x}"
                assert sfield(s, "SOF") and sfield(s, "EOF") and not sfield(s, "ERROR") \
                    and not sfield(s, "ABORTED"), f"{where}: STATUS {s:#x}"
                assert e["ACTUAL_BYTES"] == ln and e["PACKET_BYTES"] == ln, f"{where}: {e}"
                b.cnt[TXQ]["PACKETS"] += 1
                b.cnt[TXQ]["BYTES"] += ln
        if n:
            self.cons += n
            await b.qw(TXQ, "CQ_CONSUMER", self.cons)
        return n

    def check_stream(self):
        sent = self.b.sink.packets[self.sent0:]
        assert len(sent) <= len(self.packets), f"{len(sent)} TX packets on the stream, {len(self.packets)} posted"
        for i, (data, user) in enumerate(sent):
            assert data == self.packets[i][3], f"TX stream packet {i}: {len(data)} bytes, expected " \
                                               f"{self.packets[i][1]}"
            assert not user, f"TX stream packet {i}: TUSER"
        return len(sent)

    async def run(self, count):
        b = self.b
        end = self.prod + count
        t0 = b.cycle
        while self.cons < end:
            assert b.cycle - t0 < RUN_LIMIT,                 f"{type(self).__name__}: {self.cons} of {end} consumed, Q_STATUS "                 f"{await b.qr(TXQ if self is b.tx else RXQ, 'Q_STATUS'):#x}"
            k = 0
            while self.prod < end and self.room() > 0 and k < b.rng.randint(1, 4):
                self.new_packet()
                k += 1
            if k:
                await self.ring()
            await self.consume()
            await ClockCycles(b.dut.clk, b.rng.randint(1, 30))
        assert self.check_stream() == end


class RxSide:
    """Queue 1: buffers of MAX_LEN, packets with a 4-byte id, DRAIN off
    (no packet is lost)."""

    def __init__(self, b):
        self.b = b

    def configure_state(self):
        self.prod = self.cons = 0
        self.bufs = []                  # per sequence: (addr, len, cookie)
        self.sent = []                  # packets queued on the source this lifetime
        self.next = 0

    def room(self):
        return (1 << LOG2) - (self.prod - self.cons)

    def post_one(self, bad=False):
        b, p = self.b, self.b.p
        sq, _, _, pay = BASES[RXQ]
        seq = self.prod
        slot = seq & ((1 << LOG2) - 1)
        addr = pay + slot * p.rx_slot
        cookie = b.rng.getrandbits(32)
        b.mem.write(addr, bytes([GUARD]) * p.rx_slot)
        e = ABI.pkt_sq.pack({"SRC_ADDR": 0, "DST_ADDR": addr, "LENGTH": p.max_len, "COOKIE": cookie,
                             "CONTROL": OPC["PKT"] | int(bad) << 8, "METADATA": 0})
        b.mem.write(sq + 32 * slot, e)
        self.bufs.append((addr, p.max_len, cookie))
        self.prod += 1
        return seq

    async def ring(self):
        await self.b.qw(RXQ, "SQ_PRODUCER", self.prod)

    def send(self, n=None, err_at=None):
        b, p, rng = self.b, self.b.p, self.b.rng
        idx = len(b.src_packets)
        if n is None:
            n = rng.choice([rng.randint(4, 64), rng.randint(4, p.max_len)])
        data = (ID_TAG | idx).to_bytes(4, "little") + bytes(rng.getrandbits(8) for _ in range(n - 4))
        pk = SPacket(idx, data, err_at)
        b.src_packets.append(pk)
        self.sent.append(pk)
        b.src.queue.append(pk)
        return pk

    async def consume(self, check=True):
        b = self.b
        _, cq, _, _ = BASES[RXQ]
        prod = await b.qr(RXQ, "CQ_PRODUCER")
        n = (prod - self.cons) & M32
        assert self.cons + n <= self.prod, f"RX CQ_PRODUCER {prod} past the SQ producer {self.prod}"
        for seq in range(self.cons, self.cons + n):
            e = ABI.pkt_cq.unpack(b.mem.read(cq + 32 * (seq & ((1 << LOG2) - 1)), 32))
            if check:
                addr, ln, cookie = self.bufs[seq]
                s = e["STATUS"]
                where = f"RX CQ entry {seq}"
                assert e["COOKIE"] == cookie and e["SQ_SEQ"] == seq, f"{where}: {e}"
                assert e["EPOCH"] == b.epoch[RXQ], f"{where}: EPOCH {e['EPOCH']:#x}"
                assert sfield(s, "SOF") and sfield(s, "EOF"), f"{where}: STATUS {s:#x}"
                for f in ("ERROR", "ABORTED", "TRUNCATED", "BAD_FRAME"):
                    assert not sfield(s, f), f"{where}: STATUS {s:#x}"
                pk = self.sent[self.next]
                self.next += 1
                got = b.mem.read(addr, e["ACTUAL_BYTES"])
                assert e["ACTUAL_BYTES"] == len(pk.data) == e["PACKET_BYTES"] and got == pk.data, \
                    f"{where}: {e['ACTUAL_BYTES']}/{e['PACKET_BYTES']} bytes, packet {pk.idx} has {len(pk.data)}"
                after = b.mem.read(addr + len(pk.data), b.p.rx_slot - len(pk.data))
                assert after == bytes([GUARD]) * len(after), f"{where}: bytes written past ACTUAL_BYTES"
                b.cnt[RXQ]["PACKETS"] += 1
                b.cnt[RXQ]["BYTES"] += len(pk.data)
        if n:
            self.cons += n
            await b.qw(RXQ, "CQ_CONSUMER", self.cons)
        return n

    async def run(self, count):
        b = self.b
        end = self.prod + count
        for _ in range(count):
            self.send()
        t0 = b.cycle
        while self.cons < end:
            assert b.cycle - t0 < RUN_LIMIT,                 f"{type(self).__name__}: {self.cons} of {end} consumed, Q_STATUS "                 f"{await b.qr(TXQ if self is b.tx else RXQ, 'Q_STATUS'):#x}"
            k = 0
            while self.prod < end and self.room() > 0 and k < b.rng.randint(1, 4):
                self.post_one()
                k += 1
            if k:
                await self.ring()
            await self.consume()
            await ClockCycles(b.dut.clk, b.rng.randint(1, 30))


class Bench:
    def __init__(self, dut, rng):
        self.dut, self.rng = dut, rng
        self.p = Params(dut)
        self.mem = Memory()
        self.axi = Axi(dut, self.mem, self.p, rng)
        self.q_axi = Axi(dut, self.mem, self.p, rng, prefix="m_axi_q") if "SPLIT_MASTER" in self.p.caps else None
        self.sink = Sink(dut, self.p, rng)
        self.life = 0
        self.src_packets = []
        self.src = Source(self, dut, self.p, rng)
        self.lite = AxiLiteMaster(AxiLiteBus.from_prefix(dut, "s_axil"), dut.clk, dut.rst_n,
                                  reset_active_level=False)
        self.tx, self.rx = TxSide(self), RxSide(self)
        self.epoch = {}
        self.cnt = {q: dict.fromkeys(CNT_NAMES, 0) for q in (TXQ, RXQ)}
        self.cycle = 0
        self.stream_rst_seen = False
        self.stream_rsts = 0            # stream_rst assertions
        self.ctrl_writes = []           # GLOBAL_CTRL writes executed: RESET_BUSY then
        self.irq_seen = False
        self.ars = []                   # AR bursts taken: (address, beats)
        self.aws = []                   # AW burst start addresses
        self.q_ars, self.q_aws = [], []
        self.p_ars, self.p_aws = [], []
        cocotb.start_soon(self.watch())

    async def watch(self):
        d = self.dut
        xs = ("s_axil_awready", "s_axil_wready", "s_axil_bvalid", "s_axil_arready", "s_axil_rvalid",
              "m_axi_arvalid", "m_axi_rready", "m_axi_awvalid", "m_axi_wvalid", "m_axi_bready",
              "m_axis_tvalid", "s_axis_tready", "irq", "stream_rst")
        rst_prev = False
        while True:
            await RisingEdge(d.clk)
            self.cycle += 1
            await ReadOnly()
            if not one(d.rst_n):
                continue
            for n in xs:
                assert getattr(d, n).value.is_resolvable, f"X on {n} at cycle {self.cycle}"
            # a queue write never lands while a global reset runs
            assert not (one(d.q_wr_en) and one(d.g_cancel)), f"queue write under g_cancel at cycle {self.cycle}"
            if one(d.u_csr.wr_ctrl):
                self.ctrl_writes.append(one(d.g_cancel))
            rst = one(d.stream_rst)
            if rst and not rst_prev:
                self.stream_rsts += 1
                # the stream peers reset: the source abandons its packet, the sink its partial one
                self.stream_rst_seen = True
                self.src.queue.clear()
                self.src.abandon = True
                self.sink.drop_partial()
            rst_prev = rst
            self.irq_seen |= one(d.irq)
            if one(d.m_axi_arvalid) and one(d.m_axi_arready):
                ar = (int(d.m_axi_araddr.value), int(d.m_axi_arlen.value) + 1)
                self.ars.append(ar)
                self.p_ars.append(ar)
            if one(d.m_axi_awvalid) and one(d.m_axi_awready):
                addr = int(d.m_axi_awaddr.value)
                self.aws.append(addr)
                self.p_aws.append(addr)
                assert int(d.m_axi_awcache.value) & 1 == 0
            if one(d.m_axi_q_arvalid) and one(d.m_axi_q_arready):
                ar = (int(d.m_axi_q_araddr.value), int(d.m_axi_q_arlen.value) + 1)
                self.ars.append(ar)
                self.q_ars.append(ar)
            if one(d.m_axi_q_awvalid) and one(d.m_axi_q_awready):
                addr = int(d.m_axi_q_awaddr.value)
                self.aws.append(addr)
                self.q_aws.append(addr)
                assert int(d.m_axi_q_awcache.value) & 1 == 0

    # -- registers -------------------------------------------------------
    async def rd(self, addr):
        r = await self.lite.read(addr, 4)
        assert r.resp == 0, f"read {addr:#x}: resp {r.resp}"
        return int.from_bytes(r.data, "little")

    async def wr(self, addr, v):
        r = await self.lite.write(addr, (v & M32).to_bytes(4, "little"))
        assert r.resp == 0, f"write {addr:#x}: resp {r.resp}"

    def qaddr(self, q, name):
        return 0x1000 + q * 0x400 + qoff(name)

    async def qw(self, q, name, v):
        await self.wr(self.qaddr(q, name), v)

    async def qr(self, q, name):
        return await self.rd(self.qaddr(q, name))

    async def qstate(self, q):
        return qfield("STATE", await self.qr(q, "Q_STATUS"))

    async def cmd(self, q, name, expect):
        await self.qw(q, "Q_CMD", QCMD[name])
        qs = await self.qr(q, "Q_STATUS")
        assert qfield("STATE", qs) == QST[expect], \
            f"queue {q} {name}: state {QST.name_of(qfield('STATE', qs))}, expected {expect} (Q_STATUS {qs:#x})"

    async def configure(self, q, q_cfg=0):
        sq, cq, st, _ = BASES[q]
        self.mem.write(sq, bytes(32 << LOG2))
        self.mem.write(cq, bytes(32 << LOG2))
        self.mem.write(st, bytes(64))
        epoch = self.rng.getrandbits(32)
        # without EPOCH_ECHO the write is ignored and every echo is 0
        self.epoch[q] = epoch if "EPOCH_ECHO" in self.p.caps else 0
        for name, v in (("SQ_BASE_LO", sq), ("SQ_BASE_HI", 0), ("CQ_BASE_LO", cq), ("CQ_BASE_HI", 0),
                        ("STATUS_ADDR_LO", st), ("STATUS_ADDR_HI", 0), ("RING_SIZE", LOG2 | LOG2 << 8),
                        ("EPOCH", epoch), ("MAX_PACKET", 0), ("Q_CFG", q_cfg)):
            await self.qw(q, name, v)
        assert await self.qr(q, "EPOCH") == self.epoch[q]
        await self.cmd(q, "CONFIGURE", "CONFIGURED")
        await self.cmd(q, "ENABLE", "RUNNING")
        (self.tx if q == TXQ else self.rx).configure_state()
        self.cnt[q] = dict.fromkeys(CNT_NAMES, 0)
        if q == RXQ:
            self.life += 1

    def check_status_record(self, q, cons):
        if cons:
            st = ABI.status_record.unpack(self.mem.read(BASES[q][2], 64))
            assert st["CQ_PRODUCER"] == cons and st["EPOCH"] == self.epoch[q], f"queue {q} status record {st}"

    async def counters(self, q):
        await self.qw(q, "CNT_SNAPSHOT", 1)
        out = {}
        for i, name in enumerate(CNT_NAMES):
            a = self.qaddr(q, "Q_INFO") + ABI.counters["base"] + 8 * i
            out[name] = await self.rd(a) | await self.rd(a + 4) << 32
        return out

    async def check_counters(self, q, faults=0):
        got = await self.counters(q)
        if self.p.counter_bits == 0:
            assert all(v == 0 for v in got.values()), f"queue {q}: counters without CAPS0.COUNTERS {got}"
            return
        want = self.cnt[q]
        for name in ("PACKETS", "BYTES"):
            assert got[name] == want[name], f"queue {q} {name}: {got[name]}, expected {want[name]}"
        prod = self.tx.prod if q == TXQ else self.rx.prod
        assert got["SQ_FETCHES"] <= prod and got["SQ_FETCHES"] >= want["PACKETS"], \
            f"queue {q} SQ_FETCHES {got['SQ_FETCHES']}, posted {prod}"
        assert got["FAULTS"] == faults, f"queue {q} FAULTS {got['FAULTS']}, expected {faults}"
        for name in ("BAD_FRAME", "TRUNCATED", "EVENTS"):
            assert got[name] == 0, f"queue {q} {name}: {got[name]}"
        assert got["DROP_NORES"] == 0, f"queue {q} DROP_NORES {got['DROP_NORES']} with DRAIN off"
        if q == TXQ:
            assert got["NORES_CYCLES"] == 0, f"TX: {got}"

    async def fault_info(self):
        fi = await self.rd(mreg("FAULT_INFO"))
        await self.wr(mreg("SNAPSHOT"), 1)
        addr = await self.rd(mreg("FAULT_ADDR_LO")) | await self.rd(mreg("FAULT_ADDR_HI")) << 32
        return fi, await self.rd(mreg("FAULT_SEQ")), addr

    async def check_record(self, q, cls):
        """A fault of queue q, class cls, without SQ entry or address: in the
        record with FAULT_DETAIL, which otherwise reads 0."""
        fi, fseq, faddr = await self.fault_info()
        if "FAULT_DETAIL" not in self.p.caps:
            assert (fi, fseq, faddr) == (0, 0, 0), f"record without FAULT_DETAIL: {fi:#x} {fseq} {faddr:#x}"
            return
        assert mfield("FAULT_INFO", "VALID", fi) and mfield("FAULT_INFO", "QUEUE", fi) == q, f"FAULT_INFO {fi:#x}"
        assert mfield("FAULT_INFO", "CLASS", fi) == ERR[cls] and not mfield("FAULT_INFO", "OVERFLOW", fi), \
            f"FAULT_INFO {fi:#x}"
        assert fseq == 0 and faddr == 0, f"{cls} FAULT_SEQ {fseq} FAULT_ADDR {faddr:#x}"

    async def global_reset(self):
        self.stream_rst_seen = False
        await self.wr(mreg("GLOBAL_CTRL"), mput("GLOBAL_CTRL", "RESET", 1))
        # a queue write waits for RESET_BUSY to clear, so it lands after the reset
        await self.qw(TXQ, "IRQ_MASK", 0)
        gs = await self.rd(mreg("GLOBAL_STATUS"))
        assert not mfield("GLOBAL_STATUS", "RESET_BUSY", gs), f"queue write done, GLOBAL_STATUS {gs:#x}"
        assert mfield("GLOBAL_STATUS", "ALL_DISABLED", gs) and not mfield("GLOBAL_STATUS", "ANY_FAULT", gs), \
            f"after a global reset: GLOBAL_STATUS {gs:#x}"
        assert self.stream_rst_seen, "stream_rst never asserted"
        for q in (TXQ, RXQ):
            qs = await self.qr(q, "Q_STATUS")
            assert qfield("STATE", qs) == QST["DISABLED"], f"queue {q} after a global reset: Q_STATUS {qs:#x}"
            assert await self.qr(q, "SQ_CONSUMER") == 0 and await self.qr(q, "CQ_PRODUCER") == 0
            got = await self.counters(q)
            assert all(v == 0 for v in got.values()), f"queue {q}: counters after a global reset {got}"
        assert not qfield("RESYNC", await self.qr(RXQ, "Q_STATUS")), "a global reset clears RESYNC"

    async def wait_state(self, q, state, limit=200_000):
        t0 = self.cycle
        while await self.qstate(q) != QST[state]:
            assert self.cycle - t0 < limit, f"queue {q} never reached {state}"
            await ClockCycles(self.dut.clk, 20)
        return self.cycle - t0


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())

    async def heartbeat():
        while True:
            await Timer(HEARTBEAT_NS, unit="ns")
            dut._log.info("heartbeat: sim alive")
    cocotb.start_soon(heartbeat())
    for s in ("m_axis_tready", "s_axis_tvalid", "s_axis_tdata", "s_axis_tkeep", "s_axis_tlast", "s_axis_tuser",
              "m_axi_arready", "m_axi_rvalid", "m_axi_rdata", "m_axi_rresp", "m_axi_rlast", "m_axi_awready",
              "m_axi_wready", "m_axi_bvalid", "m_axi_bresp"):
        getattr(dut, s).value = 0
    dut.rst_n.value = 0
    b = Bench(dut, random.Random(seed()))
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    return b


async def traffic_both(b, ntx, nrx):
    t = cocotb.start_soon(b.tx.run(ntx))
    r = cocotb.start_soon(b.rx.run(nrx))
    await t
    await r


@cocotb.test()
async def dre_gather_and_reset(dut):
    if "DRE" not in Params(dut).caps:
        return
    b = await start(dut)
    sq, cq, _, payload = BASES[TXQ]
    chain_len = 1 << LOG2

    async def post_chain(lengths):
        data = bytearray()
        for i, n in enumerate(lengths):
            # Every segment uses its own buffer and nonzero lane offset.
            addr = payload + i * b.p.tx_slot + (i % (b.p.dwb - 1)) + 1
            piece = b.rng.randbytes(n)
            data.extend(piece)
            b.mem.write(addr, piece)
            flags = int(i == 0) << 8 | int(i == len(lengths) - 1) << 9
            desc = ABI.pkt_sq.pack({"SRC_ADDR": addr, "LENGTH": n,
                                    "COOKIE": 0x7200 + i, "CONTROL": OPC["PKT"] | flags})
            b.mem.write(sq + 32 * i, desc)
        await b.qw(TXQ, "SQ_PRODUCER", len(lengths))
        return bytes(data)

    await b.configure(TXQ)
    # The split 512-bit build has 16 command credits. Its 16 one-byte
    # segments cannot retire until the chain closes into one output beat.
    b.axi.slow = 0.8
    await post_chain([1] * chain_len)
    for _ in range(8_000):
        await RisingEdge(dut.clk)
        if one(dut.u_rd.g_dre.carry_valid):
            break
    else:
        raise AssertionError("the first short JOIN never reached the read packer")
    b.axi.ar_stall_at = b.axi.n_ar
    reset_task = cocotb.start_soon(b.global_reset())
    for _ in range(100):
        await RisingEdge(dut.clk)
        if one(dut.stream_rst):
            break
    assert one(dut.stream_rst)
    await ClockCycles(dut.clk, 12)
    assert one(dut.stream_rst), "global reset skipped the pending JOIN"
    b.axi.ar_stall_at = None
    b.axi.slow = 0.1
    await with_timeout(reset_task, 100_000, "ns")

    await b.configure(TXQ)
    lengths = [1] * (chain_len - 1) + [b.p.dwb + 3]
    sink_start = len(b.sink.packets)
    expected = await post_chain(lengths)
    for _ in range(2_000):
        if await b.qr(TXQ, "CQ_PRODUCER") == chain_len:
            break
    else:
        raise AssertionError("the gathered packet did not publish its completions")
    assert b.sink.packets[sink_start:] == [(expected, False)]
    for i, n in enumerate(lengths):
        cpl = ABI.pkt_cq.unpack(b.mem.read(cq + 32 * i, 32))
        assert cpl["SQ_SEQ"] == cpl["CQ_SEQ"] == i and cpl["COOKIE"] == 0x7200 + i
        assert cpl["ACTUAL_BYTES"] == n
        assert cpl["PACKET_BYTES"] == (len(expected) if i == chain_len - 1 else 0)
        status = cpl["STATUS"]
        assert sfield(status, "SOF") == int(i == 0)
        assert sfield(status, "EOF") == int(i == chain_len - 1)
        assert not sfield(status, "ERROR")


@cocotb.test()
async def traffic(dut):
    b = await start(dut)
    assert await b.rd(mreg("ID")) == ABI.meta["id"]
    assert mfield("QUEUE_INFO", "NUM_QUEUES", await b.rd(mreg("QUEUE_INFO"))) == 2
    assert await b.rd(mreg("CLK_HZ")) == b.p.clk_hz
    gs = await b.rd(mreg("GLOBAL_STATUS"))
    assert gs == mput("GLOBAL_STATUS", "ALL_DISABLED", 1), f"GLOBAL_STATUS {gs:#x} after reset"
    for q in (TXQ, RXQ):
        await b.configure(q)
    assert not mfield("GLOBAL_STATUS", "ALL_DISABLED", await b.rd(mreg("GLOBAL_STATUS")))
    for rnd in range(3):
        b.axi.slow = b.sink.slow = b.src.slow = b.rng.choice([0.0, 0.3, 0.7])
        await traffic_both(b, b.rng.randint(10, 40), b.rng.randint(10, 40))
        dut._log.info(f"round {rnd}: TX {b.tx.cons} RX {b.rx.cons} entries")
        for q, side in ((TXQ, b.tx), (RXQ, b.rx)):
            b.check_status_record(q, side.cons)
            await b.check_counters(q)
    fi, _, _ = await b.fault_info()
    assert not mfield("FAULT_INFO", "VALID", fi), f"FAULT_INFO {fi:#x} after clean traffic"
    assert await b.rd(mreg("IRQ_PENDING")) == 0 and not b.irq_seen


@cocotb.test()
async def queue_half_words_512(dut):
    """Exercise exact SQ reads and check that partial CQ writes preserve neighbors."""
    if Params(dut).dwb != 64:
        return
    b = await start(dut)
    await b.configure(TXQ)
    sq, cq, _, _ = BASES[TXQ]
    guard = bytes([GUARD]) * 32
    b.mem.write(cq, guard * (1 << LOG2))
    for slots, excluded, reads in ((1, 1, [(sq, 1)]),
                                   (1, 0, [(sq + 32, 1)]),
                                   (3, 5, [(sq + 64, 1), (sq + 128, 1)]),
                                   (3, 8, [(sq + 160, 1), (sq + 192, 1)])):
        b.mem.rd_err[:] = [(sq + 32 * excluded, sq + 32 * (excluded + 1))]
        first = b.tx.prod
        old_cq = b.mem.read(cq, 32 * first)
        b.ars.clear()
        for _ in range(slots):
            b.tx.new_packet(n=97)
        await b.tx.ring()
        for _ in range(200):
            await b.tx.consume()
            if b.tx.cons == b.tx.prod:
                break
            await ClockCycles(dut.clk, 10)
        assert b.tx.cons == b.tx.prod and b.tx.check_stream() == b.tx.prod
        assert [ar for ar in b.ars if sq <= ar[0] < sq + (32 << LOG2)] == reads
        assert b.mem.read(cq, 32 * first) == old_cq
        assert b.mem.read(cq + 32 * b.tx.prod, 32) == guard
        b.check_status_record(TXQ, b.tx.cons)


@cocotb.test()
async def split_master_ordering(dut):
    """Stall payload B while TX publishes and RX cannot expose its CQ."""
    if "SPLIT_MASTER" not in Params(dut).caps:
        return
    b = await start(dut)
    for q in (TXQ, RXQ):
        await b.configure(q)

    b.axi.b_hold = True
    b.rx.post_one()
    await b.rx.ring()
    b.rx.send(n=193)
    for _ in range(1000):
        if b.axi.wq:
            break
        await RisingEdge(dut.clk)
    assert b.axi.wq, "RX payload did not reach the stalled memory"
    await b.tx.run(1)
    b.check_status_record(TXQ, 1)
    _, rx_cq, rx_st, rx_payload = BASES[RXQ]
    assert any(a >= rx_payload for a in b.aws) and b.q_ars
    assert not any(a in (rx_cq, rx_st) for a in b.q_aws)
    assert await b.qr(RXQ, "CQ_PRODUCER") == 0

    b.q_axi.b_hold = True
    b.axi.b_hold = False
    for _ in range(200):
        if rx_cq in b.q_aws:
            break
        await ClockCycles(dut.clk, 5)
    assert rx_cq in b.q_aws and rx_st not in b.q_aws
    assert await b.qr(RXQ, "CQ_PRODUCER") == 0
    b.q_axi.b_hold = False
    for _ in range(200):
        if await b.rx.consume():
            break
        await ClockCycles(dut.clk, 5)
    assert b.rx.cons == 1 and rx_st in b.q_aws
    b.check_status_record(RXQ, 1)
    payload_base = BASES[TXQ][3]
    assert b.q_ars and b.q_aws and b.p_ars and b.p_aws
    assert all(a < payload_base for a, _ in b.q_ars)
    assert all(a < payload_base for a in b.q_aws)
    assert all(a >= payload_base for a, _ in b.p_ars)
    assert all(a >= payload_base for a in b.p_aws)

    b.q_axi.b_hold = True
    b.tx.new_packet(n=97)
    await b.tx.ring()
    for _ in range(1000):
        if b.q_axi.wq:
            break
        await RisingEdge(dut.clk)
    assert b.q_axi.wq, "TX completion did not reach the stalled queue memory"
    await b.wr(mreg("GLOBAL_CTRL"), mput("GLOBAL_CTRL", "RESET", 1))
    await ClockCycles(dut.clk, 30)
    assert mfield("GLOBAL_STATUS", "RESET_BUSY", await b.rd(mreg("GLOBAL_STATUS")))
    b.q_axi.b_hold = False
    for _ in range(200):
        if not mfield("GLOBAL_STATUS", "RESET_BUSY", await b.rd(mreg("GLOBAL_STATUS"))):
            break
    assert all([await b.qstate(TXQ) == QST["DISABLED"], await b.qstate(RXQ) == QST["DISABLED"]])


@cocotb.test()
async def shared_register_port(dut):
    if not int(dut.SERIAL_QUEUE.value):
        return
    b = await start(dut)
    regs = ("SQ_BASE_LO", "SQ_BASE_HI", "CQ_BASE_LO", "CQ_BASE_HI",
            "STATUS_ADDR_LO", "STATUS_ADDR_HI")
    for q in (TXQ, RXQ):
        for i, name in enumerate(regs):
            assert await b.qr(q, name) == 0
            addr = b.qaddr(q, name)
            await b.wr(addr, 0x81020040 | ((q * 6 + i) << 16))
            assert (await b.lite.write(addr + 1, bytes([0x90 + i]))).resp == 0
    for q in (TXQ, RXQ):
        for i, name in enumerate(regs):
            expect = 0x81020040 | ((q * 6 + i) << 16) | ((0x90 + i) << 8)
            assert await b.qr(q, name) == expect
        await b.cmd(q, "CONFIGURE", "DISABLED")  # nonzero high words
        for name in regs[1::2]:
            await b.qw(q, name, 0)
        await b.cmd(q, "CONFIGURE", "CONFIGURED")
        previous = await b.qr(q, "STATUS_ADDR_LO")
        await b.qw(q, "STATUS_ADDR_LO", 0)
        assert await b.qr(q, "STATUS_ADDR_LO") == previous
        await b.qw(q, "SQ_PRODUCER", q + 1)
        assert await b.qr(q, "SQ_PRODUCER") == q + 1
        if q == TXQ:
            await b.qw(q, "SQ_PRODUCER", 0)
        else:
            await b.qw(q, "CQ_CONSUMER", 1)
        await b.wait_state(q, "FAULT")
        assert qfield("FAULT_CLASS", await b.qr(q, "Q_STATUS")) == ERR["SEQ_ILLEGAL"]
        await b.cmd(q, "RESET", "DISABLED")
        assert await b.qr(q, "STATUS_ADDR_LO") == previous

    # Clear already populated RAM on hard reset and hold a read through
    # the scrub, so the first transaction cannot observe old contents.
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 4)
    dut.rst_n.value = 1
    first_read = cocotb.start_soon(b.qr(TXQ, "STATUS_ADDR_LO"))
    await ClockCycles(dut.clk, 12)
    assert not first_read.done()
    assert await first_read == 0
    for q in (TXQ, RXQ):
        for name in regs:
            assert await b.qr(q, name) == 0


@cocotb.test()
async def shared_region_boundaries(dut):
    """CONFIGURE scans all seven words while ordinary reads use the same bank."""
    if not int(dut.u_csr.SHARED_REGION_CHECK.value):
        return
    b = await start(dut)
    high = int(dut.RING_LOG2_MAX.value)
    async def configure(q, legal):
        await b.cmd(q, "CONFIGURE", "CONFIGURED" if legal else "DISABLED")
        if legal:
            await b.cmd(q, "RESET", "DISABLED")
        else:
            assert qfield("CMD_ERR", await b.qr(q, "Q_STATUS"))

    for q in (TXQ, RXQ):
        # The hard-reset RING_SIZE defaults must also be present in the bank.
        await configure(q, True)
        other = 1 - q
        marker = 0x18200000 | (q << 12)
        await b.qw(other, "SQ_BASE_LO", marker)
        for size in range(4, high + 1):
            await b.qw(q, "RING_SIZE", size | (size << 8))
            edge = (1 << 32) - (32 << size)
            for reg in ("SQ_BASE_LO", "CQ_BASE_LO"):
                await b.qw(q, reg, edge)
                # The exact upper endpoint is legal; another aligned slot is not.
                read = cocotb.start_soon(b.qr(other, "SQ_BASE_LO"))
                await configure(q, True)
                assert await read == marker
                await b.qw(q, reg, edge + 64)
                await configure(q, False)
                await b.qw(q, reg, 0)
        await b.qw(q, "STATUS_ADDR_LO", 0xffffffc0)
        await configure(q, True)
        for reg in ("SQ_BASE_HI", "CQ_BASE_HI", "STATUS_ADDR_HI"):
            addr = b.qaddr(q, reg) + 2
            await b.lite.write(addr, bytes([0xa5]))
            await configure(q, False)
            await b.lite.write(addr, bytes([0]))
            await configure(q, True)
        await b.qw(q, "STATUS_ADDR_LO", 0xffffffc4)
        await configure(q, False)
        await b.qw(q, "STATUS_ADDR_LO", 0)
        for sizes in (3 | (4 << 8), 4 | ((high + 1) << 8)):
            await b.qw(q, "RING_SIZE", sizes)
            await configure(q, False)
        await b.qw(q, "RING_SIZE", 4 | (4 << 8))


@cocotb.test()
async def shared_descriptor_lifetimes(dut):
    """Preserve an open TX gather across RX reset and a batched RX SQ error."""
    if not int(dut.SHARED_CHECK.value) or "TX_GATHER" not in Params(dut).caps:
        return
    b = await start(dut)
    await b.configure(TXQ)
    drain = ABI.qreg("Q_CFG").field("DRAIN").put(1)
    await b.configure(RXQ, q_cfg=drain)
    tx_sq, tx_cq, _, _ = BASES[TXQ]
    n1, n2 = 12, 19
    b.tx.new_packet(n1)
    b.tx.new_packet(n2)
    first = ABI.pkt_sq.unpack(b.mem.read(tx_sq, 32))
    second = ABI.pkt_sq.unpack(b.mem.read(tx_sq + 32, 32))
    first["CONTROL"] = OPC["PKT"] | 1 << 8
    second.update(CONTROL=OPC["PKT"] | 1 << 9, METADATA=first["METADATA"])
    b.mem.write(tx_sq, ABI.pkt_sq.pack(first))
    b.mem.write(tx_sq + 32, ABI.pkt_sq.pack(second))
    await b.qw(TXQ, "SQ_PRODUCER", 1)
    for _ in range(200):
        if await b.qr(TXQ, "SQ_CONSUMER") == 1:
            break
    else:
        assert False, "TX did not validate the first segment"
    # The SQ slot has been returned even though the packet is incomplete.
    b.mem.write(tx_sq, bytes(32))

    # The first validated RX descriptor is owned by the core before the
    # shared RAM returns its head. DRAIN must not treat that gap as empty.
    b.rx.post_one()
    await b.rx.ring()
    fetch = dut.u_rxq.u_fetch
    for _ in range(200):
        await RisingEdge(dut.clk)
        await ReadOnly()
        if int(fetch.store_pending.value) and not int(fetch.ent_valid.value):
            assert not int(dut.u_rxq.u_sched.adm_nores.value)
            b.rx.send(n=60)
            break
    else:
        assert False, "RX did not observe the shared RAM refill gap"
    await RisingEdge(dut.clk)
    for _ in range(200):
        if await b.rx.consume():
            break
    assert b.rx.cons == 1, "RX did not complete its packet with DRAIN enabled"
    assert not b.p_ars and not b.sink.packets
    assert await b.qr(TXQ, "CQ_PRODUCER") == 0
    await b.qw(RXQ, "Q_CMD", QCMD["STOP"])
    await b.wait_state(RXQ, "QUIESCENT")
    await b.cmd(RXQ, "RESET", "DISABLED")
    await b.configure(RXQ)
    rx_sq = BASES[RXQ][0]
    b.rx.post_one()
    b.rx.post_one()
    b.mem.rd_err.append((rx_sq, rx_sq + 4))
    await b.rx.ring()
    await b.wait_state(RXQ, "FAULT")
    assert qfield("FAULT_CLASS", await b.qr(RXQ, "Q_STATUS")) == ERR["AXI_RD_SQ"]
    assert await b.qr(RXQ, "SQ_CONSUMER") == 0 and await b.qr(RXQ, "CQ_PRODUCER") == 0
    assert await b.qstate(TXQ) == QST["RUNNING"]

    await b.tx.ring()
    for _ in range(300):
        producer = await b.qr(TXQ, "CQ_PRODUCER")
        assert producer in (0, 2), "partial TX packet published"
        if producer == 2:
            break
    else:
        assert False, "TX did not complete its packet after RX reset and fault"
    assert b.sink.packets == [(b.tx.packets[0][3] + b.tx.packets[1][3], False)]
    for seq, length in enumerate((n1, n2)):
        record = ABI.pkt_cq.unpack(b.mem.read(tx_cq + seq * 32, 32))
        assert record["COOKIE"] == b.tx.packets[seq][2] and record["SQ_SEQ"] == record["CQ_SEQ"] == seq
        assert record["ACTUAL_BYTES"] == length
        assert record["PACKET_BYTES"] == (n1 + n2 if seq else 0)
        assert not sfield(record["STATUS"], "ERROR")


@cocotb.test()
async def split_spill_cancel(dut):
    """Cancel an unaligned RX spill parked mid-beat while payload B is held."""
    p = Params(dut)
    if p.dwb != 4 or not {"SPLIT_MASTER", "DRE", "RX_SPILL"} <= p.caps:
        return
    b = await start(dut)
    spill = ABI.qreg("Q_CFG").field("RX_POLICY").put(1)
    await b.configure(RXQ, q_cfg=spill)

    sq, _, _, payload = BASES[RXQ]
    b.rx.post_one()
    short = ABI.pkt_sq.unpack(b.mem.read(sq, 32))
    short.update(DST_ADDR=payload + 1, LENGTH=7)
    b.mem.write(sq, ABI.pkt_sq.pack(short))
    await b.rx.ring()
    b.axi.b_hold = True
    packet = b.rx.send(n=173)
    for _ in range(1000):
        if b.axi.wq and int(dut.u_rxq.u_sched.spill_wait.value):
            break
        await RisingEdge(dut.clk)
    else:
        assert False, "RX did not park the spill while its response was held"
    await b.wr(mreg("GLOBAL_CTRL"), mput("GLOBAL_CTRL", "RESET", 1))
    assert mfield("GLOBAL_STATUS", "RESET_BUSY", await b.rd(mreg("GLOBAL_STATUS")))
    b.axi.b_hold = False
    await b.qw(RXQ, "IRQ_MASK", 0)  # waits for RESET_BUSY to clear
    assert await b.qstate(RXQ) == QST["DISABLED"]
    assert b.mem.read(payload, 1) == bytes([GUARD])
    assert b.mem.read(payload + 1, 7) == packet.data[:7]
    assert b.mem.read(payload + 8, 1) == bytes([GUARD])
    await b.configure(RXQ, q_cfg=spill)
    await b.rx.run(1)
    b.check_status_record(RXQ, 1)


@cocotb.test()
async def nonhalt_payload_errors(dut):
    if "NONHALT" not in Params(dut).caps:
        return
    b = await start(dut)
    nonhalt = ABI.field_of(ABI.qreg("Q_CFG").fields, "NONHALT").put(1)
    await b.wr(mreg("GLOBAL_CTRL"), mput("GLOBAL_CTRL", "IRQ_EN", 1))
    lengths = (131, 700, 73)
    for q in (TXQ, RXQ):
        await b.configure(q, nonhalt)
        await b.qw(q, "IRQ_MASK", irq_bit("FAULT"))
    for n in lengths:
        b.tx.new_packet(n)
        b.rx.post_one()
        b.rx.send(n)
    tx_fail = b.tx.packets[1][0]
    rx_fail = b.rx.bufs[1][0] + int(dut.CHUNK.value)
    b.mem.rd_err.append((tx_fail + 1, tx_fail + 2))
    b.mem.wr_err.append((rx_fail, rx_fail + 1))
    await b.tx.ring()
    await b.rx.ring()

    for q in (TXQ, RXQ):
        for _ in range(500):
            if await b.qr(q, "CQ_PRODUCER") == len(lengths):
                break
            await ClockCycles(dut.clk, 10)
        assert await b.qr(q, "CQ_PRODUCER") == len(lengths)
        assert await b.qstate(q) == QST["RUNNING"]
        b.check_status_record(q, len(lengths))
        cq = BASES[q][1]
        error_class = ERR["AXI_RD_PAYLOAD" if q == TXQ else "AXI_WR_PAYLOAD"]
        for i, n in enumerate(lengths):
            entry = ABI.pkt_cq.unpack(b.mem.read(cq + 32 * i, 32))
            status = entry["STATUS"]
            assert entry["SQ_SEQ"] == entry["CQ_SEQ"] == i
            assert sfield(status, "SOF") and sfield(status, "EOF") and not sfield(status, "ABORTED")
            assert bool(sfield(status, "ERROR")) == (i == 1)
            assert sfield(status, "CLASS") == (error_class if i == 1 else 0)
            assert entry["ACTUAL_BYTES"] == n
            assert entry["PACKET_BYTES"] == (0 if q == TXQ and i == 1 else n)
        if b.p.counter_bits:
            assert (await b.counters(q))["FAULTS"] == 0
    assert b.sink.packets == [(b.tx.packets[i][3], False) for i in (0, 2)]
    for i in (0, 2):
        assert b.mem.read(b.rx.bufs[i][0], lengths[i]) == b.rx.sent[i].data
    chunk = int(dut.CHUNK.value)
    # The fault region lies in one AXI burst, which can be smaller than
    # the scheduler's piece. Every other burst must still write its bytes.
    failed_bytes = min(chunk, b.p.dwb * int(dut.MAX_BURST.value), 4096 - (rx_fail & 4095))
    pkt = b.rx.sent[1].data
    assert b.mem.read(rx_fail - chunk, chunk) == pkt[:chunk]
    assert b.mem.read(rx_fail, failed_bytes) == bytes([GUARD]) * failed_bytes
    assert b.mem.read(rx_fail + failed_bytes, len(pkt) - chunk - failed_bytes) == pkt[chunk + failed_bytes:]
    assert await b.rd(mreg("IRQ_PENDING")) == 0 and not b.irq_seen
    assert await b.fault_info() == (0, 0, 0)

    # Queue traffic is still fatal with NONHALT set.
    sq_fault = BASES[TXQ][0] + 32 * b.tx.new_packet(70)
    b.mem.rd_err.append((sq_fault, sq_fault + 32))
    await b.tx.ring()
    await b.wait_state(TXQ, "FAULT")
    assert qfield("FAULT_CLASS", await b.qr(TXQ, "Q_STATUS")) == ERR["AXI_RD_SQ"]
    assert await b.qstate(RXQ) == QST["RUNNING"]


@cocotb.test()
async def jumbo_boundaries(dut):
    if Params(dut).max_len != 9018:
        return
    b = await start(dut)
    for q in (TXQ, RXQ):
        await b.configure(q)
    assert await b.rd(mreg("MAX_LEN")) == 9018
    b.tx.new_packet(n=9018)
    b.rx.post_one()
    b.rx.send(n=9018)
    await b.tx.ring()
    await b.rx.ring()
    for _ in range(500):
        await b.tx.consume()
        await b.rx.consume()
        if b.tx.cons == b.rx.cons == 1:
            break
        await ClockCycles(dut.clk, 100)
    assert b.tx.cons == b.rx.cons == b.tx.check_stream() == 1

    b.tx.new_packet(n=9019)
    await b.tx.ring()
    await b.wait_state(TXQ, "FAULT")
    assert qfield("FAULT_CLASS", await b.qr(TXQ, "Q_STATUS")) == ERR["DESC_UNSUPPORTED"]
    assert b.tx.check_stream() == 1


@cocotb.test()
async def address_windows(dut):
    if "ADDR_WINDOWS" not in Params(dut).caps:
        return
    b = await start(dut)
    assert mfield("QUEUE_INFO", "NUM_WINDOWS", await b.rd(mreg("QUEUE_INFO"))) == 2
    start_addr, stride = ABI.window["base"], ABI.window["stride"]
    offsets = {r["name"]: r["offset"] for r in ABI.window["regs"]}
    q_base, p_base = start_addr, start_addr + stride
    en, rd, wr, queue, payload = (1 << bit for bit in range(5))

    async def window(base, lo, hi, ctl):
        for name, value in (("BASE_LO", lo), ("BASE_HI", lo >> 32),
                            ("LIMIT_LO", hi), ("LIMIT_HI", hi >> 32), ("CTRL", ctl)):
            await b.wr(base + offsets[name], value)

    lim = BASES[RXQ][3] + b.p.rx_slot - 1
    q_ctl, p_ctl = en | rd | wr | queue, en | rd | wr | payload
    await window(q_base, 0x1000, 0x51ff, q_ctl | 0xffffffe0)
    await window(p_base, BASES[TXQ][3], lim, p_ctl)
    assert await b.rd(q_base + offsets["CTRL"]) == q_ctl
    assert await b.rd(p_base + offsets["CTRL"]) == p_ctl
    hi = p_base + offsets["BASE_HI"]
    await b.wr(hi, 0x12345678)
    reply = await b.lite.write(hi + 1, b"\xab")
    assert reply.resp == 0 and await b.rd(hi) == 0x1234ab78
    await b.wr(hi, 0)
    for unused in (start_addr + 2 * stride, p_base + 0x14, p_base + 0x800):
        await b.wr(unused, 0xffffffff)
        assert await b.rd(unused) == 0

    nonhalt = ABI.field_of(ABI.qreg("Q_CFG").fields, "NONHALT").put(1)
    for q in (TXQ, RXQ):
        await b.configure(q, nonhalt)
    await b.wr(p_base + offsets["LIMIT_LO"], 0xffffffff)
    assert await b.rd(p_base + offsets["LIMIT_LO"]) == lim
    await traffic_both(b, 1, 1)

    # The next RX buffer lies outside the writable window.
    await b.qw(RXQ, "IRQ_MASK", irq_bit("FAULT"))
    seq = b.rx.post_one()
    addr = b.rx.bufs[seq][0]
    b.rx.send(n=96)
    b.aws.clear()
    await b.rx.ring()
    await b.wait_state(RXQ, "FAULT")
    fi, fseq, faddr = await b.fault_info()
    assert mfield("FAULT_INFO", "CLASS", fi) == ERR["BOUNDS"] and (fseq, faddr) == (seq, addr)
    assert not any(w >= addr for w in b.aws)
    assert b.mem.read(addr, b.p.rx_slot) == bytes([GUARD]) * b.p.rx_slot
    assert await b.rd(mreg("IRQ_PENDING")) == 1 << RXQ
    for _ in range(100):
        if await b.qr(RXQ, "CQ_PRODUCER") == seq + 1:
            break
        await ClockCycles(dut.clk, 10)
    assert await b.qr(RXQ, "CQ_PRODUCER") == seq + 1
    entry = ABI.pkt_cq.unpack(b.mem.read(BASES[RXQ][1] + 32 * seq, 32))
    assert sfield(entry["STATUS"], "CLASS") == ERR["BOUNDS"] and sfield(entry["STATUS"], "ERROR")
    assert entry["SQ_SEQ"] == seq and entry["ACTUAL_BYTES"] == entry["PACKET_BYTES"] == 96

    # Management window state survives a software reset. A base above the
    # physical bus width must still block the corresponding low address.
    await b.global_reset()
    assert await b.rd(p_base + offsets["CTRL"]) == p_ctl
    await b.wr(mreg("FAULT_INFO"), mput("FAULT_INFO", "VALID", 1))
    await window(p_base, (1 << 32) + BASES[TXQ][3], (1 << 32) + lim, p_ctl)
    await b.configure(TXQ, nonhalt)
    seq = b.tx.new_packet(96)
    addr = b.tx.packets[seq][0]
    b.ars.clear()
    await b.tx.ring()
    await b.wait_state(TXQ, "FAULT")
    fi, fseq, faddr = await b.fault_info()
    assert mfield("FAULT_INFO", "CLASS", fi) == ERR["BOUNDS"] and (fseq, faddr) == (seq, addr)
    assert all(a < BASES[TXQ][3] for a, _ in b.ars) and not b.sink.packets[b.tx.sent0:]

    # Class permissions also apply to queue traffic. Payload writes remain
    # enabled while the CQ write is rejected before any AXI transaction.
    await b.global_reset()
    await b.wr(mreg("FAULT_INFO"), mput("FAULT_INFO", "VALID", 1))
    await window(p_base, BASES[TXQ][3], lim, p_ctl)
    await b.wr(q_base + offsets["CTRL"], en | rd | queue)
    await b.configure(TXQ, nonhalt)
    b.tx.new_packet(96)
    b.aws.clear()
    await b.tx.ring()
    await b.wait_state(TXQ, "FAULT")
    fi, _, faddr = await b.fault_info()
    assert mfield("FAULT_INFO", "CLASS", fi) == ERR["BOUNDS"] and faddr == BASES[TXQ][1]
    assert not b.aws and await b.qr(TXQ, "CQ_PRODUCER") == 0
    assert b.tx.check_stream() == 1


@cocotb.test()
async def interrupts(dut):
    b = await start(dut)
    for q in (TXQ, RXQ):
        await b.configure(q)
    routed = "IRQ_ROUTING" in b.p.caps
    if routed:
        await b.wr(mreg("IRQ_ROUTE0"), 1 << (4 * RXQ))
    await b.wr(mreg("GLOBAL_CTRL"), mput("GLOBAL_CTRL", "IRQ_EN", 1))
    await b.qw(TXQ, "IRQ_MASK", irq_bit("CQ"))
    await b.qw(TXQ, "IRQ_ARM", 0)
    assert await b.rd(mreg("IRQ_PENDING")) == 0 and not one(dut.irq)
    b.tx.new_packet()
    await b.tx.ring()
    t0 = b.cycle
    while not one(dut.irq):
        assert b.cycle - t0 < 50_000, "no CQ interrupt"
        await RisingEdge(dut.clk)
    assert await b.rd(mreg("IRQ_PENDING")) == 1 << TXQ
    assert int(dut.irq_vector.value) == 1
    assert b.tx.check_stream() == 1
    await b.tx.consume()
    await b.qw(TXQ, "IRQ_STATUS", irq_bit("CQ"))
    await ClockCycles(dut.clk, 4)
    assert await b.rd(mreg("IRQ_PENDING")) == 0 and not one(dut.irq)
    # a FAULT cause on queue 1 (a rejected entry), gated by IRQ_EN
    await b.qw(RXQ, "IRQ_MASK", irq_bit("FAULT"))
    await b.wr(mreg("GLOBAL_CTRL"), 0)
    b.rx.post_one(bad=True)
    await b.rx.ring()
    await b.wait_state(RXQ, "FAULT")
    assert await b.rd(mreg("IRQ_PENDING")) == 1 << RXQ and not one(dut.irq), "IRQ_EN clear: irq stays low"
    assert int(dut.irq_vector.value) == 0
    await b.wr(mreg("GLOBAL_CTRL"), mput("GLOBAL_CTRL", "IRQ_EN", 1))
    await ClockCycles(dut.clk, 2)
    assert one(dut.irq)
    assert int(dut.irq_vector.value) == (2 if routed else 1)
    await b.qw(RXQ, "IRQ_STATUS", irq_bit("FAULT"))
    await ClockCycles(dut.clk, 4)
    assert await b.rd(mreg("IRQ_PENDING")) == 0 and not one(dut.irq)
    assert int(dut.irq_vector.value) == 0


@cocotb.test()
async def global_reset_mid_traffic(dut):
    b = await start(dut)
    for rnd in range(4):
        for q in (TXQ, RXQ):
            await b.configure(q)
        b.axi.slow = b.sink.slow = b.src.slow = b.rng.choice([0.0, 0.3, 0.7])
        t = cocotb.start_soon(b.tx.run(200))
        r = cocotb.start_soon(b.rx.run(200))
        await ClockCycles(dut.clk, b.rng.randint(200, 6000))
        t.cancel()
        r.cancel()
        await b.global_reset()
        dut._log.info(f"round {rnd}: reset after TX {b.tx.cons} RX {b.rx.cons} entries consumed")
        fi, _, _ = await b.fault_info()
        assert not mfield("FAULT_INFO", "VALID", fi), f"a global reset recorded a fault: FAULT_INFO {fi:#x}"
    # a doorbell on idle queues then RESET as soon as the AXI4-Lite master
    # allows (about three clocks apart): no fetch may start after the core
    # took the queues as quiet (sq_fetch asserts at q_reset if one is
    # outstanding). A RESET one or two clocks after the doorbell, which
    # this master cannot produce, is what needed sq_fetch's g_cancel gate.
    for gap in range(6):
        for q in (TXQ, RXQ):
            await b.configure(q)
        b.tx.new_packet()
        b.rx.post_one()
        bells = [cocotb.start_soon(b.tx.ring()), cocotb.start_soon(b.rx.ring())]
        await ClockCycles(dut.clk, gap)
        n0 = b.stream_rsts
        await b.global_reset()
        for t in bells:
            await t
        assert b.stream_rsts == n0 + 1, f"gap {gap}: {b.stream_rsts - n0} resets"
    # RESET written again while one runs, at every clock of it: coalesced
    for gap in range(12):
        n0, w0 = b.stream_rsts, len(b.ctrl_writes)
        first = cocotb.start_soon(b.wr(mreg("GLOBAL_CTRL"), mput("GLOBAL_CTRL", "RESET", 1)))
        await ClockCycles(dut.clk, gap)
        await b.wr(mreg("GLOBAL_CTRL"), mput("GLOBAL_CTRL", "RESET", 1))
        await first
        await ClockCycles(dut.clk, 40)
        assert not mfield("GLOBAL_STATUS", "RESET_BUSY", await b.rd(mreg("GLOBAL_STATUS")))
        busy = b.ctrl_writes[w0:]
        assert len(busy) == 2 and not busy[0], f"gap {gap}: GLOBAL_CTRL writes {busy}"
        want = 1 if busy[1] else 2         # the second during the first reset: part of it
        assert b.stream_rsts - n0 == want, f"gap {gap}: {b.stream_rsts - n0} resets, expected {want}"

    # the lifetime after the last reset is clean
    for q in (TXQ, RXQ):
        await b.configure(q)
    b.axi.slow = b.sink.slow = b.src.slow = 0.3
    await traffic_both(b, 20, 20)
    for q, side in ((TXQ, b.tx), (RXQ, b.rx)):
        b.check_status_record(q, side.cons)
        await b.check_counters(q)


async def watchdog_absent(dut, b, us, clocks_per_us):
    """Without CAPS0.WATCHDOG: WATCHDOG_US reads 0 and ignores writes, a
    stalled sink never faults, and GLOBAL_CTRL.RESET recovers (abi.md
    section 12)."""
    await b.wr(mreg("WATCHDOG_US"), us)
    assert await b.rd(mreg("WATCHDOG_US")) == 0
    for q in (TXQ, RXQ):
        await b.configure(q)
    b.sink.slow = 1.0
    b.tx.new_packet(n=b.p.max_len)
    await b.tx.ring()
    await ClockCycles(dut.clk, int(4 * us * clocks_per_us) + 4000)
    for q in (TXQ, RXQ):
        assert await b.qstate(q) == QST["RUNNING"], f"queue {q} left RUNNING without a watchdog"
    # the sink stays stalled: the global reset alone recovers
    await with_timeout(b.global_reset(), int(2e9 / b.p.clk_hz) * 20_000, "ns")
    for q in (TXQ, RXQ):
        assert await b.qstate(q) == QST["DISABLED"]
    b.sink.slow = 0.3


@cocotb.test()
async def watchdog(dut):
    b = await start(dut)
    # a packet at a half-speed sink streams well within the limit (a
    # longer one would rightly fault: no boundary, no AXI result meanwhile)
    clocks_per_us = b.p.clk_hz / 1_000_000
    us = max(30, int(4 * b.p.max_len / b.p.stb / clocks_per_us))
    if "WATCHDOG" not in b.p.caps:
        await watchdog_absent(dut, b, us, clocks_per_us)
        return
    await b.wr(mreg("WATCHDOG_US"), us)
    assert await b.rd(mreg("WATCHDOG_US")) == us
    for q in (TXQ, RXQ):
        await b.configure(q)
    # idle RUNNING queues never fault: RX with a full ring of buffers, more
    # than the scheduler takes, so some wait fetched in the SQ fetch buffer
    while b.rx.room():
        b.rx.post_one()
    await b.rx.ring()
    await ClockCycles(dut.clk, int(20 * us * clocks_per_us))
    for q in (TXQ, RXQ):
        assert await b.qstate(q) == QST["RUNNING"], f"queue {q} faulted while idle"
    if b.p.counter_bits:
        # every fetched buffer counts, taken by the scheduler or not
        sqc = await b.qr(RXQ, "SQ_CONSUMER")
        got = (await b.counters(RXQ))["SQ_FETCHES"]
        assert got == sqc == b.rx.prod, f"RX SQ_FETCHES {got}, SQ_CONSUMER {sqc}, posted {b.rx.prod}"
    # traffic slower than the limit but with progress never faults
    b.sink.slow = 0.5
    await b.tx.run(3)
    assert await b.qstate(TXQ) == QST["RUNNING"]

    # a sink that stops taking data: queue 0 faults
    b.sink.slow = 1.0
    b.tx.new_packet(n=b.p.max_len)
    await b.tx.ring()
    took = await b.wait_state(TXQ, "FAULT")
    qs = await b.qr(TXQ, "Q_STATUS")
    assert qfield("FAULT_CLASS", qs) == ERR["WATCHDOG"], f"TX Q_STATUS {qs:#x}"
    await b.check_record(TXQ, "WATCHDOG")
    limit = us * clocks_per_us
    assert limit <= took <= 1.25 * limit + 2000, f"watchdog fired after {took} clocks, limit {us} us = {limit:.0f}"
    assert await b.qstate(RXQ) == QST["RUNNING"]
    await b.wr(mreg("FAULT_INFO"), mput("FAULT_INFO", "VALID", 1) | mput("FAULT_INFO", "OVERFLOW", 1))
    assert not mfield("FAULT_INFO", "VALID", await b.rd(mreg("FAULT_INFO")))

    # a packet without TLAST: queue 1 faults (the truncated tail is not progress)
    b.rx.send(n=int(2 * us * clocks_per_us) * b.p.stb + 2 * b.p.max_len)
    await b.wait_state(RXQ, "FAULT", limit=400_000)
    qs = await b.qr(RXQ, "Q_STATUS")
    assert qfield("FAULT_CLASS", qs) == ERR["WATCHDOG"], f"RX Q_STATUS {qs:#x}"
    await b.check_record(RXQ, "WATCHDOG")
    if b.p.counter_bits:
        for q in (TXQ, RXQ):
            assert (await b.counters(q))["FAULTS"] == 1, f"queue {q} FAULTS"
    b.sink.slow = 0.3
    await b.global_reset()

    # DRAIN without buffers: a packet without TLAST is discarded, never
    # placed; it still faults (discarded beats are not progress)
    await b.wr(mreg("FAULT_INFO"), mput("FAULT_INFO", "VALID", 1) | mput("FAULT_INFO", "OVERFLOW", 1))
    await b.configure(RXQ, ABI.field_of(ABI.qreg("Q_CFG").fields, "DRAIN").put(1))
    b.rx.send(n=int(2 * us * clocks_per_us) * b.p.stb + 2 * b.p.max_len)
    await b.wait_state(RXQ, "FAULT", limit=400_000)
    qs = await b.qr(RXQ, "Q_STATUS")
    assert qfield("FAULT_CLASS", qs) == ERR["WATCHDOG"], f"RX (DRAIN) Q_STATUS {qs:#x}"
    await b.global_reset()


async def fault_record_absent(b):
    """Without CAPS0.FAULT_DETAIL: faults still reach each queue's state
    and FAULT_CLASS, the record reads 0 through W1C and SNAPSHOT."""
    for _ in range(3):
        b.rx.post_one()
    b.rx.post_one(bad=True)
    await b.rx.ring()
    await b.wait_state(RXQ, "FAULT")
    seq = b.tx.new_packet(n=b.p.max_len)
    addr = b.tx.packets[seq][0]
    b.mem.rd_err.append((addr, addr + 1))
    await b.tx.ring()
    await b.wait_state(TXQ, "FAULT")
    for q, cls in ((RXQ, "DESC_MALFORMED"), (TXQ, "AXI_RD_PAYLOAD")):
        assert qfield("FAULT_CLASS", await b.qr(q, "Q_STATUS")) == ERR[cls], f"queue {q}"
    assert mfield("GLOBAL_STATUS", "ANY_FAULT", await b.rd(mreg("GLOBAL_STATUS")))
    assert await b.fault_info() == (0, 0, 0)
    await b.wr(mreg("FAULT_INFO"), mput("FAULT_INFO", "VALID", 1) | mput("FAULT_INFO", "OVERFLOW", 1))
    assert await b.fault_info() == (0, 0, 0)
    if b.p.counter_bits:
        assert (await b.counters(RXQ))["FAULTS"] == 1 and (await b.counters(TXQ))["FAULTS"] == 1
    b.mem.rd_err.clear()
    await b.global_reset()


@cocotb.test()
async def fault_record(dut):
    b = await start(dut)
    for q in (TXQ, RXQ):
        await b.configure(q)
    if "FAULT_DETAIL" not in b.p.caps:
        await fault_record_absent(b)
        return
    # an RX entry rejected: queue 1, DESC_MALFORMED, its SQ slot
    for _ in range(3):
        b.rx.post_one()
    bad = b.rx.post_one(bad=True)
    await b.rx.ring()
    await b.wait_state(RXQ, "FAULT")
    if b.p.dwb == 64:
        # The malformed upper-half entry arrived in a two-beat SQ burst.
        assert (BASES[RXQ][0], 2) in b.ars and bad == 3
    fi, fseq, faddr = await b.fault_info()
    assert mfield("FAULT_INFO", "VALID", fi) and mfield("FAULT_INFO", "QUEUE", fi) == RXQ, f"FAULT_INFO {fi:#x}"
    assert mfield("FAULT_INFO", "CLASS", fi) == ERR["DESC_MALFORMED"], f"FAULT_INFO {fi:#x}"
    assert fseq == bad and faddr == BASES[RXQ][0] + 32 * bad, f"FAULT_SEQ {fseq} FAULT_ADDR {faddr:#x}"

    # a TX payload read error while the record is held: OVERFLOW, record kept
    seq = b.tx.new_packet(n=b.p.max_len)
    addr = b.tx.packets[seq][0]
    b.mem.rd_err.append((addr, addr + 1))
    await b.tx.ring()
    await b.wait_state(TXQ, "FAULT")
    fi2, fseq2, faddr2 = await b.fault_info()
    assert mfield("FAULT_INFO", "OVERFLOW", fi2) and fi2 & ~2 == fi, f"FAULT_INFO {fi2:#x}, was {fi:#x}"
    assert (fseq2, faddr2) == (fseq, faddr)
    await b.wr(mreg("FAULT_INFO"), mput("FAULT_INFO", "VALID", 1) | mput("FAULT_INFO", "OVERFLOW", 1))
    fi3 = await b.rd(mreg("FAULT_INFO"))
    assert not mfield("FAULT_INFO", "VALID", fi3) and not mfield("FAULT_INFO", "OVERFLOW", fi3)
    assert mfield("FAULT_INFO", "QUEUE", fi3) == RXQ, "W1C keeps the other fields"
    b.mem.rd_err.clear()
    await b.global_reset()

    # recorded: a TX payload read error, its first failing beat
    for q in (TXQ, RXQ):
        await b.configure(q)
    b.tx.new_packet()
    seq = b.tx.new_packet(n=b.p.max_len)
    addr = b.tx.packets[seq][0]
    lo = addr + b.rng.randrange(b.p.max_len)
    b.mem.rd_err.append((lo, lo + 1))
    await b.tx.ring()
    await b.wait_state(TXQ, "FAULT")
    fi, fseq, faddr = await b.fault_info()
    # the first byte of the failing burst (abi.md section 12): the burst holding lo
    dwb = b.p.dwb
    want = next(max(a, addr) for a, n in reversed(b.ars) if (a & ~(dwb - 1)) <= lo < (a & ~(dwb - 1)) + n * dwb)
    assert mfield("FAULT_INFO", "QUEUE", fi) == TXQ and mfield("FAULT_INFO", "CLASS", fi) == ERR["AXI_RD_PAYLOAD"] \
        and mfield("FAULT_INFO", "RESP", fi) == 2 and not mfield("FAULT_INFO", "OVERFLOW", fi), f"FAULT_INFO {fi:#x}"
    assert fseq == seq and faddr == want, f"FAULT_SEQ {fseq} FAULT_ADDR {faddr:#x}, expected {seq} {want:#x}"
    await b.tx.consume(check=False)
    if b.p.counter_bits:
        assert (await b.counters(TXQ))["FAULTS"] == 1
    b.mem.rd_err.clear()
    await b.global_reset()
