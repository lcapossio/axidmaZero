# axidmaZero - cocotb tests for one PKT_RX queue block with its movers
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""tests/rtl/axidmaz_tb_rxq.v: rtl/axidmaz_rxq.v with a read mover, a
write mover and their arbiters, against an AXI memory and a stream source.

A driver written to the ABI (abi.md sections 7 to 12) runs queue
lifetimes: CONFIGURE (random ring sizes, DRAIN, RX offset when built,
MAX_PACKET), ENABLE, RX buffers posted in SQ order (random capacities, so
some packets truncate), CQ consumption, while a source sends packets
(random gaps, the error flag on some beats, empty packets). Each lifetime
has one event: none, STOP/ENABLE, a payload write error, a rejected
entry, a failed SQ fetch, failed CQ and status writes, an illegal
doorbell, a global reset, or starvation (DRAIN with few buffers).

Every packet starts with a 4-byte id, so each published entry is matched
to the packet whose bytes are in its buffer. Checked: entries in SQ
order; a placed entry's packet comes after the previous one's, and a
packet is skipped only where the ABI lets it be lost (DRAIN, a fault, a
global reset, a packet already on the input when the lifetime began);
ACTUAL_BYTES, PACKET_BYTES, the buffer contents, the RX offset zeros and
the untouched bytes after them, BAD_FRAME, TRUNCATED, ABORTED (packets
cut by STOP or a fault, fetched buffers STOP retired) and ERROR with its
class; the status record; Q_STATUS and the fault record; DROP_NORES
pulses against the packets dropped.
"""

import random
from pathlib import Path
import sys

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cocotb_txq import ABI, ERR, M32, QCMD, QST, SLVERR, Axi, Memory, one, qoff, seed, sfield  # noqa: E402

OPC = ABI.enums["opcode"]
HEARTBEAT_NS = 200_000
SQ_BASE, CQ_BASE, ST_BASE, PAY_BASE = 0x1000, 0x8000, 0xF000, 0x10000
ID_TAG = 0x5A000000
GUARD = 0xA5


def cfg_put(name, v):
    return ABI.field_of(ABI.qreg("Q_CFG").fields, name).put(v)


class Params:
    def __init__(self, dut):
        g = lambda n: int(getattr(dut, n).value)           # noqa: E731
        self.dwb = 1 << g("MM_BYTES_LOG2")
        self.stb = 1 << g("ST_BYTES_LOG2")
        self.max_len = g("MAX_LEN")
        self.log2_max = g("RING_LOG2_MAX")
        caps0 = g("CAPS0")
        self.rx_offset = bool(caps0 >> 15 & 1)
        self.caps = frozenset(n for n, b in ABI.caps.items() if caps0 >> b & 1)
        self.chunk = g("CHUNK")
        self.slot = -(-(self.max_len + 2 * self.dwb + 64) // 64) * 64    # buffer bytes per SQ slot, with guard


class SPacket:
    """One packet the source sends."""

    def __init__(self, idx, data, err_at):
        self.idx, self.data, self.err_at = idx, data, err_at
        self.life = None                # lifetime of its first beat
        self.taken = 0                  # bytes taken so far
        self.done = False               # TLAST taken
        self.lost = False               # abandoned (global reset)
        self.matched = False

    def beats(self, stb):
        n = len(self.data)
        if n == 0:
            return [(b"", True)]
        return [(self.data[i:i + stb], i + stb >= n) for i in range(0, n, stb)]


class Source:
    """s_axis: random gaps; TKEEP partial only on TLAST."""

    def __init__(self, bench, dut, p, rng):
        self.b, self.dut, self.p, self.rng = bench, dut, p, rng
        self.queue = []                 # packets not finished
        self.slow = 0.2
        dut.s_axis_tvalid.value = 0
        dut.s_axis_tlast.value = 0
        dut.s_axis_tuser.value = 0
        dut.s_axis_tkeep.value = 0
        dut.s_axis_tdata.value = 0
        self.cur = None                 # (packet, beat list, index)
        self.abandon = False
        cocotb.start_soon(self.loop())

    def idle(self):
        return not self.queue and self.cur is None

    async def loop(self):
        d, stb = self.dut, self.p.stb
        held, ready = False, False
        while True:
            await RisingEdge(d.clk)
            if held and ready:
                held = False
                pk, beats, i = self.cur
                if i == 0:
                    pk.life = self.b.life
                pk.taken += len(beats[i][0])
                if beats[i][1]:
                    pk.done = True
                    self.cur = None
                else:
                    self.cur = (pk, beats, i + 1)
            if self.abandon:
                if self.cur is not None:
                    self.cur[0].lost = True
                    self.cur = None
                held = False
                self.abandon = False
            if self.cur is None and self.queue:
                pk = self.queue.pop(0)
                self.cur = (pk, pk.beats(stb), 0)
            if not held and self.cur is not None and self.rng.random() >= self.slow:
                pk, beats, i = self.cur
                data, last = beats[i]
                d.s_axis_tdata.value = int.from_bytes(data.ljust(stb, b"\0"), "little")
                d.s_axis_tkeep.value = (1 << len(data)) - 1
                d.s_axis_tlast.value = int(last)
                d.s_axis_tuser.value = int(pk.err_at == i)
                held = True
            d.s_axis_tvalid.value = int(held)
            await ReadOnly()
            ready = one(d.s_axis_tready)


class Bench:
    def __init__(self, dut, rng):
        self.dut, self.rng = dut, rng
        self.p = Params(dut)
        self.mem = Memory()
        self.axi = Axi(dut, self.mem, self.p, rng)
        self.cycle = 0
        self.life = 0
        self.records = []
        self.drops = 0                  # DROP_NORES pulses
        self.packets = []               # every packet ever queued
        self.next_idx = 0               # packets before it are matched or skipped
        self.seen = dict.fromkeys(("placed", "truncated", "bad", "empty", "cut", "unused", "error", "offset"), 0)
        self.fault, self.arm_fn = {}, None
        self.src = Source(self, dut, self.p, rng)
        cocotb.start_soon(self.watch())

    async def watch(self):
        d = self.dut
        xs = ("wm_cmd_valid", "wm_cmd_ready", "rm_cmd_valid", "m_axi_arvalid", "m_axi_rready",
              "m_axi_awvalid", "m_axi_wvalid", "m_axi_bready", "s_axis_tready", "irq")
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
            if one(d.cnt_drop_nores):
                self.drops += 1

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

    def qfield(self, qs, name):
        return ABI.field_of(ABI.qreg("Q_STATUS").fields, name).get(qs)

    def st(self, qs):
        return self.qfield(qs, "STATE")

    async def cmd(self, name, expect=None):
        await self.wreg("Q_CMD", QCMD[name])
        qs = await self.qstatus()
        if expect is not None:
            assert self.st(qs) == QST[expect], \
                f"{name}: state {QST.name_of(self.st(qs))}, expected {expect} (Q_STATUS {qs:#x})"
        return qs

    # -- lifetime --------------------------------------------------------
    async def configure(self, drain, max_packet=None, *, spill=False, offset=None, rings=None, nonhalt=False):
        p, rng = self.p, self.rng
        self.sq_log2 = rng.randint(4, min(p.log2_max, 6))
        self.cq_log2 = rng.randint(4, min(p.log2_max, 6))
        if rings is not None:
            self.sq_log2, self.cq_log2 = rings
        epoch = rng.getrandbits(32)
        self.epoch = epoch if "EPOCH_ECHO" in p.caps else 0     # ignored without EPOCH_ECHO
        self.drain = drain
        self.off = (rng.choice([0, 2]) if p.rx_offset else 0) if offset is None else offset
        max_packet = rng.choice([0, 0, 0, rng.randint(4, p.max_len)]) if max_packet is None else max_packet
        self.max_packet = max_packet if "MAX_PACKET_RW" in p.caps else 0     # else the limit is MAX_LEN
        self.mem.write(SQ_BASE, bytes(32 << self.sq_log2))
        self.mem.write(CQ_BASE, bytes(32 << self.cq_log2))
        self.mem.write(ST_BASE, bytes(64))
        q_cfg = (cfg_put("DRAIN", int(drain)) | cfg_put("RX_OFFSET", self.off) |
                 cfg_put("RX_POLICY", int(spill)) | cfg_put("NONHALT", int(nonhalt)))
        for name, v in (("SQ_BASE_LO", SQ_BASE), ("SQ_BASE_HI", 0), ("CQ_BASE_LO", CQ_BASE), ("CQ_BASE_HI", 0),
                        ("STATUS_ADDR_LO", ST_BASE), ("STATUS_ADDR_HI", 0),
                        ("RING_SIZE", self.sq_log2 | self.cq_log2 << 8), ("EPOCH", epoch),
                        ("MAX_PACKET", max_packet), ("Q_CFG", q_cfg)):
            await self.wreg(name, v)
        await self.cmd("CONFIGURE", "CONFIGURED")
        await self.cmd("ENABLE", "RUNNING")
        self.life += 1                  # packets taken before RUNNING may be dropped (DRAIN) or lost
        self.prod = 0                   # SQ producer
        self.cons = 0                   # CQ consumer
        self.bufs = []                  # per sequence: (addr, length, cookie)
        self.ents = {}                  # sequence -> published entry
        self.placed = {}                # sequence -> packet index
        self.arm = None
        self.drops0 = self.drops

    def limit(self):
        return min(self.p.max_len, self.max_packet) if self.max_packet else self.p.max_len

    def new_packet(self, short_ok=True):
        p, rng = self.p, self.rng
        idx = len(self.packets)
        r = rng.random()
        if r < 0.05 and short_ok:
            n = 0
        elif r < 0.45:
            n = rng.randint(4, 64)
        elif r < 0.9:
            n = rng.randint(4, p.max_len)
        else:
            n = rng.randint(4, p.max_len + p.max_len // 4)
        if n:
            data = (ID_TAG | idx).to_bytes(4, "little") + bytes(rng.getrandbits(8) for _ in range(n - 4))
        else:
            data = b""
        nbeats = max(1, -(-n // p.stb))
        err_at = None
        if rng.random() < 0.15:
            err_at = nbeats - 1 if rng.random() < 0.7 else rng.randrange(nbeats)
        pk = SPacket(idx, data, err_at)
        self.packets.append(pk)
        self.src.queue.append(pk)
        return pk

    def write_entry(self, seq, addr, ln, cookie, bad=False):
        ctrl = OPC["PKT"] | (int(bad) << 8)            # SOP on an RX entry: DESC_MALFORMED
        e = ABI.pkt_sq.pack({"SRC_ADDR": 0, "DST_ADDR": addr, "LENGTH": ln, "COOKIE": cookie,
                             "CONTROL": ctrl, "METADATA": 0})
        self.mem.write(SQ_BASE + 32 * (seq & ((1 << self.sq_log2) - 1)), e)

    def room(self):
        return min(1 << self.sq_log2, 1 << self.cq_log2) - (self.prod - self.cons)

    async def post(self, count, bad_at=None):
        """Posts up to count buffers, then rings."""
        p, rng = self.p, self.rng
        n = 0
        while n < count and self.room() > 0:
            seq = self.prod
            slot = seq & ((1 << self.sq_log2) - 1)
            addr = PAY_BASE + slot * p.slot
            r = rng.random()
            if r < 0.7:
                ln = self.off + p.max_len
            elif r < 0.85:
                ln = rng.randint(self.off + 4, self.off + p.max_len)
            else:
                ln = rng.randint(self.off + 4, self.off + 80)
            cookie = rng.getrandbits(32)
            self.mem.write(addr, bytes([GUARD]) * p.slot)
            self.write_entry(seq, addr, ln, cookie, bad=bad_at == n)
            self.bufs.append((addr, ln, cookie))
            self.prod += 1
            n += 1
        if n:
            if self.arm is not None and self.arm(self.prod - n, self.prod):
                self.arm = None
            await self.wreg("SQ_PRODUCER", self.prod)
        return n

    async def consume(self):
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

    def lossy(self, pk):
        """The ABI lets this packet be dropped or lost."""
        return (pk.lost or self.drain or self.event in ("fetch", "cq", "status", "bell", "payload", "reject",
                                                         "greset", "double")
                or pk.life is None or pk.life != self.life)

    def match(self, seq, e):
        """The packet in the buffer of entry seq."""
        addr, ln, _ = self.bufs[seq]
        actual = e["ACTUAL_BYTES"]
        if actual >= 4:
            word = int.from_bytes(self.mem.read(addr + self.off, 4), "little")
            assert word >> 24 == ID_TAG >> 24, f"entry {seq}: buffer starts {word:#010x}, no packet id"
            idx = word & 0xFFFFFF
            assert idx < len(self.packets), f"entry {seq}: packet id {idx} never sent"
        elif actual or sfield(e["STATUS"], "ABORTED"):
            # cut before its id was stored: the next packet with these bytes
            got = self.mem.read(addr + self.off, actual)
            idx = next((k for k in range(self.next_idx, len(self.packets))
                        if self.packets[k].taken and self.packets[k].data[:actual] == got), None)
            assert idx is not None, f"entry {seq}: {actual} bytes {got.hex()} match no packet"
        else:
            # an empty packet (packets of 1 to 3 bytes are never sent)
            idx = next((k for k in range(self.next_idx, len(self.packets)) if not self.packets[k].data), None)
            assert idx is not None, f"entry {seq}: an empty packet, none sent"
        assert idx >= self.next_idx, f"entry {seq}: packet {idx} again or out of order (next {self.next_idx})"
        for k in range(self.next_idx, idx):
            assert self.lossy(self.packets[k]), \
                f"entry {seq}: packet {k} skipped (placed {idx}), the ABI does not allow losing it"
        self.next_idx = idx + 1
        self.packets[idx].matched = True
        self.placed[seq] = idx
        return self.packets[idx]

    def check_entry(self, seq, e):
        addr, ln, cookie = self.bufs[seq]
        where = f"CQ entry {seq} (buffer {addr:#x}+{ln})"
        assert e["COOKIE"] == cookie, f"{where}: COOKIE {e['COOKIE']:#x}, expected {cookie:#x}"
        assert e["SQ_SEQ"] == seq and e["CQ_SEQ"] == seq, f"{where}: sequences {e['SQ_SEQ']}/{e['CQ_SEQ']}"
        assert e["EPOCH"] == self.epoch, f"{where}: EPOCH {e['EPOCH']:#x}"
        assert e["METADATA"] == 0, f"{where}: METADATA {e['METADATA']:#x}"
        s = e["STATUS"]
        assert sfield(s, "SOF") and sfield(s, "EOF"), f"{where}: STATUS {s:#x} SOF/EOF"
        self.ents[seq] = e
        error, aborted, trunc, bad = (sfield(s, n) for n in ("ERROR", "ABORTED", "TRUNCATED", "BAD_FRAME"))
        actual, pbytes = e["ACTUAL_BYTES"], e["PACKET_BYTES"]
        if self.event == "payload" and self.fault.get("fseq") == seq and not error:
            # an empty packet without RX offset writes nothing, so nothing fails
            assert actual == 0 and self.off == 0 and not aborted, f"{where}: its write failed, STATUS {s:#x}"
            self.mem.wr_err.clear()
            self.fault.clear()
        if error:
            assert not aborted, f"{where}: ERROR and ABORTED"
            self.seen["error"] += 1
            return
        if aborted and not trunc:
            # a fetched buffer retired by STOP or a fault before any packet
            assert actual == 0 and pbytes == 0 and not bad, f"{where}: retired unused, STATUS {s:#x} {actual}/{pbytes}"
            assert self.event != "none", f"{where}: ABORTED in a lifetime without STOP or fault"
            self.seen["unused"] += 1
            return
        pk = self.match(seq, e)
        n = len(pk.data)
        cap = min(ln, self.off + self.limit()) - self.off
        if aborted:
            # cut by STOP or a fault: what was taken is written
            assert self.event != "none", f"{where}: cut in a lifetime without STOP or fault"
            assert actual <= min(n, cap) and actual <= pbytes <= n, f"{where}: cut, {actual}/{pbytes} of {n}"
        else:
            assert pbytes == n, f"{where}: PACKET_BYTES {pbytes}, packet {pk.idx} has {n}"
            assert actual == min(n, cap), f"{where}: ACTUAL_BYTES {actual}, expected {min(n, cap)}"
            assert trunc == (n > cap), f"{where}: TRUNCATED {trunc}, packet {n} capacity {cap}"
            want_bad = pk.err_at is not None or n == 0
            assert bad == want_bad, f"{where}: BAD_FRAME {bad}, error beat {pk.err_at}, {n} bytes"
        if bad and n:
            assert pk.err_at is not None, f"{where}: BAD_FRAME without an error beat"
        self.seen["cut" if aborted else "placed"] += 1
        self.seen["truncated"] += int(bool(trunc) and not aborted)
        self.seen["bad"] += int(bool(bad) and n > 0)
        self.seen["empty"] += int(n == 0)
        self.seen["offset"] += int(self.off > 0)
        got = self.mem.read(addr, self.off + actual)
        assert got[:self.off] == bytes(self.off), f"{where}: RX offset bytes {got[:self.off].hex()}"
        assert got[self.off:] == pk.data[:actual], f"{where}: buffer contents differ from packet {pk.idx}"
        after = self.mem.read(addr + self.off + actual, self.p.slot - self.off - actual)
        assert after == bytes([GUARD]) * len(after), f"{where}: bytes written past ACTUAL_BYTES"

    def check_status_record(self):
        if self.cons == 0:
            return
        st = ABI.status_record.unpack(self.mem.read(ST_BASE, 64))
        assert st["CQ_PRODUCER"] == self.cons, f"status record CQ_PRODUCER {st['CQ_PRODUCER']}, CQ {self.cons}"
        assert st["EPOCH"] == self.epoch, f"status record EPOCH {st['EPOCH']:#x}"

    async def wait_for(self, what, pred, limit=400_000, post=False, feed=False):
        t0 = self.cycle
        while True:
            await self.consume()
            if post:
                await self.post(self.rng.randint(1, 4))
            if feed and self.src.idle():
                self.new_packet(short_ok=False)     # until a packet reaches the failing buffer
            if feed and not self.fault and self.arm is None:
                self.arm = self.arm_fn              # it got an empty packet: the next buffer fails
                await self.post(1)
            qs = await self.qstatus()
            if pred(qs):
                return qs
            if self.cycle - t0 >= limit:
                sqc = await self.rreg("SQ_CONSUMER")
                assert False, (f"timeout waiting for {what} (Q_STATUS {qs:#x}): SQ producer {self.prod} consumer "
                               f"{sqc}, CQ consumed {self.cons}, source idle {self.src.idle()} queued "
                               f"{len(self.src.queue)}, wr_err {self.mem.wr_err}, buffers {self.bufs[self.cons:]}, entries "
                               f"{[(q, hex(self.bufs[q][0]), self.bufs[q][1], hex(e['STATUS']), e['ACTUAL_BYTES'], self.placed.get(q)) for q, e in sorted(self.ents.items())]}")
            await ClockCycles(self.dut.clk, self.rng.randint(1, 40))

    async def global_reset(self):
        d = self.dut
        await RisingEdge(d.clk)
        d.g_cancel.value = 1
        t0, calm = self.cycle, 0
        while calm < 4:
            await RisingEdge(d.clk)
            await ReadOnly()
            calm = calm + 1 if (one(d.g_quiet) and one(d.g_idle)) else 0
            assert self.cycle - t0 < 100_000, "global reset never quiet"
        await RisingEdge(d.clk)
        d.g_done.value = 1
        self.src.abandon = True         # the stream interface resets too
        await RisingEdge(d.clk)
        d.g_done.value = 0
        d.g_cancel.value = 0
        await ClockCycles(d.clk, 4)
        qs = await self.qstatus()
        assert self.st(qs) == QST["DISABLED"], f"after a global reset: Q_STATUS {qs:#x}"
        assert not self.qfield(qs, "RESYNC"), "a global reset clears RESYNC"
        assert await self.rreg("SQ_CONSUMER") == 0 and await self.rreg("CQ_PRODUCER") == 0


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())

    async def heartbeat():
        while True:
            await Timer(HEARTBEAT_NS, unit="ns")
            dut._log.info("heartbeat: sim alive")
    cocotb.start_soon(heartbeat())
    for s in ("wr_en", "wr_addr", "wr_data", "wr_strb", "rd_addr", "g_cancel", "g_done", "tick_us", "watchdog_us", "wm_hold", "wm_res_hold",
              "m_axi_arready", "m_axi_rvalid", "m_axi_rdata", "m_axi_rresp", "m_axi_rlast", "m_axi_awready",
              "m_axi_wready", "m_axi_bvalid", "m_axi_bresp", "s_axis_tvalid", "s_axis_tdata", "s_axis_tkeep",
              "s_axis_tlast", "s_axis_tuser"):
        getattr(dut, s).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


FAULTS = ("payload", "reject", "fetch", "cq", "status", "bell")
EVENTS = ["none", "none", "stop", "payload", "reject", "fetch", "cq", "status", "bell", "greset", "nores"]


async def lifetime(b, event):
    rng = b.rng
    b.event = event
    if event == "nores":
        b.src.slow = 0.0                # packets faster than buffers
    await b.configure(drain=event == "nores" or (event == "none" and rng.random() < 0.3))
    if event == "nores":
        # Keep the ring empty until a packet is dropped. With small CHUNKs,
        # even sparse buffer posting can keep up with packet admission.
        b.new_packet(short_ok=False)
        await b.wait_for("DROP_NORES", lambda qs: b.drops > b.drops0)
    b.records.clear()
    target = rng.randint(6, 30)
    fault = b.fault = {}
    short_ok = not b.drain and event not in ("payload",)

    def arm(lo, hi):
        """Installs the lifetime's error on the newest buffers, before their
        doorbell; True once installed."""
        seq = hi - 1
        if event == "payload":
            addr, ln, _ = b.bufs[seq]
            b.mem.wr_err.append((addr, addr + ln))
            fault.update(fseq=seq, cls=ERR["AXI_WR_PAYLOAD"])
        elif event == "fetch":
            a = SQ_BASE + 32 * (seq & ((1 << b.sq_log2) - 1))
            b.mem.rd_err.append((a, a + 32))
            fault.update(fseq=None, cls=ERR["AXI_RD_SQ"])
        elif event == "cq":
            a = CQ_BASE + 32 * (seq & ((1 << b.cq_log2) - 1))
            b.mem.wr_err.append((a, a + 32))
            fault.update(fseq=None, cls=ERR["AXI_WR_CQ"])
        elif event == "status":
            b.mem.wr_err.append((ST_BASE, ST_BASE + 64))
            fault.update(fseq=None, cls=ERR["AXI_WR_STATUS"])
        return True

    queued = 0
    stall = 0
    while queued < target or not fault and event in FAULTS:
        if queued < target or event in FAULTS:
            for _ in range(rng.randint(1, 3)):
                b.new_packet(short_ok)
                queued += 1
        half = queued >= target // 2
        if half and event in ("payload", "fetch", "cq", "status") and not fault and b.arm is None:
            b.arm = b.arm_fn = arm
        if event == "nores":
            if rng.random() < 0.1:      # fewer buffers than packets, even on a slow stream
                await b.post(1)
        elif half and event == "reject" and not fault and b.room() > 0:
            fault.update(fseq=b.prod, cls=ERR["DESC_MALFORMED"])
            await b.post(1, bad_at=0)
        else:
            await b.post(rng.randint(1, 4))
        if half and event == "bell" and not fault:
            await b.wreg("SQ_PRODUCER", b.prod + (1 << b.sq_log2) + 1 + rng.randint(0, 5))
            fault.update(fseq=None, cls=ERR["SEQ_ILLEGAL"])
        if half and event == "greset":
            await ClockCycles(b.dut.clk, rng.randint(0, 300))
            await b.global_reset()
            return
        if event == "stop" and rng.random() < 0.3:
            await stop_enable(b)
        await ClockCycles(b.dut.clk, rng.randint(0, 300))
        await b.consume()
        if fault and b.st(await b.qstatus()) == QST["FAULT"]:
            break
        stall += 1
        assert stall < 400, f"lifetime never reached its event ({event}, fault {fault})"
    if not fault:
        await finish_clean(b)
        return
    qs = await b.wait_for("FAULT and MEM_QUIESCENT", lambda qs: b.st(qs) == QST["FAULT"] and b.qfield(qs, "MEM_QUIESCENT"),
                          feed=event in ("payload", "cq", "status"))   # the armed entry needs a packet
    fseq, cls = fault["fseq"], fault["cls"]           # (moved if an empty packet took the failing buffer)
    await ClockCycles(b.dut.clk, 50)
    await b.consume()
    assert b.qfield(qs, "FAULT_CLASS") == cls, f"FAULT_CLASS {b.qfield(qs, 'FAULT_CLASS'):#x}, expected {cls:#x}"
    check_fault(b, fseq, cls)
    if event not in ("cq", "status"):
        b.check_status_record()
    assert any(r[0] == cls for r in b.records), f"no fault record of class {cls:#x}: {b.records}"
    for r in b.records:
        if r[0] in (ERR["AXI_WR_PAYLOAD"], ERR["AXI_RD_SQ"], ERR["AXI_WR_CQ"], ERR["AXI_WR_STATUS"]):
            assert r[4] == SLVERR, f"fault record RESP {r[4]}"
        if r[0] == cls and fseq is not None:
            assert r[2] and r[3] == fseq, f"fault record sequence {r}"
    b.mem.rd_err.clear()
    b.mem.wr_err.clear()
    b.arm = None
    await b.cmd("RESET", "DISABLED")


def check_fault(b, fseq, cls):
    n = b.cons
    if fseq is not None:
        assert n == fseq + 1, f"{n} entries published, the faulting entry is {fseq}"
        s = b.ents[fseq]["STATUS"]
        assert sfield(s, "ERROR") and sfield(s, "CLASS") == cls, \
            f"faulting entry {fseq}: STATUS {s:#x}, expected ERROR class {cls:#x}"
    for seq in range(n):
        if seq == fseq:
            continue
        s = b.ents[seq]["STATUS"]
        assert not sfield(s, "ERROR"), f"entry {seq}: STATUS {s:#x}"
        if fseq is None:
            assert not sfield(s, "ABORTED"), f"entry {seq} (fault without an entry): STATUS {s:#x}"


async def finish_clean(b):
    """No more packets: every one placed, STOP retires the unused buffers."""
    rng = b.rng
    t0 = b.cycle
    while not (b.src.idle() and all(pk.matched or b.lossy(pk) for pk in b.packets)):
        await b.post(rng.randint(1, 4))
        await ClockCycles(b.dut.clk, rng.randint(0, 200))
        await b.consume()
        assert b.cycle - t0 < 2_000_000, \
            f"packets never placed: next {b.next_idx} of {len(b.packets)}, source idle {b.src.idle()}"
    if b.drain:
        # every packet taken is placed or dropped: wait for the port to empty
        await b.wait_for("BUF_EMPTY", lambda qs: b.qfield(qs, "BUF_EMPTY"), post=True)
        for _ in range(4):
            await ClockCycles(b.dut.clk, 200)
            await b.consume()
        lost = [pk.idx for pk in b.packets if pk.life == b.life and not pk.matched and not pk.lost]
        assert len(lost) == b.drops - b.drops0, \
            f"{len(lost)} packets dropped {lost}, DROP_NORES pulses {b.drops - b.drops0}"
    b.event = "stop"                    # STOP retires the unused buffers (ABORTED)
    await b.cmd("STOP")
    await b.wait_for("QUIESCENT", lambda qs: b.st(qs) == QST["QUIESCENT"])
    await b.consume()
    assert b.cons == await b.rreg("SQ_CONSUMER"), "QUIESCENT with fetched buffers unpublished"
    b.check_status_record()
    await b.cmd("RESET", "DISABLED")


async def stop_enable(b):
    """STOP: the packet on the input is cut (ABORTED, TRUNCATED, its bytes
    written), fetched buffers are retired; QUIESCENT once all published.
    Then ENABLE."""
    await b.cmd("STOP")
    await b.wait_for("QUIESCENT", lambda qs: b.st(qs) == QST["QUIESCENT"])
    await b.consume()
    assert b.cons == await b.rreg("SQ_CONSUMER"), "QUIESCENT with fetched buffers unpublished"
    await b.cmd("ENABLE", "RUNNING")
    b.life += 1                         # a packet that started before ENABLE may be lost to resync


@cocotb.test()
async def lifetimes(dut):
    """Queue lifetimes, one event each."""
    await start(dut)
    rng = random.Random(seed())
    b = Bench(dut, rng)
    events = EVENTS * 2
    rng.shuffle(events)
    for i, event in enumerate(events):
        b.axi.slow = rng.choice([0.0, 0.3, 0.7])
        b.src.slow = rng.choice([0.0, 0.2, 0.8])
        dut._log.info(f"lifetime {i}: {event} (AXI slow {b.axi.slow}, source slow {b.src.slow})")
        await lifetime(b, event)
    dut._log.info(f"entries: {b.seen}, DROP_NORES {b.drops}")
    for k in ("placed", "truncated", "bad", "empty", "unused", "error"):
        assert b.seen[k], f"no {k} entry in the whole run: {b.seen}"
    assert b.drops, "no DROP_NORES in the whole run"



@cocotb.test()
async def later_fault_keeps_owed(dut):
    """A rejection fixes the fault boundary behind two placed packets A and
    B; then A's first piece fails while A still has pieces to issue or
    offered (the write mover's commands and results are held, as behind
    other queues on a shared mover). B's entry is still owed: B must be
    written and published normally, only A's rest skipped (not the whole
    FIFO drained). With A exactly four pieces, A's last piece is offered
    before its END is known (the END FIFO lags), so A's END is taken by
    that piece and must not be skipped again (B's would go)."""
    await start(dut)
    rng = random.Random(seed() + 1)
    b = Bench(dut, rng)
    p = b.p
    MV_PORT_LSB, MV_STREAM = 2, 0
    chunk = p.chunk
    for attempt, pieces in enumerate((6, 4, 6, 4)):
        n_a = min(p.max_len, pieces * chunk) // 4 * 4
        assert n_a > (pieces - 1) * chunk, f"the test needs {pieces} pieces in a packet"
        b.event = "double"
        b.fault = {}
        b.src.slow = 0.0
        b.axi.slow = 0.3
        await b.configure(drain=False, max_packet=0)
        b.records.clear()
        a = SPacket(len(b.packets), (ID_TAG | len(b.packets)).to_bytes(4, "little")
                    + bytes(rng.getrandbits(8) for _ in range(n_a - 4)), None)
        b.packets.append(a)
        bb = SPacket(len(b.packets), (ID_TAG | len(b.packets)).to_bytes(4, "little") + bytes(range(12)), None)
        b.packets.append(bb)
        for k in range(2):
            seq = b.prod
            addr = PAY_BASE + (seq & ((1 << b.sq_log2) - 1)) * p.slot
            ln = b.off + p.max_len
            b.mem.write(addr, bytes([GUARD]) * p.slot)
            b.write_entry(seq, addr, ln, 0x100 + k)
            b.bufs.append((addr, ln, 0x100 + k))
            b.prod += 1
            if k == 0:
                b.mem.wr_err.append((addr, addr + chunk))       # A's first piece fails
        # the write mover's results are held from the start, its commands
        # after A's first piece: A and B arrive, then the rejection decides,
        # then A's failed result comes with A's later pieces still unissued
        dut.wm_res_hold.value = 1
        await b.wreg("SQ_PRODUCER", b.prod)
        while True:
            await RisingEdge(dut.clk)
            await ReadOnly()
            if one(dut.wm_cmd_valid) and one(dut.wm_cmd_ready) and not one(dut.wm_hold) and (
                    int(dut.wm_cmd_data.value) >> MV_PORT_LSB & 3) == MV_STREAM:
                break
            if not b.src.queue and b.src.cur is None:
                b.src.queue += [a, bb]
        await RisingEdge(dut.clk)
        dut.wm_hold.value = 1
        t0 = b.cycle
        while not (a.done and bb.done) and b.cycle - t0 < 60_000:
            await ClockCycles(dut.clk, 8)
        assert a.done and bb.done, f"A and B never fully taken (A {a.taken}, B {bb.taken} bytes)"
        await b.post(1, bad_at=0)                   # entry 2: DESC_MALFORMED, the first fault
        await ClockCycles(dut.clk, 400)
        qs = await b.qstatus()
        assert b.st(qs) == QST["FAULT"] and b.qfield(qs, "FAULT_CLASS") == ERR["DESC_MALFORMED"], \
            f"the rejection did not fault first (Q_STATUS {qs:#x})"
        await RisingEdge(dut.clk)
        dut.wm_res_hold.value = 0
        await ClockCycles(dut.clk, 100)
        dut.wm_hold.value = 0
        qs = await b.wait_for("FAULT and MEM_QUIESCENT",
                              lambda qs: b.st(qs) == QST["FAULT"] and b.qfield(qs, "MEM_QUIESCENT"))
        await ClockCycles(dut.clk, 50)
        await b.consume()
        assert b.cons == 3, f"{b.cons} entries published, the rejected entry is 2"
        s0, s1, s2 = (b.ents[q]["STATUS"] for q in range(3))
        assert sfield(s0, "ERROR") and sfield(s0, "CLASS") == ERR["AXI_WR_PAYLOAD"], f"entry 0 STATUS {s0:#x}"
        assert sfield(s2, "ERROR") and sfield(s2, "CLASS") == ERR["DESC_MALFORMED"], f"entry 2 STATUS {s2:#x}"
        assert not sfield(s1, "ERROR") and not sfield(s1, "ABORTED"), f"entry 1 STATUS {s1:#x}"
        assert b.placed.get(1) == bb.idx, f"entry 1 holds packet {b.placed.get(1)}, not B"
        qs = await b.qstatus()
        assert b.qfield(qs, "BUF_EMPTY"), f"bytes left in the port (Q_STATUS {qs:#x})"
        b.mem.wr_err.clear()
        await b.cmd("RESET", "DISABLED")
        b.next_idx = len(b.packets)
        dut._log.info(f"attempt {attempt} ({pieces} pieces): passed")


@cocotb.test()
async def payload_fault_long_packet(dut):
    """The first piece of a packet longer than the FIFO fails while the
    packet still streams in: the FIFO fills with its beats, and its END can
    arrive only if they are popped. The queue must fault, publish the
    entry with AXI_WR_PAYLOAD and become memory-quiescent; with DRAIN the
    cut tail is then taken and dropped."""
    await start(dut)
    rng = random.Random(seed() + 2)
    b = Bench(dut, rng)
    p = b.p
    fifo = (1 << int(dut.RBUF_LOG2.value)) * p.dwb
    n = p.max_len // 4 * 4
    if n < 4 * fifo or p.chunk > 2 * p.dwb:
        dut._log.info(f"skipped: the FIFO ({fifo} bytes) and the pieces in flight hold too much of the packet")
        return
    for attempt in range(2):
        b.event = "double"
        b.fault = {}
        b.src.slow = 0.0
        b.axi.slow = 0.3
        await b.configure(drain=True, max_packet=0)      # the cut tail is taken in FAULT
        b.records.clear()
        a = SPacket(len(b.packets), (ID_TAG | len(b.packets)).to_bytes(4, "little")
                    + bytes(rng.getrandbits(8) for _ in range(n - 4)), None)
        b.packets.append(a)
        seq = b.prod
        addr = PAY_BASE + (seq & ((1 << b.sq_log2) - 1)) * p.slot
        b.mem.write(addr, bytes([GUARD]) * p.slot)
        b.write_entry(seq, addr, b.off + p.max_len, 0x200)
        b.bufs.append((addr, b.off + p.max_len, 0x200))
        b.prod += 1
        b.mem.wr_err.append((addr, addr + p.chunk))         # the first piece fails
        dut.wm_res_hold.value = attempt                     # attempt 1: the error comes late
        await b.wreg("SQ_PRODUCER", b.prod)
        while await b.rreg("SQ_CONSUMER") != b.prod:       # fetched, or DRAIN drops the packet
            await ClockCycles(dut.clk, 20)
        await ClockCycles(dut.clk, 50)
        b.src.queue.append(a)
        if attempt:
            await ClockCycles(dut.clk, 40 * (fifo // 4) + 400)
            assert not a.done, "the source was not held by the full FIFO"
            dut.wm_res_hold.value = 0
        qs = await b.wait_for("FAULT and MEM_QUIESCENT",
                              lambda qs: b.st(qs) == QST["FAULT"] and b.qfield(qs, "MEM_QUIESCENT"))
        assert b.qfield(qs, "FAULT_CLASS") == ERR["AXI_WR_PAYLOAD"], f"Q_STATUS {qs:#x}"
        t0 = b.cycle
        while not a.done and b.cycle - t0 < 200_000:
            await ClockCycles(dut.clk, 16)
        assert a.done, "the rest of the packet was never taken"
        await ClockCycles(dut.clk, 50)
        await b.consume()
        assert b.cons == seq + 1, f"{b.cons - seq} entries published, expected 1"
        st = b.ents[seq]["STATUS"]
        assert sfield(st, "ERROR") and sfield(st, "CLASS") == ERR["AXI_WR_PAYLOAD"], f"STATUS {st:#x}"
        qs = await b.qstatus()
        assert b.qfield(qs, "BUF_EMPTY"), f"bytes left in the port (Q_STATUS {qs:#x})"
        b.mem.wr_err.clear()
        await b.cmd("RESET", "DISABLED")
        b.next_idx = len(b.packets)
        dut._log.info(f"attempt {attempt}: passed")


@cocotb.test()
async def stop_cut_sweep(dut):
    """STOP at every clock across a packet of CHUNK + 1 bytes: wherever the
    cut lands (an empty TLAST after a full word left the packer gives an
    END beat without bytes), the queue reaches QUIESCENT with the port
    empty and the cut entry is ABORTED and TRUNCATED."""
    await start(dut)
    rng = random.Random(seed() + 2)
    b = Bench(dut, rng)
    p = b.p
    n = p.chunk + 1
    span = n // p.stb + 6
    for d in range(span):
        b.event = "stop"
        b.fault = {}
        b.src.slow = 0.0
        b.axi.slow = 0.0
        await b.configure(drain=False, max_packet=0)
        await b.post(2)
        pk = SPacket(len(b.packets), (ID_TAG | len(b.packets)).to_bytes(4, "little")
                     + bytes(rng.getrandbits(8) for _ in range(n - 4)), None)
        b.packets.append(pk)
        b.src.queue.append(pk)
        t0 = b.cycle
        while pk.taken == 0:
            await RisingEdge(dut.clk)
            assert b.cycle - t0 < 20_000, "the packet never started"
        await ClockCycles(dut.clk, d)
        await b.cmd("STOP")
        await b.wait_for("QUIESCENT", lambda qs: b.st(qs) == QST["QUIESCENT"], limit=20_000)
        await b.consume()
        qs = await b.qstatus()
        assert b.qfield(qs, "BUF_EMPTY"), f"STOP {d} clocks in: bytes left in the port (Q_STATUS {qs:#x})"
        assert b.cons == await b.rreg("SQ_CONSUMER"), "QUIESCENT with fetched buffers unpublished"
        await b.cmd("RESET", "DISABLED")
        b.next_idx = len(b.packets)
    dut._log.info(f"STOP swept over {span} clocks")
