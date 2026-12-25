# axidmaZero - cocotb tests for the lite core (rtl/axidmaz_lite_core.v)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""rtl/axidmaz_lite_core.v as software and the stream peers see it
(docs/abi_lite.md): the AXI4-Lite slave, the TX channel on m_axis, the RX
channel on s_axis, the merged AXI4 master on a random-latency memory
with error regions. Expected results come from the lite model
(model/axidmazero_model/lite.py). Each test runs on the tier the build
has (ring or direct). Tests:

  - discovery: the management registers against LiteParams, reserved
    offsets, the channel reset values.
  - traffic: TX and RX packets at the same time with random lengths,
    buffers, stream gaps, memory latency, TUSER errors and RX packets
    longer than their buffer; every packet on the stream, every RX
    buffer (and the bytes around it), every RESULT / result register,
    DONE.
  - rx_handoff: a pipelined ring takes a second packet while writes from
    the first are stalled. Ordered completion, STOP and payload errors
    are checked while both packets are in flight.
  - tx_prime_fault: a RESULT write fails during the next packet's prime
    cycle. The next packet never appears on the stream.
  - interrupts: IRQ_ARM with the first unconsumed sequence, COUNT and
    AGE_US moderation, FORCE_IRQ, a stale arm, W1C, IRQ_MASK,
    IRQ_PENDING and the irq output with GLOBAL_CTRL.IRQ_EN.
  - stop: STOP in the middle of an RX packet (ABORTED with the bytes
    taken, RESYNC until the tail's TLAST, STOPPED, QUIESCENT), STOP with
    TX idle, ENABLE resumes both.
  - tlast_tuser: CONTROL.TLAST_TUSER drives TUSER on the TLAST beat only, flagged
    and clean packets back to back at every length class; TLAST_TUSER where
    it is not built (TX without TX_USER, RX) is DESC_MALFORMED. The
    sink checks on every test that TUSER is never high off TLAST.
  - faults: a TX payload read error, an RX descriptor rejected
    (DESC_UNSUPPORTED), an RX result or payload write error, an
    illegal PROD (ring) and a malformed TX length; ERROR_INFO /
    ERROR_SEQ, the FAULT cause, ANY_FAULT, RESET once quiet, a clean
    lifetime after it.
  - nores: an RX packet with no submission is held off and raises NORES
    once per starvation episode; with RX_DROP and CFG.DROP_NORES it is
    dropped and counted.
  - commands: CMD_ERR cases, partial writes of command registers, RWS
    registers outside DISABLED.
"""

import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, ReadOnly, RisingEdge
from cocotbext.axi import AxiLiteBus, AxiLiteMaster

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cocotb_txq import M32, Axi, Memory, one, seed  # noqa: E402
from axidmazero_model.lite import LiteParams, Result, rx_packet  # noqa: E402
from axidmazero_model.lite_abi import load_lite_abi  # noqa: E402

LITE = load_lite_abi()
QCMD = LITE.enums["qcmd"]
QST = LITE.enums["qstate"]
ERR = LITE.enums["errclass"]
TX, RX = 0, 1
RING_BASE = {TX: 0x40000, RX: 0x60000}      # aligned to any legal ring span up to 128 KiB
TX_PAY, RX_PAY = 0x10000, 0x80000
GUARD = 0xA5
HEARTBEAT_NS = 200_000
SLVERR = 2
TLAST_TUSER = LITE.field_of(LITE.control, "TLAST_TUSER").mask
# ADDR_HI builds: each channel in its own 4 GiB window (cut to the bits built);
# the bench keeps every TX address below RX_LOW and every RX one at or above it
WINDOW = {TX: 0xA5C3_96E1, RX: 0x5A3C_691E}
RX_LOW = RING_BASE[RX]


def cfield(reg, name, word):
    return LITE.creg(reg).field(name).get(word)


def cbit(reg, name):
    return LITE.creg(reg).field(name).mask


def mreg(name):
    return LITE.mreg(name).offset


class MemP:
    dwb = 4


class Sink:
    """m_axis: random TREADY; packets in arrival order, with TUSER on their
    TLAST beat in users (TUSER off TLAST fails at once)."""

    def __init__(self, dut, rng):
        self.dut, self.rng = dut, rng
        self.stb = len(dut.m_axis_tdata) // 8
        self.packets, self.cur = [], bytearray()
        self.users = []
        self.slow = 0.3
        self.taken = 0
        cocotb.start_soon(self.loop())

    async def loop(self):
        d = self.dut
        held = None
        while True:
            await RisingEdge(d.clk)
            d.m_axis_tready.value = int(self.rng.random() >= self.slow)
            await ReadOnly()
            valid, ready = one(d.m_axis_tvalid), one(d.m_axis_tready)
            if not valid:
                assert held is None, "TX withdrew a stalled beat"
                continue
            data = int(d.m_axis_tdata.value)
            keep = int(d.m_axis_tkeep.value)
            last = one(d.m_axis_tlast)
            assert d.m_axis_tuser.value.is_resolvable, "TX TUSER is X or Z on a valid beat"
            user = one(d.m_axis_tuser)
            beat = (data, keep, last, user)
            assert held is None or beat == held, "TX changed a stalled beat"
            held = None if ready else beat
            if ready:
                count = keep.bit_count()
                assert 0 < count <= self.stb and keep == (1 << count) - 1
                assert last or count == self.stb, "partial TX beat before TLAST"
                assert last or not user, "TX TUSER before TLAST"
                self.cur.extend(data.to_bytes(self.stb, "little")[:count])
                self.taken += count
                if one(d.m_axis_tlast):
                    self.packets.append(bytes(self.cur))
                    self.users.append(bool(user))
                    self.cur = bytearray()


class Source:
    """s_axis: packed beats with random gaps, TVALID held until taken."""

    def __init__(self, dut, rng):
        self.dut, self.rng = dut, rng
        self.stb = len(dut.s_axis_tdata) // 8
        self.queue = []                 # [data, errs, bytes taken]
        self.slow = 0.2
        for s in ("tvalid", "tlast", "tuser", "tdata", "tkeep"):
            getattr(dut, "s_axis_" + s).value = 0
        cocotb.start_soon(self.loop())

    def send(self, data, errs=None):
        pk = [bytes(data), list(errs) if errs else [False] * len(data), 0]
        self.queue.append(pk)
        return pk

    def idle(self):
        return not self.queue

    async def loop(self):
        d = self.dut
        held = False
        while True:
            await RisingEdge(d.clk)
            if held and self.ready:
                held = False
                pk = self.queue[0]
                pk[2] = min(pk[2] + self.stb, len(pk[0]))
                if pk[2] == len(pk[0]):
                    self.queue.pop(0)
            if not held and self.queue and self.rng.random() >= self.slow:
                data, errs, i = self.queue[0]
                beat = data[i:i+self.stb]
                d.s_axis_tdata.value = int.from_bytes(beat, "little")
                d.s_axis_tkeep.value = (1 << len(beat)) - 1
                d.s_axis_tuser.value = int(any(errs[i:i+self.stb]))
                d.s_axis_tlast.value = int(i + len(beat) == len(data))
                held = True
            d.s_axis_tvalid.value = int(held)
            await ReadOnly()
            self.ready = held and one(d.s_axis_tready)


class AddrTap:
    """m_axi_araddr / m_axi_awaddr as the bench's AXI slave sees them: each
    address read must carry the window of the channel owning its low 32
    bits, and the slave gets the low 32 bits (its memory is flat)."""

    def __init__(self, sig, window, name):
        self.sig, self.window, self.name = sig, window, name
        self.seen = {TX: 0, RX: 0}

    def check(self, v):
        """v, a whole address, carries its channel's window; returns the channel."""
        lo, hi = v & M32, v >> 32
        c = RX if lo >= RX_LOW else TX
        assert hi == self.window[c], f"{self.name} {v:#x}: window {hi:#x}, expected {self.window[c]:#x}"
        return c

    @property
    def value(self):
        v = int(self.sig.value)
        self.seen[self.check(v)] += 1
        return v & M32


class DutView:
    """The dut, with the AXI address outputs behind an AddrTap."""

    def __init__(self, dut, taps):
        self._dut, self._taps = dut, taps

    def __getattr__(self, name):
        return self._taps.get(name) or getattr(self._dut, name)


class Bench:
    def __init__(self, dut, rng):
        self.dut, self.rng = dut, rng
        g = lambda n: int(getattr(dut, n).value)           # noqa: E731
        self.p = LiteParams(descriptor_ring=g("DESCRIPTOR_RING"), ring_log2=g("RING_LOG2"),
                            stride_log2=g("DESC_STRIDE_LOG2"), tx_slots=g("TX_SLOTS") or None,
                            max_len=g("MAX_LEN"), rx_cap_max=g("RX_CAP_MAX"), max_burst=g("MAX_BURST"),
                            rx_fifo_words=g("RX_FIFO_WORDS") or None, rx_drop=g("RX_DROP"),
                            outstanding=g("OUTSTANDING"),
                            clk_hz=g("CLK_HZ"), impl_rev=g("IMPL_REV"), st_bytes_log2=g("ST_BYTES_LOG2"),
                            tx_user=g("TX_USER"), addr_bits=g("ADDR_BITS"))
        self.ring = bool(self.p.descriptor_ring)
        self.mem = Memory()
        self.window = {c: w & self.p.addr_hi_mask for c, w in WINDOW.items()}
        self.taps = {n: AddrTap(getattr(dut, n), self.window, n) for n in ("m_axi_araddr", "m_axi_awaddr")}
        self.axi = Axi(DutView(dut, self.taps), self.mem, MemP, rng)
        self.sink = Sink(dut, rng)
        self.src = Source(dut, rng)
        self.lite = AxiLiteMaster(AxiLiteBus.from_prefix(dut, "s_axil"), dut.clk, dut.rst_n,
                                  reset_active_level=False)
        self.lite.write_if.log.setLevel("WARNING")       # per-access logs slow the run
        self.lite.read_if.log.setLevel("WARNING")
        self.prod = {TX: 0, RX: 0}
        self.cons = {TX: 0, RX: 0}
        self.pend = {TX: [], RX: []}    # per channel, in sequence order: posted entries
        cocotb.start_soon(self.xcheck())

    async def xcheck(self):
        """Every clock: no X on the handshakes, and each AXI address carries
        its channel's window on every cycle VALID is high (not only at the
        handshake the slave samples) and holds, whole, until READY."""
        d = self.dut
        xs = ("m_axi_arvalid", "m_axi_awvalid", "m_axi_wvalid", "m_axis_tvalid", "s_axis_tready", "irq",
              "s_axil_bvalid", "s_axil_rvalid")
        addr = (("m_axi_arvalid", "m_axi_arready", "m_axi_araddr"),
                ("m_axi_awvalid", "m_axi_awready", "m_axi_awaddr"))
        held = {}       # address offered last clock without READY
        while True:
            await RisingEdge(d.clk)
            await ReadOnly()
            if not one(d.rst_n):
                held.clear()
                continue
            for n in xs:
                assert getattr(d, n).value.is_resolvable, f"X on {n}"
            for v, r, a in addr:
                if not one(getattr(d, v)):
                    assert a not in held, f"{v} dropped before its handshake"
                    continue
                full = int(getattr(d, a).value)
                self.taps[a].check(full)
                if a in held:
                    assert full == held[a], f"{a} moved while stalled: {held[a]:#x} -> {full:#x}"
                if one(getattr(d, r)):
                    held.pop(a, None)
                else:
                    held[a] = full

    # -- registers --------------------------------------------------------
    async def rd(self, addr):
        r = await self.lite.read(addr, 4)
        assert r.resp == 0
        return int.from_bytes(r.data, "little")

    async def wr(self, addr, v, strb=0xF):
        """A write with byte strobes strb (contiguous from lane 0: a shorter
        write sets WSTRB to its bytes)."""
        n = bin(strb).count("1")
        assert strb == (1 << n) - 1
        r = await self.lite.write(addr, (v & M32).to_bytes(4, "little")[:n])
        assert r.resp == 0

    def ca(self, c, name):
        return LITE.chan_reg_addr(c, name)

    async def crd(self, c, name):
        return await self.rd(self.ca(c, name))

    async def cwr(self, c, name, v, strb=0xF):
        await self.wr(self.ca(c, name), v, strb)

    async def state(self, c):
        return cfield("STATUS", "STATE", await self.crd(c, "STATUS"))

    async def cmd(self, c, name):
        await self.cwr(c, "CMD", QCMD[name])

    async def start(self, c, cfg=0):
        if self.p.addr_bits > 32:
            await self.cwr(c, "ADDR_HI", self.window[c])
        if self.ring:
            await self.cwr(c, "RING_BASE", RING_BASE[c])
        if cfg:
            await self.cwr(c, "CFG", cfg)
        await self.cmd(c, "CONFIGURE")
        await self.cmd(c, "ENABLE")
        assert await self.state(c) == QST["RUNNING"]
        self.prod[c] = self.cons[c] = 0
        self.pend[c] = []

    async def reset_chan(self, c):
        await self.cmd(c, "RESET")
        assert await self.state(c) == QST["DISABLED"]
        self.prod[c] = self.cons[c] = 0
        self.pend[c] = []

    async def wait_for(self, cond, what, limit=200_000):
        """Poll cond until it holds, at most `limit` clocks."""
        end = cocotb.utils.get_sim_time("ns") + 8 * limit
        while cocotb.utils.get_sim_time("ns") < end:
            if await cond():
                return
            await ClockCycles(self.dut.clk, 8)
        raise AssertionError(f"timeout waiting for {what}")

    async def wait_state(self, c, st):
        async def ok():
            return await self.state(c) == QST[st]
        await self.wait_for(ok, f"channel {c} {st}")

    # -- submissions ------------------------------------------------------
    def slot(self, c, seq):
        return RING_BASE[c] + ((seq % self.p.entries) << self.p.stride_log2)

    async def post(self, c, addr, control):
        """One submission: a ring descriptor and PROD, or ADDR and LEN."""
        seq = self.prod[c]
        if self.ring:
            s = self.slot(c, seq)
            self.mem.write(s, LITE.ring.pack({"BUFFER_ADDR": addr, "CONTROL": control,
                                              "SW_COOKIE": self.rng.getrandbits(32), "RESULT": 0xDEADBEEF}))
            self.prod[c] = (seq + 1) & 0xFFFF
            await self.cwr(c, "PROD", self.prod[c])
        else:
            await self.cwr(c, "ADDR", addr)
            await self.cwr(c, "LEN", control)
            self.prod[c] = (seq + 1) & 0xFFFF
        return seq

    async def done(self, c):
        return await self.crd(c, "DONE")

    async def result(self, c, seq):
        """RESULT of a completed entry: the in-place word or the registers."""
        if self.ring:
            return int.from_bytes(self.mem.read(self.slot(c, seq) + 12, 4), "little")
        st = await self.crd(c, "STATUS")
        assert cfield("STATUS", "DONE_VALID", st) and not cfield("STATUS", "BUSY", st)
        nb = await self.crd(c, "RESULT_BYTES")
        r = Result(nb, bool(cfield("STATUS", "BAD", st)), bool(cfield("STATUS", "TRUNCATED", st)),
                   bool(cfield("STATUS", "ABORTED", st)))
        assert cfield("STATUS", "RESULT_CLASS", st) == ERR[r.cls]
        return r.word()

    def room(self, c):
        cap = self.p.entries if self.ring else 1
        return cap - ((self.prod[c] - self.cons[c]) & 0xFFFF)

    # -- TX/RX helpers -----------------------------------------------------
    def tx_buffer(self, n):
        span = (self.p.max_len + 3) // 4 * 4 + 64
        k = self.prod[TX] % 64
        addr = TX_PAY + k * span + 4 * self.rng.randint(0, 15)
        data = bytes(self.rng.getrandbits(8) for _ in range(n))
        self.mem.write(addr, data)
        return addr, data

    def rx_buffer(self, cap):
        span = self.p.rx_cap_max + 128
        k = self.prod[RX] % 64
        addr = RX_PAY + 64 + k * span + 4 * self.rng.randint(0, 15)
        self.mem.write(addr - 64, bytes([GUARD]) * (cap + 128))
        return addr

    def check_rx(self, addr, cap, data, errs, word, cut=None):
        exp, written = rx_packet(cap, data, errs, cut)
        assert word == exp.word(), f"RX result {word:#x}, expected {exp.word():#x} ({exp})"
        assert self.mem.read(addr, len(written)) == written, "RX payload differs"
        assert self.mem.read(addr - 64, 64) == bytes([GUARD]) * 64, "RX write before the buffer"
        tail = self.mem.read(addr + len(written), cap + 64 - len(written))
        assert tail == bytes([GUARD]) * len(tail), "RX write past the written bytes"


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 8, unit="ns").start())

    async def heartbeat():
        while True:
            await ClockCycles(dut.clk, HEARTBEAT_NS // 8)
            dut._log.info("heartbeat")
    cocotb.start_soon(heartbeat())
    dut.rst_n.value = 0
    b = Bench(dut, random.Random(seed()))
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)
    return b


# ---------------------------------------------------------------------------
@cocotb.test()
async def discovery(dut):
    b = await setup(dut)
    p = b.p
    assert await b.rd(mreg("ID")) == LITE.meta["id"]
    assert await b.rd(mreg("VERSION")) == p.version_word()
    assert await b.rd(mreg("CAPS0")) == LITE.caps0()
    assert await b.rd(mreg("CAPS1")) == 0
    assert await b.rd(mreg("QUEUE_INFO")) == LITE.mreg("QUEUE_INFO").reset
    assert await b.rd(mreg("BUS_INFO")) == p.bus_info()
    assert await b.rd(mreg("MAX_LEN")) == p.max_len
    assert await b.rd(mreg("CLK_HZ")) == p.clk_hz
    assert await b.rd(mreg("LITE_INFO")) == p.lite_info()
    assert await b.rd(mreg("LITE_LIMITS")) == p.lite_limits()
    assert await b.rd(mreg("GLOBAL_STATUS")) == LITE.mreg("GLOBAL_STATUS").reset
    assert await b.rd(mreg("IRQ_PENDING")) == 0
    for off in (0x018, 0x020, 0x050, 0x0FC, 0x1000, 0x8080, 0x80FC, 0xFFFC):
        assert await b.rd(off) == 0, f"reserved {off:#x}"
    await b.wr(0x1000, 0xFFFFFFFF)
    for c in (TX, RX):
        for r in LITE.chan_regs:
            tier = LITE.tier[r.name]
            if tier != "both" and (tier == "ring") != b.ring:
                continue
            assert await b.crd(c, r.name) == r.reset, f"chan {c} {r.name}"


# ---------------------------------------------------------------------------
async def run_traffic(b, n_tx, n_rx, short=False):
    """n_tx TX and n_rx RX packets at the same time; everything checked."""
    p, rng = b.p, b.rng
    sent0 = len(b.sink.packets)
    tx_exp, rx_exp = [], []                # (seq, data) / (seq, addr, cap, data, errs)
    tlast_tuser = []                            # TUSER expected on each TX packet's TLAST beat

    async def tx_side():
        for i in range(n_tx):
            n = rng.choice([rng.randint(1, 70), rng.randint(1, p.max_len)]) if not short else rng.randint(1, 70)
            while b.room(TX) == 0:
                await reap_tx()
            addr, data = b.tx_buffer(n)
            ctl = n | (1 << 16 if rng.random() < 0.1 else 0)
            if p.tx_user and rng.random() < 0.3:
                ctl |= TLAST_TUSER
            seq = await b.post(TX, addr, ctl)
            tx_exp.append((seq, data))
            tlast_tuser.append(bool(ctl & TLAST_TUSER))
            b.pend[TX].append((seq, data))
        while b.pend[TX]:
            await reap_tx()

    async def reap_tx():
        d = await b.done(TX)
        while b.cons[TX] != d:
            seq, data = b.pend[TX].pop(0)
            assert seq == b.cons[TX]
            assert await b.result(TX, seq) == Result(len(data)).word()
            b.cons[TX] = (b.cons[TX] + 1) & 0xFFFF
        await ClockCycles(b.dut.clk, 20)

    async def rx_side():
        for i in range(n_rx):
            while b.room(RX) == 0:
                await reap_rx()
            cap = 4 * rng.randint(1, p.rx_cap_max // 4)
            if not short and rng.random() < 0.5:
                cap = p.rx_cap_max
            n = rng.choice([rng.randint(1, 70), rng.randint(1, cap + 8), rng.randint(60, min(1518, cap + 64))])
            data = bytes(rng.getrandbits(8) for _ in range(n))
            errs = [rng.random() < 0.002 for _ in range(n)]
            addr = b.rx_buffer(cap)
            seq = await b.post(RX, addr, cap)
            b.pend[RX].append((seq, addr, cap, data, errs))
            b.src.send(data, errs)
            if not b.ring:
                while b.pend[RX]:
                    await reap_rx()
        while b.pend[RX]:
            await reap_rx()

    async def reap_rx():
        d = await b.done(RX)
        while b.cons[RX] != d:
            seq, addr, cap, data, errs = b.pend[RX].pop(0)
            assert seq == b.cons[RX]
            b.check_rx(addr, cap, data, errs, await b.result(RX, seq))
            b.cons[RX] = (b.cons[RX] + 1) & 0xFFFF
        await ClockCycles(b.dut.clk, 20)

    async def stall_check():
        """Fail if neither DONE moves for 200k clocks while entries are
        pending; reads the channel blocks directly, so the bus timing is
        not changed."""
        last, idle = None, 0
        while True:
            await ClockCycles(b.dut.clk, 1000)
            v = (int(b.dut.u_tx_chan.done.value), int(b.dut.u_rx_chan.done.value))
            idle = idle + 1 if v == last and (b.pend[TX] or b.pend[RX]) else 0
            last = v
            assert idle < 200, f"no completion for 200k clocks: DONE {v}, pending {len(b.pend[TX])}/{len(b.pend[RX])}"
    mt = cocotb.start_soon(stall_check())
    t1 = cocotb.start_soon(tx_side())
    t2 = cocotb.start_soon(rx_side())
    await t1
    await t2
    mt.cancel()
    got = b.sink.packets[sent0:]
    assert [g for g in got] == [d for _, d in tx_exp], "TX stream differs"
    assert b.sink.users[sent0:] == tlast_tuser, "TX TUSER differs"


@cocotb.test()
async def traffic(dut):
    b = await setup(dut)
    await b.start(TX)
    await b.start(RX)
    n = 60 if b.ring else 25
    await run_traffic(b, n, n)
    for c in (TX, RX):
        st = await b.crd(c, "STATUS")
        assert cfield("STATUS", "STATE", st) == QST["RUNNING"]
        assert cfield("STATUS", "MEM_QUIET", st) and cfield("STATUS", "STREAM_QUIET", st)
        assert await b.crd(c, "IRQ_STATUS") == 0
    # sequences wrap the ring several times on a small ring
    if b.ring and b.p.ring_log2 <= 4:
        await run_traffic(b, 40, 40, short=True)
    if b.p.addr_bits > 32:
        # every kind of access went out in its channel's window: TX payload
        # reads and RX payload writes, and in the ring tier both channels'
        # descriptor reads and RESULT writes
        ar, aw = b.taps["m_axi_araddr"].seen, b.taps["m_axi_awaddr"].seen
        assert ar[TX] and aw[RX], (ar, aw)
        assert not b.ring or (ar[RX] and aw[TX]), (ar, aw)


@cocotb.test()
async def rx_handoff(dut):
    b = await setup(dut)
    if not b.ring or b.p.outstanding == 1:
        return

    await b.start(RX)
    b.axi.slow = b.src.slow = 0
    cap = b.p.rx_cap_max
    first = bytes(range(4 * b.p.max_burst - 3))

    async def stalled_pair(younger, younger_errors=None, fail_older=False):
        pairs = []
        for _ in range(2):
            addr = b.rx_buffer(cap)
            pairs.append((await b.post(RX, addr, cap), addr))
        await ClockCycles(dut.clk, 16)
        sent = b.src.send(first)
        for _ in first:
            if sent[2] and one(dut.u_rx.nd_v):
                break
            await ClockCycles(dut.clk, 1)
        assert 0 < sent[2] < len(first) and one(dut.u_rx.nd_v)

        b.axi.slow = 1
        if fail_older:
            _, addr = pairs[0]
            b.mem.wr_err.append((addr, addr + len(first)))
            b.axi.b_hold = True
        b.src.send(younger, younger_errors)
        return pairs

    second = b"\xf1"
    (seq0, addr0), (seq1, addr1) = await stalled_pair(second, [True])
    await ClockCycles(dut.clk, len(first) + 4)
    assert b.src.idle()
    assert await b.done(RX) == seq0
    b.axi.slow = 0
    await b.wait_for(lambda: _done_is(b, RX, seq1 + 1), "two RX completions after the stalled handoff")
    b.check_rx(addr0, cap, first, None, await b.result(RX, seq0))
    b.check_rx(addr1, cap, second, [True], await b.result(RX, seq1))

    # STOP cuts the newer packet while the writer still owns the older
    # one. The writer must publish the saved abort after the older result.
    long_second = bytes(4 * b.p.rx_fifo_words + 64)
    (seq0, addr0), (seq1, addr1) = await stalled_pair(long_second)
    await ClockCycles(dut.clk, len(first) + 4)
    assert one(dut.u_rx.next_v) and one(dut.u_rx.c_act)
    await b.cmd(RX, "STOP")
    await ClockCycles(dut.clk, 2)
    assert one(dut.u_rx.next_end) and one(dut.u_rx.next_abort)
    taken = int(dut.u_rx.c_cnt.value)
    assert 0 < taken < len(long_second)
    b.axi.slow = 0
    await b.wait_state(RX, "QUIESCENT")
    assert await b.done(RX) == seq1 + 1
    b.check_rx(addr0, cap, first, None, await b.result(RX, seq0))
    b.check_rx(addr1, cap, long_second, None, await b.result(RX, seq1), cut=taken)
    while not b.src.idle():
        await ClockCycles(dut.clk, 8)
    await b.cmd(RX, "ENABLE")

    # Delay the older payload SLVERR until the younger packet owns the
    # writer and the older packet is awaiting its write responses.
    (seq0, _), (seq1, _) = await stalled_pair(long_second, fail_older=True)
    await ClockCycles(dut.clk, len(first) + 4)
    assert one(dut.u_rx.next_v) and one(dut.u_rx.c_act)
    b.axi.slow = 0
    for _ in range(4 * b.p.max_burst + 16):
        if one(dut.u_rx.pd_v):
            break
        await ClockCycles(dut.clk, 1)
    assert one(dut.u_rx.pd_v) and one(dut.u_rx.c_act)
    assert int(dut.u_rx.w_seq.value) == seq1 and int(dut.u_rx.r_seq.value) == seq0
    b.axi.b_hold = False
    await b.wait_state(RX, "FAULT")
    assert await b.done(RX) == seq0
    assert await b.result(RX, seq0) == await b.result(RX, seq1) == 0xDEADBEEF
    await expect_fault(b, RX, "AXI_WR_PAYLOAD", seq0, SLVERR)


@cocotb.test()
async def rx_write_data_before_address_fault(dut):
    b = await setup(dut)
    if not b.ring or b.p.outstanding == 1:
        return

    await b.start(RX)
    b.axi.slow = b.src.slow = 0
    b.axi.aw_hold = b.axi.b_hold = True
    cap = b.p.rx_cap_max
    older = b.rx_buffer(cap)
    seq0 = await b.post(RX, older, cap)
    younger = b.rx_buffer(cap)
    seq1 = await b.post(RX, younger, cap)
    b.mem.wr_err.append((older, older + 4))
    b.src.send(b"\x12")
    b.src.send(b"\x34")

    for _ in range(64):
        if b.axi.wq and b.src.idle():
            break
        await ClockCycles(dut.clk, 1)
    assert len(b.axi.wq) == 1 and b.src.idle()
    for _ in range(4):
        assert not b.axi.aw and one(dut.m_axi_awvalid)
        assert b.taps["m_axi_awaddr"].value == older and int(dut.m_axi_awlen.value) == 0
        await ClockCycles(dut.clk, 1)

    await b.cmd(RX, "STOP")
    assert not one(dut.u_rx.mem_quiet)
    b.axi.aw_hold = False
    await ClockCycles(dut.clk, 32)
    assert list(b.axi.aw) == [(older, 1, 2), (younger, 1, 2)]
    assert len(b.axi.wq) == 2 and await b.done(RX) == seq0
    assert await b.result(RX, seq0) == await b.result(RX, seq1) == 0xDEADBEEF
    b.axi.b_hold = False
    await b.wait_state(RX, "FAULT")
    assert await b.done(RX) == seq0
    assert await b.result(RX, seq0) == await b.result(RX, seq1) == 0xDEADBEEF
    await expect_fault(b, RX, "AXI_WR_PAYLOAD", seq0, SLVERR)
    assert b.mem.read(older, 4) == bytes([GUARD]) * 4
    assert b.mem.read(younger, 4) == bytes([0x34, GUARD, GUARD, GUARD])


@cocotb.test()
async def rx_write_early_handoff(dut):
    b = await setup(dut)
    if b.p.outstanding == 1:
        return

    await b.start(RX)
    b.axi.slow = b.src.slow = 0
    cap = b.p.rx_cap_max
    for addr_first in (True, False):
        b.axi.w_hold = b.axi.b_hold = True
        b.axi.aw_hold = not addr_first
        addr = b.rx_buffer(cap)
        seq = await b.post(RX, addr, cap)
        b.src.send(b"\x56")
        for _ in range(64):
            await ClockCycles(dut.clk, 1)
            if one(dut.m_axi_wvalid) and (b.axi.aw if addr_first else one(dut.m_axi_awvalid)):
                break
        assert one(dut.m_axi_wvalid) and not b.axi.wq
        assert list(b.axi.aw) == ([(addr, 1, 2)] if addr_first else [])
        assert await b.done(RX) == seq
        await FallingEdge(dut.clk)
        b.axi.aw_hold = b.axi.w_hold = False
        for _ in range(8):
            await RisingEdge(dut.clk)
            await ReadOnly()
            if one(dut.m_axi_wvalid) and one(dut.m_axi_wready):
                break
        else:
            raise AssertionError("W did not transfer after WREADY was released")
        assert one(dut.m_axi_wlast)
        if not addr_first:
            assert one(dut.m_axi_awvalid) and one(dut.m_axi_awready)
        await RisingEdge(dut.clk)
        await ReadOnly()
        assert list(b.axi.aw) == [(addr, 1, 2)] and len(b.axi.wq) == 1
        w_idle = 0  # axidmaz_lite_rx W_IDLE encoding
        assert int(dut.u_rx.wst.value) == w_idle, "W_PAY did not exit on the final handshake"
        await RisingEdge(dut.clk)
        assert await b.done(RX) == seq
        b.axi.b_hold = False
        await b.wait_for(lambda: _done_is(b, RX, seq + 1), "RX completion after held B")
        b.check_rx(addr, cap, b"\x56", None, await b.result(RX, seq))


@cocotb.test()
@cocotb.parametrize(read_fault=[False, True])
async def rx_prefetched_fault_waits_for_older_result(dut, read_fault):
    b = await setup(dut)
    if not int(dut.PACKET_PREFETCH.value):
        return

    await b.start(RX)
    b.axi.slow = b.src.slow = 0
    b.axi.b_hold = True
    cap = b.p.rx_cap_max
    older = b.rx_buffer(cap)
    seq0 = await b.post(RX, older, cap)
    younger = b.rx_buffer(cap)
    if read_fault:
        bad_bd = b.slot(RX, b.prod[RX])
        b.mem.rd_err.append((bad_bd, bad_bd + 8))
    seq1 = await b.post(RX, younger if read_fault else younger + 1, cap)
    for _ in range(64):
        if int(dut.u_rx.dq_cnt.value) == 2:
            break
        await ClockCycles(dut.clk, 1)
    assert int(dut.u_rx.dq_cnt.value) == 2
    assert await b.state(RX) == QST["RUNNING"]
    if not read_fault:
        # STOP discards a speculative validation error. ENABLE refetches it.
        await b.cmd(RX, "STOP")
        await b.wait_state(RX, "QUIESCENT")
        assert await b.done(RX) == seq0
        await b.cmd(RX, "ENABLE")
    b.src.send(b"\xa7")
    await ClockCycles(dut.clk, 40)
    assert b.src.idle() and await b.done(RX) == seq0
    assert await b.state(RX) == QST["RUNNING"]
    b.axi.b_hold = False
    await b.wait_state(RX, "FAULT")
    assert await b.done(RX) == seq1
    b.check_rx(older, cap, b"\xa7", None, await b.result(RX, seq0))
    assert await b.result(RX, seq1) == 0xDEADBEEF
    if read_fault:
        await expect_fault(b, RX, "AXI_RD_DESC", seq1, SLVERR)
    else:
        await expect_fault(b, RX, "DESC_UNSUPPORTED", seq1)


@cocotb.test()
async def rx_prefetch_stop_drains_held_address(dut):
    b = await setup(dut)
    if not int(dut.PACKET_PREFETCH.value):
        return

    await b.start(RX)
    b.axi.slow = b.src.slow = 0
    b.axi.ar_stall_at = b.axi.n_ar + 1
    cap = b.p.rx_cap_max
    buffers = []
    for data in (b"\xd1", b"\xe2"):
        addr = b.rx_buffer(cap)
        buffers.append((await b.post(RX, addr, cap), addr, data))
    held = b.slot(RX, buffers[1][0])
    for _ in range(64):
        await ClockCycles(dut.clk, 1)
        if one(dut.m_axi_arvalid) and int(dut.m_axi_araddr.value) & M32 == held:
            break
    else:
        raise AssertionError("younger descriptor address was not offered")
    assert not one(dut.m_axi_arready)

    await b.cmd(RX, "STOP")
    await b.cmd(RX, "ENABLE")
    assert await b.state(RX) == QST["STOPPING"]
    assert one(dut.m_axi_arvalid) and int(dut.m_axi_araddr.value) & M32 == held
    b.axi.ar_stall_at = None
    await b.wait_state(RX, "QUIESCENT")
    await b.cmd(RX, "ENABLE")
    for _, _, data in buffers:
        b.src.send(data)
    await b.wait_for(lambda: _done_is(b, RX, 2), "RX buffers after draining the stale fetch")
    for seq, addr, data in buffers:
        b.check_rx(addr, cap, data, None, await b.result(RX, seq))


@cocotb.test()
@cocotb.parametrize(admit_older=[False, True])
async def rx_prefetch_read_fault_during_stop(dut, admit_older):
    b = await setup(dut)
    if not int(dut.PACKET_PREFETCH.value):
        return

    await b.start(RX)
    b.axi.slow = b.src.slow = 0
    b.axi.b_hold = True
    b.axi.ar_stall_at = b.axi.n_ar + 1
    cap = b.p.rx_cap_max
    older = b.rx_buffer(cap)
    seq0 = await b.post(RX, older, cap)
    younger = b.rx_buffer(cap)
    bad_bd = b.slot(RX, b.prod[RX])
    b.mem.rd_err.append((bad_bd, bad_bd + 8))
    seq1 = await b.post(RX, younger, cap)
    if admit_older:
        b.src.send(b"\xb4")
    for _ in range(64):
        await ClockCycles(dut.clk, 1)
        if b.src.idle() and one(dut.m_axi_arvalid) and int(dut.m_axi_araddr.value) & M32 == bad_bd:
            break
    else:
        raise AssertionError("younger descriptor address was not held as expected")

    await b.cmd(RX, "STOP")
    assert await b.state(RX) == QST["STOPPING"]
    b.axi.ar_stall_at = None
    await ClockCycles(dut.clk, 24)
    if admit_older:
        assert await b.state(RX) == QST["STOPPING"] and await b.done(RX) == seq0
    b.axi.b_hold = False
    await ClockCycles(dut.clk, 48)
    assert await b.state(RX) == QST["FAULT"], "STOP lost a prefetched AXI read error"
    assert await b.done(RX) == (seq1 if admit_older else seq0)
    if admit_older:
        b.check_rx(older, cap, b"\xb4", None, await b.result(RX, seq0))
    else:
        assert await b.result(RX, seq0) == 0xDEADBEEF
    assert await b.result(RX, seq1) == 0xDEADBEEF
    await expect_fault(b, RX, "AXI_RD_DESC", seq1, SLVERR)


@cocotb.test()
async def tx_prefetch_fills_all_packet_slots(dut):
    b = await setup(dut)
    if not int(dut.PACKET_PREFETCH.value):
        return

    await b.start(TX)
    b.axi.slow = 0
    b.sink.slow = 1
    sent = []
    for index in range(min(b.p.entries, 18)):
        addr, data = b.tx_buffer(1 + index % 7)
        await b.post(TX, addr, len(data))
        sent.append(data)
    for _ in range(512):
        if int(dut.u_tx.wb.value) == 16:
            break
        await ClockCycles(dut.clk, 1)
    await ClockCycles(dut.clk, 16)
    assert int(dut.u_tx.ws.value) == int(dut.u_tx.wb.value) == 16
    assert await b.done(TX) == 0 and not b.sink.packets
    b.sink.slow = 0
    await b.wait_for(lambda: _done_is(b, TX, len(sent)), "TX completions across packed-slot wrap")
    assert b.sink.packets == sent


@cocotb.test()
async def tx_prime_fault(dut):
    b = await setup(dut)
    if not b.ring or b.p.outstanding == 1 or b.p.tx_slots != 2:
        return

    await b.start(TX)
    b.axi.slow, b.sink.slow = 0, 1
    addr, first = b.tx_buffer(16)
    seq = await b.post(TX, addr, len(first))
    addr, second = b.tx_buffer(24)
    await b.post(TX, addr, len(second))
    tx = dut.u_tx
    for _ in range(256):
        if int(tx.sf.value) == 3:
            break
        await ClockCycles(dut.clk, 1)
    assert int(tx.sf.value) == 3

    result = b.slot(TX, seq) + 12
    b.mem.wr_err.append((result, result + 4))
    b.axi.slow, b.axi.b_hold, b.sink.slow = 1, True, 0
    for _ in range(64):
        await RisingEdge(dut.clk)
        await ReadOnly()
        if one(dut.m_axi_awvalid) and one(dut.m_axi_wvalid):
            break
    assert one(dut.m_axi_awvalid) and one(dut.m_axi_wvalid)

    # The independent ready decisions take AW and W on different clocks.
    b.axi.rng, b.axi.slow = random.Random(7), 0.5
    aw_cycle = w_cycle = None
    for cycle in range(64):
        await RisingEdge(dut.clk)
        await ReadOnly()
        if one(dut.m_axi_awvalid) and one(dut.m_axi_awready):
            aw_cycle = cycle
        if one(dut.m_axi_wvalid) and one(dut.m_axi_wready):
            w_cycle = cycle
        if one(tx.prime):
            break
    assert aw_cycle is not None and w_cycle is not None and aw_cycle != w_cycle
    assert one(tx.prime) and int(tx.st.value) == int(tx.S_RES.value)

    # Release the delayed B while the state changes to PRIME. A failing
    # RESULT must prevent the slot from starting on the following edge.
    b.axi.b_hold, b.axi.slow = False, 0
    await RisingEdge(dut.clk)
    await ReadOnly()
    assert int(tx.st.value) == int(tx.S_PRIME.value)
    assert one(tx.wr_err) and not one(dut.m_axis_tvalid)
    await RisingEdge(dut.clk)
    await b.wait_state(TX, "FAULT")
    assert b.sink.packets == [first] and not b.sink.cur
    assert await b.done(TX) == seq
    assert await b.result(TX, seq) == 0xDEADBEEF
    await expect_fault(b, TX, "AXI_WR_RESULT", seq, SLVERR)


# ---------------------------------------------------------------------------
@cocotb.test()
async def interrupts(dut):
    b = await setup(dut)
    d = dut
    await b.start(TX)
    await b.wr(mreg("GLOBAL_CTRL"), 1)
    await b.cwr(TX, "IRQ_MASK", cbit("IRQ_STATUS", "COMPLETE"))
    complete = cbit("IRQ_STATUS", "COMPLETE")

    async def send(k, force=False):
        for _ in range(k):
            addr, data = b.tx_buffer(b.rng.randint(1, 40))
            await b.post(TX, addr, len(data) | (1 << 16 if force else 0))
            async def ok():
                return await b.done(TX) == b.prod[TX]
            await b.wait_for(ok, "TX done")
        b.cons[TX] = b.prod[TX]

    # COUNT = 3, AGE_US = 255
    await b.cwr(TX, "IRQ_COAL", 3 | 255 << 8)
    await b.cwr(TX, "IRQ_ARM", await b.done(TX))
    assert cfield("STATUS", "ARMED", await b.crd(TX, "STATUS"))
    await send(2)
    assert await b.crd(TX, "IRQ_STATUS") == 0 and not one(d.irq)
    await send(1)
    assert await b.crd(TX, "IRQ_STATUS") == complete
    await ClockCycles(d.clk, 2)
    assert one(d.irq) and await b.rd(mreg("IRQ_PENDING")) == 1
    assert not cfield("STATUS", "ARMED", await b.crd(TX, "STATUS"))
    await b.cwr(TX, "IRQ_STATUS", complete)
    assert await b.crd(TX, "IRQ_STATUS") == 0
    await ClockCycles(d.clk, 2)
    assert not one(d.irq)

    # disarmed: completions do not raise COMPLETE
    await send(4)
    assert await b.crd(TX, "IRQ_STATUS") == 0

    # a stale arm notifies at once and stays disarmed
    await b.cwr(TX, "IRQ_ARM", (await b.done(TX) - 1) & 0xFFFF)
    assert await b.crd(TX, "IRQ_STATUS") == complete
    assert not cfield("STATUS", "ARMED", await b.crd(TX, "STATUS"))
    await b.cwr(TX, "IRQ_STATUS", complete)

    # FORCE_IRQ bypasses COUNT
    await b.cwr(TX, "IRQ_COAL", 200 | 255 << 8)
    await b.cwr(TX, "IRQ_ARM", await b.done(TX))
    await send(1, force=True)
    assert await b.crd(TX, "IRQ_STATUS") == complete
    await b.cwr(TX, "IRQ_STATUS", complete)

    # AGE_US = 3 after the first completion
    await b.cwr(TX, "IRQ_COAL", 200 | 3 << 8)
    await b.cwr(TX, "IRQ_ARM", await b.done(TX))
    addr, data = b.tx_buffer(8)
    await b.post(TX, addr, 8)
    async def first():
        return await b.done(TX) == b.prod[TX]
    await b.wait_for(first, "TX done")
    t0 = cocotb.utils.get_sim_time("ns")
    async def raised():
        return await b.crd(TX, "IRQ_STATUS") == complete
    await b.wait_for(raised, "AGE_US notification", limit=20_000)
    dt = cocotb.utils.get_sim_time("ns") - t0
    us = b.p.clk_hz // 1_000_000 * 8                     # ns per microsecond tick at the 8 ns bench clock
    assert dt <= 4 * us + 2_000, f"AGE_US notification after {dt} ns"
    b.cons[TX] = b.prod[TX]

    # a lowered COUNT notifies at once
    await b.cwr(TX, "IRQ_STATUS", complete)
    await b.cwr(TX, "IRQ_COAL", 10 | 255 << 8)
    await b.cwr(TX, "IRQ_ARM", await b.done(TX))
    await send(2)
    assert await b.crd(TX, "IRQ_STATUS") == 0
    await b.cwr(TX, "IRQ_COAL", 2 | 255 << 8)
    assert await b.crd(TX, "IRQ_STATUS") == complete

    # masked causes stay pending, IRQ_EN gates the output only
    await b.cwr(TX, "IRQ_MASK", 0)
    await ClockCycles(d.clk, 2)
    assert not one(d.irq) and await b.rd(mreg("IRQ_PENDING")) == 0
    await b.cwr(TX, "IRQ_MASK", complete)
    await b.wr(mreg("GLOBAL_CTRL"), 0)
    await ClockCycles(d.clk, 2)
    assert not one(d.irq) and await b.rd(mreg("IRQ_PENDING")) == 1
    # IRQ_ARM with upper bits set is CMD_ERR
    await b.cwr(TX, "IRQ_ARM", 0x10000)
    assert await b.crd(TX, "IRQ_STATUS") & cbit("IRQ_STATUS", "CMD_ERR")


# ---------------------------------------------------------------------------
@cocotb.test()
async def stop(dut):
    b = await setup(dut)
    await b.start(TX)
    await b.start(RX)
    b.src.slow = 0.6
    cap = b.p.rx_cap_max
    addr = b.rx_buffer(cap)
    seq = await b.post(RX, addr, cap)
    n = min(cap - 4, 600)
    data = bytes(b.rng.getrandbits(8) for _ in range(n))
    errs = [i == 3 for i in range(n)]
    pk = b.src.send(data, errs)
    while pk[2] < 40:
        await ClockCycles(dut.clk, 4)
    await b.cmd(RX, "STOP")
    await b.cmd(TX, "STOP")
    await b.wait_state(RX, "QUIESCENT")
    await b.wait_state(TX, "QUIESCENT")
    for c in (TX, RX):
        assert await b.crd(c, "IRQ_STATUS") == cbit("IRQ_STATUS", "STOPPED")
    assert await b.done(RX) == 1
    word = await b.result(RX, seq)
    r = LITE.field_of(LITE.result, "BYTES").get(word)
    assert 40 <= r < n
    b.check_rx(addr, cap, data, errs, word, cut=r)
    st = await b.crd(RX, "STATUS")
    if not b.src.idle():
        assert cfield("STATUS", "RESYNC", st) and not cfield("STATUS", "STREAM_QUIET", st)
    b.src.slow = 0.1
    while not b.src.idle():
        await ClockCycles(dut.clk, 8)
    await ClockCycles(dut.clk, 4)
    st = await b.crd(RX, "STATUS")
    assert not cfield("STATUS", "RESYNC", st) and cfield("STATUS", "STREAM_QUIET", st)
    # a submission posted while stopped waits; ENABLE resumes
    b.cons[RX] = b.prod[RX]
    await b.cwr(RX, "IRQ_STATUS", 0x1F)
    await b.cwr(TX, "IRQ_STATUS", 0x1F)
    addr, tdata = b.tx_buffer(33)
    await b.post(TX, addr, 33)
    await ClockCycles(dut.clk, 200)
    assert await b.done(TX) == 0
    await b.cmd(TX, "ENABLE")
    await b.cmd(RX, "ENABLE")
    async def ok():
        return await b.done(TX) == 1
    await b.wait_for(ok, "TX after ENABLE")
    assert b.sink.packets[-1] == tdata
    b.cons[TX] = 1
    await run_traffic(b, 6, 6, short=True)


# ---------------------------------------------------------------------------
async def expect_fault(b, c, cls, seq=None, resp=0):
    await b.wait_state(c, "FAULT")
    info = await b.crd(c, "ERROR_INFO")
    assert cfield("ERROR_INFO", "VALID", info)
    assert cfield("ERROR_INFO", "CLASS", info) == ERR[cls], f"class {cfield('ERROR_INFO', 'CLASS', info):#x}"
    assert cfield("ERROR_INFO", "SEQ_VALID", info) == int(seq is not None)
    assert cfield("ERROR_INFO", "RESP", info) == resp
    assert await b.crd(c, "ERROR_SEQ") == (seq or 0)
    assert cfield("STATUS", "FAULT_CLASS", await b.crd(c, "STATUS")) == ERR[cls]
    assert await b.crd(c, "IRQ_STATUS") & cbit("IRQ_STATUS", "FAULT")
    assert await b.rd(mreg("GLOBAL_STATUS")) & LITE.mreg("GLOBAL_STATUS").field("ANY_FAULT").mask

    async def quiet():
        st = await b.crd(c, "STATUS")
        return cfield("STATUS", "MEM_QUIET", st) and (c == RX or cfield("STATUS", "STREAM_QUIET", st))
    await b.wait_for(quiet, "quiet after the fault")
    await b.reset_chan(c)
    assert await b.crd(c, "ERROR_INFO") == 0 and await b.crd(c, "IRQ_STATUS") == 0


@cocotb.test()
async def faults(dut):
    b = await setup(dut)
    mem = b.mem
    await b.start(TX)
    await b.start(RX)
    await run_traffic(b, 3, 3, short=True)

    # TX payload read error on the second packet: the first is sent
    a1, d1 = b.tx_buffer(20)
    s1 = await b.post(TX, a1, 20)
    if not b.ring:                                      # one transfer at a time
        await b.wait_for(lambda: _done_is(b, TX, (s1 + 1) & 0xFFFF), "first TX")
    a2, d2 = b.tx_buffer(100)
    mem.rd_err.append((a2 + 40, a2 + 44))
    s2 = await b.post(TX, a2, 100)
    await expect_fault(b, TX, "AXI_RD_PAYLOAD", s2, SLVERR)
    assert d2 not in b.sink.packets and d1 in b.sink.packets
    mem.rd_err.clear()

    # a malformed TX length (0) faults with its sequence, nothing sent
    await b.start(TX)
    n0 = len(b.sink.packets)
    s = await b.post(TX, TX_PAY, 0)
    await expect_fault(b, TX, "DESC_MALFORMED", s)
    assert len(b.sink.packets) == n0

    # an RX capacity that is not a multiple of 4
    s = await b.post(RX, RX_PAY + 64, 62)
    await expect_fault(b, RX, "DESC_UNSUPPORTED", s)

    # RX: the result (ring) or payload (direct) write fails
    await b.start(RX)
    addr = b.rx_buffer(256)
    s = await b.post(RX, addr, 256)
    if b.ring:
        mem.wr_err.append((b.slot(RX, s) + 12, b.slot(RX, s) + 16))
        cls = "AXI_WR_RESULT"
    else:
        mem.wr_err.append((addr, addr + 4))
        cls = "AXI_WR_PAYLOAD"
    b.src.send(bytes(range(100)))
    await expect_fault(b, RX, cls, s, SLVERR)
    assert await b.done(RX) == 0
    mem.wr_err.clear()
    while not b.src.idle():
        await ClockCycles(dut.clk, 8)

    if b.ring:
        # an illegal PROD: no sequence
        await b.start(TX)
        await b.cwr(TX, "PROD", b.p.entries + 1)
        await expect_fault(b, TX, "SEQ_ILLEGAL")
        # an RX descriptor read error
        await b.start(RX)
        mem.rd_err.append((b.slot(RX, 0), b.slot(RX, 0) + 4))
        await b.post(RX, RX_PAY + 64, 64)
        await expect_fault(b, RX, "AXI_RD_DESC", 0, SLVERR)
        mem.rd_err.clear()

    # a clean lifetime after the faults
    await b.start(TX)
    await b.start(RX)
    await run_traffic(b, 8, 8, short=True)
    assert not await b.rd(mreg("GLOBAL_STATUS")) & LITE.mreg("GLOBAL_STATUS").field("ANY_FAULT").mask


@cocotb.test()
async def stop_before_admission(dut):
    """Ring tier: STOP while a read request is stalled. A packet is admitted
    at its first payload request, so any packet sent after the STOP had its
    payload read offered before it; the rest stay pending and go after
    ENABLE, each once and in order. (With OUTSTANDING > 1 the stalled
    request is the next descriptor's, fetched ahead of the payload.)"""
    b = await setup(dut)
    if not b.ring:
        return
    axi = b.axi
    await b.start(TX)
    axi.ar_stall_at = axi.n_ar + 1
    bufs = []
    for _ in range(2):
        bufs.append(b.tx_buffer(40))                    # placed by PROD: one at a time
        await b.post(TX, bufs[-1][0], 40)
    await ClockCycles(dut.clk, 300)
    before = set(axi.offered)
    n0 = len(b.sink.packets)
    await b.cmd(TX, "STOP")
    axi.ar_stall_at = None
    await b.wait_state(TX, "QUIESCENT")
    for addr, data in bufs:
        if data in b.sink.packets[n0:]:
            assert addr in before, f"packet at {addr:#x} admitted after STOP"
    sent = await b.done(TX)
    assert b.sink.packets[n0:] == [d for _, d in bufs[:sent]]
    await b.cwr(TX, "IRQ_STATUS", 0x1F)
    await b.cmd(TX, "ENABLE")
    async def all_sent():
        return await b.done(TX) == 2
    await b.wait_for(all_sent, "both after ENABLE")
    assert b.sink.packets[n0:] == [d for _, d in bufs]


@cocotb.test()
async def stop_drops_fetch_fault(dut):
    """OUTSTANDING > 1, ring tier: STOP while descriptor 1's fetch-ahead
    request is stalled un-admits entry 0 and drops that fetch; its read
    error still faults and names entry 1. Nothing is sent."""
    b = await setup(dut)
    if not b.ring or b.p.outstanding == 1:
        return
    axi, mem = b.axi, b.mem
    await b.start(TX)
    mem.rd_err.append((b.slot(TX, 1), b.slot(TX, 1) + 4))
    axi.ar_stall_at = axi.n_ar + 1
    sent = []
    for _ in range(2):
        addr, data = b.tx_buffer(40)
        sent.append(data)
        await b.post(TX, addr, 40)
    await ClockCycles(dut.clk, 300)
    n0 = len(b.sink.packets)
    await b.cmd(TX, "STOP")
    axi.ar_stall_at = None
    await expect_fault(b, TX, "AXI_RD_DESC", 1, SLVERR)
    assert len(b.sink.packets) == n0
    mem.rd_err.clear()


@cocotb.test()
async def result_fault_after_ok(dut):
    """Ring tier: entry k's RESULT write completes OKAY and k+1's fails on
    the next clock; the fault names k+1 and DONE passes k only (with
    several bursts in flight both responses can be pending)."""
    b = await setup(dut)
    if not b.ring:
        return
    mem, axi = b.mem, b.axi
    await b.start(TX)
    await b.start(RX)
    for c in (TX, RX):
        await run_traffic(b, 2, 2, short=True)
        k = await b.done(c)
        mem.wr_err.append((b.slot(c, k + 1) + 12, b.slot(c, k + 1) + 16))
        axi.b_hold = True
        if c == TX:
            for n in (16, 24):
                addr, _ = b.tx_buffer(n)
                await b.post(TX, addr, n)
        else:
            for n in (16, 24):
                await b.post(RX, b.rx_buffer(64), 64)
                b.src.send(bytes(range(n)))
        await ClockCycles(dut.clk, 400)
        axi.slow, axi.b_hold = 0.0, False
        await b.wait_state(c, "FAULT")
        assert await b.done(c) == (k + 1) & 0xFFFF
        await expect_fault(b, c, "AXI_WR_RESULT", (k + 1) & 0xFFFF, SLVERR)
        mem.wr_err.clear()
        axi.slow = 0.3
        while not b.src.idle():
            await ClockCycles(dut.clk, 8)
        await b.start(c)                                # the other channel kept running


# ---------------------------------------------------------------------------
@cocotb.test()
async def nores(dut):
    b = await setup(dut)
    nores = cbit("IRQ_STATUS", "NORES")
    await b.start(RX)
    data = bytes(range(50))
    pk = b.src.send(data)
    await ClockCycles(dut.clk, 300)
    assert pk[2] == 0, "a packet without a submission was taken"
    assert await b.crd(RX, "IRQ_STATUS") == nores
    await b.cwr(RX, "IRQ_STATUS", nores)
    await ClockCycles(dut.clk, 100)
    assert await b.crd(RX, "IRQ_STATUS") == 0, "NORES raised twice in one episode"
    addr = b.rx_buffer(64)
    s = await b.post(RX, addr, 64)
    async def ok():
        return await b.done(RX) == 1
    await b.wait_for(ok, "RX after the submission")
    b.check_rx(addr, 64, data, None, await b.result(RX, s))
    b.cons[RX] = 1
    b.src.send(data)
    await ClockCycles(dut.clk, 300)
    assert await b.crd(RX, "IRQ_STATUS") == nores, "a new episode raises NORES"
    # leaving RUNNING ends the episode; the held packet is taken after ENABLE
    await b.cmd(RX, "STOP")
    await b.wait_state(RX, "QUIESCENT")
    await b.cwr(RX, "IRQ_STATUS", 0x1F)
    await b.cmd(RX, "ENABLE")
    await ClockCycles(dut.clk, 300)
    assert await b.crd(RX, "IRQ_STATUS") == nores
    addr = b.rx_buffer(64)
    s = await b.post(RX, addr, 64)
    await b.wait_for(lambda: _done_is(b, RX, 2), "RX second packet")
    b.check_rx(addr, 64, data, None, await b.result(RX, s))
    b.cons[RX] = 2

    if b.p.rx_drop:
        await b.cmd(RX, "STOP")
        await b.wait_state(RX, "QUIESCENT")
        await b.reset_chan(RX)
        await b.start(RX, cfg=1)
        assert await b.crd(RX, "CFG") == 1
        await b.cwr(RX, "IRQ_STATUS", 0x1F)
        for k in range(3):
            pk = b.src.send(bytes(range(30 + k)))
            while not b.src.idle():
                await ClockCycles(dut.clk, 8)
        assert await b.crd(RX, "DROP_NORES") == 3
        assert await b.crd(RX, "IRQ_STATUS") == nores
        assert await b.done(RX) == 0
        addr = b.rx_buffer(64)
        s = await b.post(RX, addr, 64)
        await ClockCycles(dut.clk, 50)
        b.src.send(data)
        await b.wait_for(lambda: _done_is(b, RX, 1), "RX after drops")
        b.check_rx(addr, 64, data, None, await b.result(RX, s))
    else:
        await b.cwr(RX, "CFG", 1)
        assert await b.crd(RX, "CFG") == 0 and await b.crd(RX, "DROP_NORES") == 0


async def _done_is(b, c, v):
    return await b.done(c) == v


# ---------------------------------------------------------------------------
@cocotb.test()
async def tlast_tuser(dut):
    b = await setup(dut)
    await b.start(TX)
    await b.start(RX)
    lens = [1, 2, 3, 4, 5, 7, 8, 9, 63, 64, 65, b.p.max_len - 1, b.p.max_len]
    if b.p.tx_user:
        # flagged and clean back to back, both orders, every length class
        n0 = len(b.sink.packets)
        exp = []
        for i, n in enumerate(lens * 2):
            bad = (i % 3) != 1
            while b.room(TX) == 0:
                d = await b.done(TX)
                while b.cons[TX] != d:
                    b.cons[TX] = (b.cons[TX] + 1) & 0xFFFF
                await ClockCycles(dut.clk, 4)
            addr, data = b.tx_buffer(n)
            seq = await b.post(TX, addr, n | (TLAST_TUSER if bad else 0))
            if not b.ring:
                assert await b.crd(TX, "LEN") == n | (TLAST_TUSER if bad else 0), "LEN readback"
            exp.append((data, bad))
            if not b.ring:
                await b.wait_for(lambda s=seq: _done_is(b, TX, (s + 1) & 0xFFFF), "direct TX")
                assert await b.result(TX, seq) == Result(n).word()
                b.cons[TX] = (seq + 1) & 0xFFFF
        await b.wait_for(lambda: _done_is(b, TX, b.prod[TX]), "TX drain")
        if b.ring:                                      # the latest occupant of each slot
            for k in range(max(0, len(exp) - b.p.entries), len(exp)):
                assert await b.result(TX, k) == Result(len(exp[k][0])).word(), "TX RESULT with TLAST_TUSER"
        b.cons[TX] = b.prod[TX]
        assert b.sink.packets[n0:] == [d for d, _ in exp]
        assert b.sink.users[n0:] == [u for _, u in exp]
        if not b.ring:                                  # an accepted RESET clears LEN.TLAST_TUSER too
            addr, _ = b.tx_buffer(8)
            s = await b.post(TX, addr, 8 | TLAST_TUSER)
            await b.wait_for(lambda s=s: _done_is(b, TX, (s + 1) & 0xFFFF), "direct TX")
            assert await b.crd(TX, "LEN") == 8 | TLAST_TUSER, "LEN readback"
            await b.cmd(TX, "STOP")
            await b.wait_state(TX, "QUIESCENT")
            await b.reset_chan(TX)
            assert await b.crd(TX, "LEN") == 0, "LEN after RESET"
            await b.start(TX)
        # RX: TLAST_TUSER is not built there
        s = await b.post(RX, b.rx_buffer(64), 64 | TLAST_TUSER)
        await expect_fault(b, RX, "DESC_MALFORMED", s)
        await b.start(RX)
    else:
        n0 = len(b.sink.packets)
        s = await b.post(TX, TX_PAY, 16 | TLAST_TUSER)
        if not b.ring:
            assert not await b.crd(TX, "LEN") & TLAST_TUSER, "TLAST_TUSER read back where it is not built"
        await expect_fault(b, TX, "DESC_MALFORMED", s)
        assert len(b.sink.packets) == n0
        await b.start(TX)
    assert not any(b.sink.users) or b.p.tx_user
    await run_traffic(b, 6, 6, short=True)


# ---------------------------------------------------------------------------
@cocotb.test()
async def commands(dut):
    b = await setup(dut)
    cmd_err = cbit("IRQ_STATUS", "CMD_ERR")

    async def err_and_clear(c):
        st = await b.crd(c, "IRQ_STATUS")
        await b.cwr(c, "IRQ_STATUS", 0x1F)
        return bool(st & cmd_err)

    # a byte write at an unaligned offset lands in its lane of the word
    coal = b.ca(TX, "IRQ_COAL")
    r = await b.lite.write(coal + 1, bytes([0x37]))
    assert r.resp == 0
    assert await b.crd(TX, "IRQ_COAL") == 0x3701
    r = await b.lite.read(coal + 1, 1)
    assert r.data == bytes([0x37])
    await b.cwr(TX, "IRQ_COAL", 1)

    for c in (TX, RX):
        for bad in ("STOP", "ENABLE", "RESET"):
            await b.cmd(c, bad)
            assert await err_and_clear(c), bad
            assert cfield("STATUS", "CMD_ERR", await b.crd(c, "STATUS")) == 0
        await b.cwr(c, "CMD", 7)
        assert await err_and_clear(c)
        await b.cwr(c, "PROD" if b.ring else "LEN", 4)
        assert await err_and_clear(c)
        await b.cmd(c, "NOP")
        assert not await err_and_clear(c)
        # a partial command write is ignored
        await b.cwr(c, "CMD", QCMD["CONFIGURE"], strb=0x1)
        assert not await err_and_clear(c) and await b.state(c) == QST["DISABLED"]
        if b.ring:
            await b.cwr(c, "RING_BASE", RING_BASE[c] + 64)
            await b.cmd(c, "CONFIGURE")
            assert await err_and_clear(c) and await b.state(c) == QST["DISABLED"]
        await b.start(c)
        if b.ring:
            await b.cwr(c, "RING_BASE", 0x1234)       # RWS: ignored outside DISABLED
            assert await b.crd(c, "RING_BASE") == RING_BASE[c]
        await b.cmd(c, "RESET")
        assert await err_and_clear(c)
        await b.cmd(c, "STOP")
        await b.wait_state(c, "QUIESCENT")
        await b.cmd(c, "STOP")
        assert await err_and_clear(c)
        await b.cmd(c, "ENABLE")
        await b.cmd(c, "STOP")
        await b.wait_state(c, "QUIESCENT")
        await b.reset_chan(c)
    assert await b.rd(mreg("GLOBAL_STATUS")) == LITE.mreg("GLOBAL_STATUS").field("ALL_DISABLED").mask

    if not b.ring:
        # LEN while BUSY: CMD_ERR, the transfer and result untouched
        await b.start(TX)
        await b.cmd(TX, "STOP")
        await b.wait_state(TX, "QUIESCENT")
        addr, data = b.tx_buffer(12)
        await b.post(TX, addr, 12)
        assert cfield("STATUS", "BUSY", await b.crd(TX, "STATUS"))
        await b.cwr(TX, "LEN", 5)
        assert await err_and_clear(TX)
        await b.cwr(TX, "ADDR", 0)                     # staging only
        await b.cmd(TX, "ENABLE")
        await b.wait_for(lambda: _done_is(b, TX, 1), "direct TX")
        assert b.sink.packets[-1] == data
        assert await b.crd(TX, "RESULT_BYTES") == 12


@cocotb.test()
async def addr_hi(dut):
    """ADDR_HI: RWS (DISABLED only, byte strobes), only the bits built,
    cleared by an accepted RESET; not built at ADDR_BITS = 32."""
    b = await setup(dut)
    mask = b.p.addr_hi_mask
    for c in (TX, RX):
        await b.cwr(c, "ADDR_HI", 0xFFFF_FFFF)
        assert await b.crd(c, "ADDR_HI") == mask
        await b.cwr(c, "ADDR_HI", 0, strb=0x1)              # one byte lane
        assert await b.crd(c, "ADDR_HI") == mask & 0xFFFF_FF00
        await b.cwr(c, "ADDR_HI", 0)
        await b.start(c)
        assert await b.crd(c, "ADDR_HI") == b.window[c]
        await b.cwr(c, "ADDR_HI", ~b.window[c] & M32)       # ignored outside DISABLED
        assert await b.crd(c, "ADDR_HI") == b.window[c]
    await run_traffic(b, 6, 6, short=True)                  # still in the windows set at start
    for c in (TX, RX):
        await b.cmd(c, "STOP")
        await b.wait_state(c, "QUIESCENT")
        await b.reset_chan(c)
        assert await b.crd(c, "ADDR_HI") == 0
    # BOUNDS is the 32-bit space, with ADDR_HI the channel's 4 GiB window: a
    # buffer crossing its top faults before any access (none leaves the window)
    for c, n in ((TX, 32), (RX, 64)):
        await b.start(c)
        await b.post(c, 0xFFFF_FFF0, n)
        await expect_fault(b, c, "BOUNDS", 0)
