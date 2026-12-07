# axidmaZero - cocotb tests for rtl/axidmaz_rd_mover.v against the mover model
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""The read mover against model/axidmazero_model/mover.py (docs/movers.md).

The same commands run through the RTL and through ReadMover; the AR
sequence, the output beats of every port and the results must agree. The
AXI slave stalls AR and R at random and returns errors for whole bursts
(see ERRORS below); the sink and the result consumer stall at random.

Errors are injected per burst: a burst that touches an error range
returns that response on every beat. The model marks every byte of a
failed burst; the RTL marks each beat whose RRESP failed. With whole-burst
errors both readings agree (the per-beat case is an open contract
question, docs/movers.md section 4).
"""

import os
import random
import sys
from collections import deque
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "model"))
from axidmazero_model.mover import (MoverBuild, ReadMover, Window, check_beats, check_results,  # noqa: E402
                                    load_mover, plan_read)

SPEC = load_mover()
MOVE = SPEC.op("MOVE")
STREAM, CONTROL = SPEC.enums["port"]["STREAM"], SPEC.enums["port"]["CONTROL"]
PAYLOAD, QUEUE = SPEC.enums["class"]["PAYLOAD"], SPEC.enums["class"]["QUEUE"]
RESP = SPEC.enums["resp"]
HEARTBEAT_NS = 20_000
MEM_BYTES = 1 << 17                  # test memory at the top of the address space


def seed():
    return int(os.environ.get("AXDZ_SEED", "1"))


class TopMem:
    """Bytes at [base, base + size): sliceable by absolute address, for the model."""

    def __init__(self, base, size, rng):
        self.base = base
        self.data = bytearray(rng.randbytes(size))

    def __getitem__(self, s):
        return self.data[s.start - self.base:s.stop - self.base]

    def byte(self, a):
        return self.data[a - self.base]


class Params:
    def __init__(self, dut):
        self.L = int(dut.DW_LOG2.value)
        self.dwb = 1 << self.L
        self.addr_bits = int(dut.ADDR_BITS.value)
        self.max_burst = int(dut.MAX_BURST.value)
        self.num_windows = int(dut.NUM_WINDOWS.value)
        self.max_len = (1 << int(dut.LEN_BITS.value)) - 1      # the build's command bound
        self.dre = bool(int(dut.DRE.value))
        self.build = MoverBuild(dw_bytes=self.dwb, max_burst=self.max_burst, addr_bits=self.addr_bits, dre=self.dre)


async def heartbeat(dut):
    while True:
        await Timer(HEARTBEAT_NS, unit="ns")
        dut._log.info("heartbeat: sim alive")


class Slave:
    """AXI4 read slave: random ARREADY, latency and R gaps; burst errors on
    every transfer, or with last_only on the last transfer of the burst.
    A burst's data is due a latency after its AR handshake, as in a pipelined
    memory: bursts in flight overlap their latencies."""

    def __init__(self, dut, p, mem, errors, rng, ar_ready=0.7, r_gap=0.2, latency=(1, 12), last_only=False):
        self.dut, self.p, self.mem, self.errors, self.rng = dut, p, mem, errors, rng
        self.last_only = last_only
        self.ar_ready, self.r_gap, self.latency = ar_ready, r_gap, latency
        self.ars = []
        self.pending = deque()
        self.rready_low = 0
        self.cycle = 0
        dut.m_axi_arready.value = 0
        dut.m_axi_rvalid.value = 0
        cocotb.start_soon(self.ar_loop())
        cocotb.start_soon(self.r_loop())

    def ar_fields(self):
        d = self.dut
        return (int(d.m_axi_araddr.value), int(d.m_axi_arlen.value), int(d.m_axi_arsize.value),
                int(d.m_axi_arburst.value), int(d.m_axi_arcache.value), int(d.m_axi_arprot.value),
                int(d.m_axi_arqos.value), int(d.m_axi_arlock.value))

    async def ar_loop(self):
        d, held = self.dut, None
        while True:
            await RisingEdge(d.clk)
            self.cycle += 1
            if int(d.m_axi_arvalid.value):
                f = self.ar_fields()
                assert held is None or held == f, f"AR changed while waiting: {held} -> {f}"
                if int(d.m_axi_arready.value):
                    self.ars.append(f)
                    self.pending.append((f, self.cycle + self.rng.randint(*self.latency)))
                    held = None
                else:
                    held = f
            else:
                assert held is None, "ARVALID dropped before ARREADY"
            d.m_axi_arready.value = int(self.rng.random() < self.ar_ready)

    def resp_of(self, lo, hi):
        for a in range(lo, hi):
            if a in self.errors:
                return RESP[self.errors[a]]
        return RESP["OKAY"]

    async def r_loop(self):
        d, p = self.dut, self.p
        while True:
            if not self.pending:
                d.m_axi_rvalid.value = 0
                await RisingEdge(d.clk)
                continue
            (addr, alen, asize, *_), due = self.pending.popleft()
            d.m_axi_rvalid.value = 0
            while self.cycle < due:
                await RisingEdge(d.clk)
            size, n = 1 << asize, alen + 1
            resp = self.resp_of(addr, addr + n * size)        # whole burst
            for i in range(n):
                while self.rng.random() < self.r_gap:
                    d.m_axi_rvalid.value = 0
                    await RisingEdge(d.clk)
                a = addr + i * size
                word = bytearray(self.rng.randbytes(p.dwb))  # unused lanes are noise
                lane = a % p.dwb
                for k in range(size):
                    word[lane + k] = self.mem.byte(a + k)
                d.m_axi_rdata.value = int.from_bytes(word, "little")
                d.m_axi_rresp.value = RESP["OKAY"] if self.last_only and i < n - 1 else resp
                d.m_axi_rlast.value = int(i == n - 1)
                d.m_axi_rvalid.value = 1
                while True:
                    await RisingEdge(d.clk)
                    if int(d.m_axi_rready.value):
                        break
                    self.rready_low += 1
            d.m_axi_rvalid.value = 0


class Sink:
    """Output beats per (PORT, QUEUE) and results, with random backpressure."""

    def __init__(self, dut, p, rng, out_ready=0.8, res_ready=0.8, stall=0.0, fences=()):
        self.dut, self.p, self.rng = dut, p, rng
        self.out_ready, self.res_ready, self.stall = out_ready, res_ready, stall
        self.beats, self.results = {}, []
        self.fences, self.accepted_bytes = fences, {}
        dut.out_ready.value = 0
        dut.res_ready.value = 0
        cocotb.start_soon(self.loop())

    async def loop(self):
        d, stalled = self.dut, 0
        while True:
            await RisingEdge(d.clk)
            if int(d.res_valid.value):
                if self.fences:
                    key, last_byte = self.fences[len(self.results)]
                    assert self.accepted_bytes.get(key, 0) >= last_byte, (
                        f"result {len(self.results)} became valid before its last byte was accepted"
                    )
                if int(d.res_ready.value):
                    self.results.append(SPEC.result.unpack(int(d.res_data.value)))
            if int(d.out_valid.value) and int(d.out_ready.value):
                side = int(d.out_beat.value)
                n = side & 0x7F
                data = int(d.out_data.value[8 * n - 1:0]).to_bytes(n, "little")
                key = (int(d.out_port.value), int(d.out_queue.value))
                self.beats.setdefault(key, []).append(
                    (data, bool(side >> 7 & 1), bool(side >> 8 & 1), side >> 16 & 0xFFFFFF))
                self.accepted_bytes[key] = self.accepted_bytes.get(key, 0) + n
            if stalled:
                stalled -= 1
                d.out_ready.value = 0
            elif self.stall and self.rng.random() < self.stall:
                stalled = self.rng.randint(20, 200)          # a long sink stall
                d.out_ready.value = 0
            else:
                d.out_ready.value = int(self.rng.random() < self.out_ready)
            d.res_ready.value = int(self.rng.random() < self.res_ready)


async def reset(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    cocotb.start_soon(heartbeat(dut))
    for name in ("cmd_valid", "cmd_data", "res_ready", "out_ready", "win_en", "win_base", "win_limit",
                 "win_read", "win_queue", "win_payload", "m_axi_arready", "m_axi_rdata", "m_axi_rresp",
                 "m_axi_rlast", "m_axi_rvalid"):
        getattr(dut, name).value = 0                # every input defined before the first edge
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


def set_windows(dut, p, windows):
    nw = max(p.num_windows, 1)
    en = base = limit = rd = q = pl = 0
    for i, w in enumerate(windows[:nw]):
        en |= 1 << i
        base |= w.base << 64 * i
        limit |= w.limit << 64 * i
        rd |= int(w.read) << i
        q |= int(w.queue) << i
        pl |= int(w.payload) << i
    dut.win_en.value, dut.win_base.value, dut.win_limit.value = en, base, limit
    dut.win_read.value, dut.win_queue.value, dut.win_payload.value = rd, q, pl


async def send(dut, cmd):
    dut.cmd_data.value = SPEC.cmd.pack({f.name: 0 for f in SPEC.cmd.fields} | cmd)
    dut.cmd_valid.value = 1
    for _ in range(200_000):
        await RisingEdge(dut.clk)
        if int(dut.cmd_ready.value):
            break
    else:
        raise AssertionError(f"no command credit for {cmd}")
    dut.cmd_valid.value = 0


def random_cmds(p, base, rng, count):
    """Commands inside [base, base + MEM_BYTES), JOIN chains included."""
    cmds, dwb = [], p.dwb
    while len(cmds) < count:
        port = rng.choice((STREAM, CONTROL))
        queue = rng.randrange(4)
        chain = rng.choice((1, 1, 1, 2, 3))
        for k in range(chain):
            join = k < chain - 1
            r = rng.random()
            if r < 0.3:
                n = rng.randint(1, 3 * dwb)                     # tiny, narrow tails
            elif r < 0.8:
                n = rng.randint(1, 600)
            else:
                n = rng.randint(4000, 9000)                     # several bursts, 4 KiB crossings
            n = min(n, rng.randint(p.max_len // 2, p.max_len))
            if join and not p.dre:
                n = max(dwb, n - n % dwb)
            hi = base + MEM_BYTES - n
            mask = -1 if p.dre else ~(dwb - 1)
            addr = rng.randrange(base, hi + 1) & mask
            if rng.random() < 0.15:
                addr = (addr | 0xFFF) + 1 - dwb * rng.randint(0, 3)   # near a 4 KiB boundary
                addr = min(max(addr, base), hi) & mask
            if rng.random() < 0.05:
                addr = (base + MEM_BYTES - n) & mask               # ends near the top of the space
            cmds.append(dict(OP=MOVE, PORT=port, CLASS=rng.choice((PAYLOAD, QUEUE)), QUEUE=queue,
                             GEN=rng.randrange(16), TAG=rng.randrange(1 << 24), ADDR=addr, LEN=n,
                             OVERFETCH=int(rng.random() < 0.3), JOIN=int(join),
                             CACHE=rng.randrange(16), PROT=rng.randrange(8), QOS=rng.randrange(16)))
    return cmds


async def run_case(dut, rng, count=0, windows=(), errors=None, sink_stall=0.0, slave_kw=None, commands=None):
    """Compare commands with the model. With errors on the
    last transfer only (slave_kw last_only), the beats of a failing burst
    before that transfer may come without ERR (per-transfer marking, an open
    decision): ERR is then checked only as a subset of the model's."""
    p = Params(dut)
    base = (1 << p.addr_bits) - MEM_BYTES
    mem = TopMem(base, MEM_BYTES, rng)
    errors = errors or {}
    set_windows(dut, p, list(windows))
    slave = Slave(dut, p, mem, errors, rng, **(slave_kw or {}))
    model = ReadMover(mem, p.build, windows=list(windows), errors=errors)
    cmds = random_cmds(p, base, rng, count) if commands is None else commands
    fences, next_byte = [], {}
    for c in cmds:
        key = (c["PORT"], c["QUEUE"])
        next_byte[key] = next_byte.get(key, 0) + c["LEN"]
        fences.append((key, next_byte[key]))
    sink = Sink(dut, p, rng, stall=sink_stall, fences=fences)
    want = []
    for c in cmds:
        want += model.run(c)
        await send(dut, c)
    for _ in range(200_000):
        await RisingEdge(dut.clk)
        if len(sink.results) == len(cmds) and int(dut.idle.value):
            break
    assert len(sink.results) == len(cmds), f"{len(sink.results)} of {len(cmds)} results"

    errs = check_results(cmds, sink.results, "read")
    assert not errs, errs[:5]
    for i, (got, exp) in enumerate(zip(sink.results, want)):
        assert got == exp, f"result {i}: {got} != model {exp} (command {cmds[i]})"
    exp_ars = [(x.addr, x.beats - 1, x.size.bit_length() - 1) for x in model.xfers]
    got_ars = [a[:3] for a in slave.ars]
    assert got_ars == exp_ars, f"AR sequence differs at {next(i for i, (g, e) in enumerate(zip(got_ars, exp_ars + [None] * len(got_ars))) if g != e)}"
    last_only = (slave_kw or {}).get("last_only", False)
    must_err = set()            # (command, address) of the bytes of a failed last transfer
    i = 0
    for ci, (c, r) in enumerate(zip(cmds, want)):
        if r["WINDOW"]:
            continue
        plan = plan_read(c["ADDR"], c["LEN"], p.build, bool(c["OVERFETCH"]) and _ovf_ok(c, p, windows))
        for a in slave.ars[i:i + len(plan)]:            # AR attributes follow the command
            assert a[3:] == (1, c["CACHE"], c["PROT"], c["QOS"], 0), (a, c)
        for x in plan:
            if slave.resp_of(x.addr, x.end) != RESP["OKAY"]:
                lo = x.addr + (x.beats - 1) * x.size
                must_err |= {(ci, a) for a in range(lo, lo + x.size)}
        i += len(plan)
    streams = {}                # per port: (command, address) of every byte, in order
    for ci, c in enumerate(cmds):
        streams.setdefault((c["PORT"], c["QUEUE"]), []).extend(
            (ci, a) for a in range(c["ADDR"], c["ADDR"] + c["LEN"]))
    for key, exp in model.ports.items():
        got = sink.beats.get(key, [])
        assert len(got) == len(exp), f"port {key}: {len(got)} beats, model {len(exp)}"
        pos = 0
        for j, (g, e) in enumerate(zip(got, exp)):
            gd, gend, gerr, gtag = g
            ferr = e.err if not last_only else gerr
            assert (len(gd), gend, gerr, gtag) == (len(e.data), e.end, ferr, e.tag), \
                f"port {key} beat {j}: {(len(gd), gend, gerr, gtag)} != model {(len(e.data), e.end, e.err, e.tag)}"
            assert not gerr or e.err, f"port {key} beat {j}: ERR outside a failing burst"
            if last_only and any(b in must_err for b in streams[key][pos:pos + len(gd)]):
                assert gerr, f"port {key} beat {j}: no ERR on bytes of the failed transfer"
            pos += len(gd)
            if not e.err:
                assert gd == e.data, f"port {key} beat {j}: data differs"
        assert not check_beats([b for b in exp], p.dwb)
    assert slave.rready_low == 0, f"RREADY low for {slave.rready_low} beats: it must not wait for the output"
    dut._log.info(f"{len(cmds)} commands, {len(slave.ars)} bursts, "
                  f"{sum(len(v) for v in sink.beats.values())} beats match the model")


def _ovf_ok(c, p, windows):
    if not windows:
        return True
    from axidmazero_model.mover import window_ok
    dw = p.dwb
    lo = c["ADDR"] - c["ADDR"] % dw
    hi = -(-(c["ADDR"] + c["LEN"]) // dw) * dw
    return window_ok(list(windows), lo, hi - lo, False, c["CLASS"] == QUEUE)


@cocotb.test()
async def random_commands(dut):
    """Random commands, stalls everywhere, no errors."""
    await reset(dut)
    await run_case(dut, random.Random(seed()), 120)


@cocotb.test()
async def queue_reads_512(dut):
    """Exact upper-half reads, including fault offsets relative to ADDR."""
    p = Params(dut)
    if p.dwb != 64:
        return
    await reset(dut)
    base = (1 << p.addr_bits) - MEM_BYTES
    cases = [(0xFC0, 32), (0xFE0, 32), (0x1000, 96), (0x10A0, 23), (0x10E0, 32)]
    cmds = [dict(OP=MOVE, PORT=CONTROL, CLASS=QUEUE, QUEUE=0, TAG=i, ADDR=base + off,
                 LEN=n, CACHE=0, PROT=0, QOS=0, OVERFETCH=0)
            for i, (off, n) in enumerate(cases)]
    # An error outside a narrow AR is invisible. A failing piece that
    # starts 20 bytes into an upper half reports ERR_OFFSET = 20.
    errors = {base + 0x10C0: "SLVERR", base + 0x10A0 + 20: "DECERR", base + 0x10E0: "SLVERR"}
    await run_case(dut, random.Random(seed()), commands=cmds, errors=errors, sink_stall=0.1)


@cocotb.test()
async def queue_reads_cross_words_512(dut):
    """Upper-half starts cross pages and pack narrow tails into dense beats."""
    p = Params(dut)
    if p.dwb != 64:
        return
    await reset(dut)
    base = (1 << p.addr_bits) - MEM_BYTES
    lengths = (31, 32, 33, 63, 64, 65, 95, 96, 97, 163)
    commands = [
        dict(OP=MOVE, PORT=CONTROL, CLASS=QUEUE, QUEUE=0, TAG=4*i + 2*page + ovf,
             ADDR=base + 0xFE0 + 0x4000 * page, LEN=n, OVERFETCH=ovf)
        for i, n in enumerate(lengths) for page in range(2) for ovf in range(2)
    ]
    commands += [
        dict(OP=MOVE, PORT=CONTROL, CLASS=QUEUE, QUEUE=1, TAG=40, ADDR=base + 0x1FE0,
             LEN=64, JOIN=1, OVERFETCH=0),
        dict(OP=MOVE, PORT=CONTROL, CLASS=QUEUE, QUEUE=1, TAG=41, ADDR=base + 0x20E0,
             LEN=127, OVERFETCH=0),
    ]
    for cmd in commands:
        cmd.update(CACHE=0, PROT=0, QOS=0)
    errors = {base + 0x1000: "SLVERR", base + 0x2120: "DECERR"}
    await run_case(dut, random.Random(seed()), commands=commands, errors=errors, sink_stall=0.35)


@cocotb.test()
async def queue_read_result_waits_for_tail_512(dut):
    p = Params(dut)
    if p.dwb != 64:
        return
    await reset(dut)
    rng = random.Random(seed())
    base = (1 << p.addr_bits) - MEM_BYTES
    Slave(dut, p, TopMem(base, MEM_BYTES, rng), {}, rng)
    dut.out_ready.value = 1
    dut.res_ready.value = 1
    await send(dut, dict(OP=MOVE, PORT=CONTROL, CLASS=QUEUE, ADDR=base + 0xFE0, LEN=95))
    for _ in range(500):
        await RisingEdge(dut.clk)
        if int(dut.out_valid.value):
            assert int(dut.out_beat.value) & 0x7F == 64
            break
    else:
        raise AssertionError("no first dense beat")
    await FallingEdge(dut.clk)
    dut.out_ready.value = 0
    for _ in range(80):
        await RisingEdge(dut.clk)
        assert not int(dut.res_valid.value), "result before the held tail"
    assert int(dut.out_valid.value)
    assert int(dut.out_beat.value) & 0x7F == 31
    await FallingEdge(dut.clk)
    dut.out_ready.value = 1
    for _ in range(25):
        await RisingEdge(dut.clk)
        if int(dut.res_valid.value):
            return
    raise AssertionError("result missing after tail handshake")


@cocotb.test()
async def dre_offsets_and_interleaved_chains(dut):
    p = Params(dut)
    if not p.dre:
        return
    await reset(dut)
    base = (1 << p.addr_bits) - MEM_BYTES
    rng = random.Random(seed() + 11)
    page = base + 0x4000
    cmds = []

    def move(addr, n, join=0, port=STREAM, queue=0, overfetch=0):
        cmds.append(dict(OP=MOVE, PORT=port, CLASS=PAYLOAD, QUEUE=queue, ADDR=addr, LEN=n,
                         TAG=len(cmds) + 1, JOIN=join, OVERFETCH=overfetch, CACHE=0, PROT=0, QOS=0))

    for lane in range(p.dwb):
        for overfetch in (0, 1):
            move(page - p.dwb + lane, 2 * p.dwb + 1, overfetch=overfetch)

    # Independent residuals on STREAM/0 and CONTROL/0, then a fragment
    # outside the optional window. The unrelated result must also wait
    # for the older JOIN.
    move(base + 0x1201, 1, join=1)
    move(base + 0x1333, 1, join=1, port=CONTROL)
    move(base + 0x1444, 2, queue=15)
    move(base + 0x2333, p.dwb + 1, port=CONTROL)
    move(base + 0x0013, 2, join=1)
    move(base + 0x1283, 2 * p.dwb, overfetch=1)
    # The longest run of one-byte JOINs that can delay its first result.
    # Continue for more than one TID wrap, then close the packet.
    for i in range(270):
        move(base + 0x3100 + i, 1, join=int(i != 269), queue=8, overfetch=i % 2)

    windows = [Window(base + 0x1201, base + MEM_BYTES - 1)] if p.num_windows else []
    await run_case(dut, rng, commands=cmds, sink_stall=0.015, windows=windows,
                   errors={base + 0x1333: "SLVERR", page + 1: "DECERR"})


@cocotb.test()
async def burst_errors(dut):
    """SLVERR/DECERR on whole bursts: ERR beats, first RESP and ERR_OFFSET."""
    await reset(dut)
    rng = random.Random(seed() + 1)
    p = Params(dut)
    base = (1 << p.addr_bits) - MEM_BYTES
    errors = {}
    for _ in range(12):
        lo = base + rng.randrange(0, MEM_BYTES - 512)
        for a in range(lo, lo + rng.randint(1, 300)):
            errors[a] = rng.choice(("SLVERR", "DECERR"))
    await run_case(dut, rng, 120, errors=errors)


@cocotb.test()
async def last_transfer_errors(dut):
    """The error on the last transfer of a burst: ERR_OFFSET is still the
    burst's first byte, RESP the first error."""
    await reset(dut)
    rng = random.Random(seed() + 5)
    p = Params(dut)
    base = (1 << p.addr_bits) - MEM_BYTES
    errors = {}
    for _ in range(12):
        lo = base + rng.randrange(0, MEM_BYTES - 512)
        for a in range(lo, lo + rng.randint(1, 300)):
            errors[a] = rng.choice(("SLVERR", "DECERR"))
    await run_case(dut, rng, 120, errors=errors, slave_kw=dict(last_only=True))


@cocotb.test()
async def sink_stalls_hold_ar_not_r(dut):
    """Long output stalls: ARs wait for buffer space, RREADY never drops."""
    await reset(dut)
    await run_case(dut, random.Random(seed() + 2), 60, sink_stall=0.02,
                   slave_kw=dict(ar_ready=1.0, r_gap=0.0, latency=(1, 3)))


@cocotb.test()
async def address_windows(dut):
    """Window violations: no AR, LEN bytes all ERR, WINDOW set; OVERFETCH falls back."""
    p = Params(dut)
    if p.num_windows < 2:
        return
    await reset(dut)
    rng = random.Random(seed() + 3)
    base = (1 << p.addr_bits) - MEM_BYTES
    if p.dwb == 64:
        addr = base + 0xFE0
        window = Window(addr, addr + 95, read=True, write=False, queue=True, payload=False)
        cmd = dict(OP=MOVE, PORT=CONTROL, CLASS=QUEUE, QUEUE=0, TAG=1, ADDR=addr,
                   LEN=96, OVERFETCH=1, CACHE=0, PROT=0, QOS=0)
        await run_case(dut, rng, windows=(window,), commands=[cmd, cmd | dict(LEN=97, TAG=2)])
        return
    half = base + MEM_BYTES // 2
    windows = [Window(base + 0x1003, half - 1, read=True, write=False, queue=True, payload=True),
               Window(half, base + MEM_BYTES - 0x805, read=True, write=True, queue=False, payload=True)]
    await run_case(dut, rng, 120, windows=windows)


@cocotb.test()
async def full_bandwidth(dut):
    """Ideal slave and sink: one beat per clock across bursts and commands."""
    await reset(dut)
    p = Params(dut)
    rng = random.Random(seed() + 4)
    base = (1 << p.addr_bits) - MEM_BYTES
    mem = TopMem(base, MEM_BYTES, rng)
    set_windows(dut, p, [])
    slave = Slave(dut, p, mem, {}, rng, ar_ready=1.0, r_gap=0.0, latency=(4, 4))
    sink = Sink(dut, p, rng, out_ready=1.0, res_ready=1.0)
    n_cmds, words = 24, max(2, 256 // p.dwb)          # 256-byte commands, aligned
    cmds = [dict(OP=MOVE, PORT=STREAM, QUEUE=0, ADDR=base + i * words * p.dwb, LEN=words * p.dwb,
                 TAG=i) for i in range(n_cmds)]
    dut.cmd_data.value = SPEC.cmd.pack({f.name: 0 for f in SPEC.cmd.fields} | cmds[0])
    first = last = None
    beats = 0
    task = cocotb.start_soon(_feed(dut, cmds))
    for cyc in range(20_000):
        await RisingEdge(dut.clk)
        if int(dut.out_valid.value) and int(dut.out_ready.value):
            beats += 1
            first = cyc if first is None else first
            last = cyc
        if beats == n_cmds * words:
            break
    await task
    span = last - first + 1
    dut._log.info(f"{beats} beats in {span} clocks ({beats / span:.3f} beats/clock)")
    # with two bursts in flight, and buffer credits for both (AR waits for
    # credits, so R never stalls), the slave latency is hidden: one beat per
    # clock, apart from a small fixed slack at the start
    two = 2 * int(dut.MAX_BURST.value)
    if int(dut.RD_OUTSTANDING.value) >= 2 and (1 << int(dut.BUF_LOG2.value)) >= two:
        assert span <= beats + 8, f"{beats} beats took {span} clocks"


async def _feed(dut, cmds):
    for c in cmds:
        await send(dut, c)
