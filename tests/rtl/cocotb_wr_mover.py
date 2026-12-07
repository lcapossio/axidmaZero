# axidmaZero - cocotb tests for rtl/axidmaz_wr_mover.v against the mover model
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""The write mover against model/axidmazero_model/mover.py (docs/movers.md).

The same commands and source beats run through the RTL and through
WriteMover; the AW sequence, the W beats and strobes, the memory, the
results and the drop reports must agree. The source port here plays the
stream adapter's part (section 11): it drops the rest of a segment after
a TRUNC end, resynchronises after a flush and sends the drop reports. The
AXI slave stalls AW, W and B at random and returns errors per burst.
"""

import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "model"))
from axidmazero_model.mover import (Beat, MoverBuild, Window, WriteMover, check_results,  # noqa: E402
                                    load_mover, plan_write, write_strobes)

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
    """Bytes at [base, base + size), sliceable by absolute address."""

    def __init__(self, base, data):
        self.base = base
        self.data = bytearray(data)

    def __getitem__(self, s):
        return self.data[s.start - self.base:s.stop - self.base]

    def __setitem__(self, s, v):
        assert len(v) == s.stop - s.start
        self.data[s.start - self.base:s.stop - self.base] = v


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
        self.base = (1 << self.addr_bits) - MEM_BYTES


async def heartbeat(dut):
    while True:
        await Timer(HEARTBEAT_NS, unit="ns")
        dut._log.info("heartbeat: sim alive")


def resp_of(errors, lo, hi):
    for a in range(lo, hi):
        if a in errors:
            return errors[a]
    return "OKAY"


class Slave:
    """AXI4 write slave: random AWREADY / WREADY, B latency and BVALID
    gaps; a burst's B comes once its AW and all its W beats are in. Writes
    memory with WSTRB whatever the response, as the model does."""

    def __init__(self, dut, p, mem, errors, rng, aw_ready=0.7, w_ready=0.8, latency=(1, 10)):
        self.dut, self.p, self.mem, self.errors, self.rng = dut, p, mem, errors, rng
        self.aw_ready, self.w_ready, self.latency = aw_ready, w_ready, latency
        self.aws, self.ws = [], []       # AW fields; W (strobe, last, enabled bytes)
        self.w_gaps = 0                  # clocks with WVALID low inside a burst
        self.cycle = 0
        dut.m_axi_awready.value = 0
        dut.m_axi_wready.value = 0
        dut.m_axi_bvalid.value = 0
        self.bq = []
        cocotb.start_soon(self.loop())
        cocotb.start_soon(self.b_loop())

    async def loop(self):
        d, p = self.dut, self.p
        held_aw, held_w, nw, in_burst, done = None, None, 0, False, 0   # done: bursts with every W beat in
        while True:
            await RisingEdge(d.clk)
            self.cycle += 1
            if int(d.m_axi_awvalid.value):
                f = (int(d.m_axi_awaddr.value), int(d.m_axi_awlen.value), int(d.m_axi_awsize.value),
                     int(d.m_axi_awburst.value), int(d.m_axi_awcache.value), int(d.m_axi_awprot.value),
                     int(d.m_axi_awqos.value), int(d.m_axi_awlock.value))
                assert held_aw is None or held_aw == f, f"AW changed while waiting: {held_aw} -> {f}"
                held_aw = None if int(d.m_axi_awready.value) else f
                if int(d.m_axi_awready.value):
                    self.aws.append(f)
            else:
                assert held_aw is None, "AWVALID dropped before AWREADY"
            wv = int(d.m_axi_wvalid.value)
            if in_burst and not wv:     # inside a burst W never waits for the source
                self.w_gaps += 1
            if wv:
                wf = (str(d.m_axi_wdata.value), int(d.m_axi_wstrb.value), int(d.m_axi_wlast.value))
                assert held_w is None or held_w == wf, "W changed while waiting for WREADY"
                held_w = None if int(d.m_axi_wready.value) else wf
            else:
                assert held_w is None, "WVALID dropped before WREADY"
            if wv and int(d.m_axi_wready.value):
                assert done < len(self.aws), "W beat before its AW"
                addr, alen = self.aws[done][0], self.aws[done][1]
                bits, strb, last = wf
                # Unstrobed lanes can contain X without affecting the transfer.
                data = bytes(int(bits[8 * (p.dwb - k - 1):8 * (p.dwb - k)], 2)
                             if strb >> k & 1 else 0 for k in range(p.dwb))
                self.ws.append((strb, last, bytes(data[k] for k in range(p.dwb) if strb >> k & 1)))
                a = addr + nw * p.dwb
                for k in range(p.dwb):
                    if strb >> k & 1:
                        self.mem.data[a + k - self.mem.base] = data[k]
                nw += 1
                assert last == int(nw == alen + 1), f"WLAST {last} on beat {nw} of {alen + 1}"
                in_burst = not last
                if last:
                    resp = resp_of(self.errors, addr, addr + (alen + 1) * p.dwb)
                    self.bq.append((self.cycle + self.rng.randint(*self.latency), RESP[resp]))
                    done += 1
                    nw = 0
            d.m_axi_awready.value = int(self.rng.random() < self.aw_ready)
            # a slave may wait for AW before WREADY (the mover may lead with W)
            d.m_axi_wready.value = int(done < len(self.aws) and self.rng.random() < self.w_ready)

    async def b_loop(self):
        d = self.dut
        while True:
            if not self.bq or self.bq[0][0] > self.cycle:
                d.m_axi_bvalid.value = 0
                await RisingEdge(d.clk)
                continue
            _, resp = self.bq.pop(0)
            d.m_axi_bresp.value = resp
            d.m_axi_bvalid.value = 1
            while True:
                await RisingEdge(d.clk)
                if int(d.m_axi_bready.value):
                    break
            d.m_axi_bvalid.value = 0


class Source:
    """The write-side ports: source beats per (PORT, QUEUE), the TRUNC drop
    and the flush resynchronisation of section 11, and the drop reports."""

    def __init__(self, dut, p, rng, gap=0.2):
        self.dut, self.p, self.rng, self.gap = dut, p, rng, gap
        self.beats, self.idx, self.dropping, self.drops = {}, {}, {}, {}
        self.flush = set()
        self.pops = 0
        self._shown = None
        dut.src_valid.value = 0
        cocotb.start_soon(self.loop())

    def feed(self, key, beats):
        self.beats.setdefault(key, []).extend(beats)
        self.idx.setdefault(key, 0)
        self.service()

    def set_flush(self, queues):
        self.flush = set(queues)
        self.dut.flush.value = sum(1 << q for q in queues)
        self.service()

    def _seg(self, key, last):
        src, first = self.beats[key], last
        while first > 0 and not src[first - 1].end:
            first -= 1
        seg = src[first:last + 1]
        return min(sum(len(b.data) for b in seg), 0xFFFFFFFF), any(b.err for b in seg)

    def _report(self, key, last, flushed):
        n, err = self._seg(key, last)
        self.drops.setdefault(key, []).append({"SEG_BYTES": n, "ERR": int(err), "FLUSHED": int(flushed)})

    def _advance(self, key):
        src, owed = self.beats.setdefault(key, []), self.dropping[key]
        i = self.idx.get(key, 0)
        while i < len(src):
            i += 1
            if src[i - 1].end:
                if owed:
                    self._report(key, i - 1, False)
                self.idx[key] = i
                del self.dropping[key]
                return
        self.idx[key] = i
        if owed and key[1] in self.flush:
            self._report(key, i - 1, True)          # early report; the port keeps dropping
            self.dropping[key] = False

    def service(self):
        # src_partial is meaningful as flush rises. The mover clears the
        # affected bits at its next edge, once the adapter has seen them.
        partial = int(self.dut.src_partial.value) if self.p.dre and self.flush else 0
        for key in list(self.beats):
            i = self.idx.get(key, 0)
            mid = (i > 0 and not self.beats[key][i - 1].end) or partial >> key[1] & 1
            if key[0] == STREAM and key[1] in self.flush and key not in self.dropping and mid:
                self.dropping[key] = False
        for key in list(self.dropping):
            self._advance(key)

    def head(self, key):
        i = self.idx.get(key, 0)
        if key in self.dropping or i >= len(self.beats.get(key, [])):
            return None
        return self.beats[key][i]

    async def loop(self):
        d, p = self.dut, self.p
        while True:
            await RisingEdge(d.clk)
            if int(d.src_valid.value) and int(d.src_ready.value):
                key = (int(d.src_port.value), int(d.src_queue.value))
                b = self.head(key)
                assert b is not None and self._shown == (key, self.idx[key]), "popped a beat not shown"
                self.idx[key] += 1
                self._shown = None
                self.pops += 1
                if int(d.src_drop.value):
                    self.dropping[key] = True
                    if b.end:
                        self._report(key, self.idx[key] - 1, False)
                        del self.dropping[key]
                self.service()
            await Timer(1, unit="ns")                      # the selection of this clock
            key = (int(d.src_port.value), int(d.src_queue.value))
            b = self.head(key)
            if b is not None and self._shown == (key, self.idx[key]):
                continue                # a shown beat stays, unchanged, until taken
            if b is None or self.rng.random() < self.gap:
                d.src_valid.value = 0
                self._shown = None
                continue
            d.src_valid.value = 1
            d.src_data.value = int.from_bytes(b.data + self.rng.randbytes(p.dwb - len(b.data)), "little")
            d.src_beat.value = len(b.data) | int(b.end) << 7 | int(b.err) << 8
            self._shown = (key, self.idx[key])


class Results:
    def __init__(self, dut, rng, ready=0.8):
        self.dut, self.rng, self.ready = dut, rng, ready
        self.results = []
        self.b_seen = []                # B handshakes before each result first showed VALID
        dut.res_ready.value = 0
        cocotb.start_soon(self.loop())

    async def loop(self):
        d = self.dut
        b_count, shown = 0, None        # both sampled at the same edge: no ordering between loops
        while True:
            await RisingEdge(d.clk)
            if int(d.res_valid.value):
                if shown is None:
                    shown = b_count
                if int(d.res_ready.value):
                    self.results.append(SPEC.result.unpack(int(d.res_data.value)))
                    self.b_seen.append(shown)
                    shown = None
            if int(d.m_axi_bvalid.value) and int(d.m_axi_bready.value):
                b_count += 1
            d.res_ready.value = int(self.rng.random() < self.ready)


async def reset(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    cocotb.start_soon(heartbeat(dut))
    for name in ("cmd_valid", "cmd_data", "res_ready", "src_valid", "src_data", "src_beat", "flush",
                 "win_en", "win_base", "win_limit", "win_write", "win_queue", "win_payload",
                 "m_axi_awready", "m_axi_wready", "m_axi_bresp", "m_axi_bvalid"):
        getattr(dut, name).value = 0                # every input defined before the first edge
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


def set_windows(dut, p, windows):
    nw = max(p.num_windows, 1)
    en = base = limit = wr = q = pl = 0
    for i, w in enumerate(windows[:nw]):
        en |= 1 << i
        base |= w.base << 64 * i
        limit |= w.limit << 64 * i
        wr |= int(w.write) << i
        q |= int(w.queue) << i
        pl |= int(w.payload) << i
    dut.win_en.value, dut.win_base.value, dut.win_limit.value = en, base, limit
    dut.win_write.value, dut.win_queue.value, dut.win_payload.value = wr, q, pl


class Sender:
    """Commands to the mover, in order, one per handshake."""

    def __init__(self, dut):
        self.dut, self.queue, self.sent = dut, [], 0
        dut.cmd_valid.value = 0
        cocotb.start_soon(self.loop())

    def put(self, cmd):
        self.queue.append(cmd)

    async def loop(self):
        d = self.dut
        while True:
            if self.sent < len(self.queue):
                c = self.queue[self.sent]
                d.cmd_data.value = SPEC.cmd.pack({f.name: 0 for f in SPEC.cmd.fields} | c)
                d.cmd_valid.value = 1
                while True:
                    await RisingEdge(d.clk)
                    if int(d.cmd_ready.value):
                        break
                self.sent += 1
                d.cmd_valid.value = 0
            else:
                await RisingEdge(d.clk)


def segment(p, rng, nbytes, err=False):
    """Dense beats of one segment; an empty segment is one empty END beat."""
    data = rng.randbytes(nbytes)
    out = [Beat(data[i:i + p.dwb]) for i in range(0, nbytes, p.dwb)] or [Beat(b"")]
    out[-1].end = True
    if err:
        rng.choice(out).err = True
    return out


def random_segment(p, rng):
    r = rng.random()
    if r < 0.05:
        n = 0
    elif r < 0.35:
        n = rng.randint(1, 3 * p.dwb)
    elif r < 0.9:
        n = rng.randint(1, 1600)
    else:
        n = rng.randint(3000, 9000)
    return segment(p, rng, n, err=rng.random() < 0.1)


def random_cmd(p, rng, key=None):
    port, queue = key or (rng.choice((STREAM, STREAM, CONTROL)), rng.randrange(4))
    trunc = port == STREAM and rng.random() < 0.5
    r = rng.random()
    if r < 0.3:
        n = rng.randint(1, 3 * p.dwb)
    elif r < 0.85:
        n = rng.randint(1, 2000)
    else:
        n = rng.randint(4000, 9000)
    n = min(n, rng.randint(p.max_len // 2, p.max_len))
    if not trunc and not p.dre:
        n = max(p.dwb, n - n % p.dwb)       # may be followed by the same segment (section 10)
    mask = -1 if p.dre else ~(p.dwb - 1)
    addr = rng.randrange(p.base, p.base + MEM_BYTES - n + 1) & mask
    if rng.random() < 0.15:
        addr = (addr | 0xFFF) + 1 - p.dwb * rng.randint(0, 3)         # near a 4 KiB boundary
        addr = min(max(addr, p.base), p.base + MEM_BYTES - n) & mask
    return dict(OP=MOVE, PORT=port, CLASS=rng.choice((PAYLOAD, QUEUE)), QUEUE=queue, TRUNC=int(trunc),
                GEN=rng.randrange(16), TAG=rng.randrange(1 << 24), ADDR=addr, LEN=n,
                CACHE=rng.randrange(16), PROT=rng.randrange(8), QOS=rng.randrange(16))


class LoggedWriteMover(WriteMover):
    """WriteMover that keeps the bytes each command consumed."""

    def __init__(self, *a, **kw):
        super().__init__(*a, **kw)
        self.got = {}

    def _finish(self, cmd, got, *a, **kw):
        self.got[id(cmd)] = bytes(got)
        return super()._finish(cmd, got, *a, **kw)


def model_run(model, p, rng, cmd, want):
    """Run cmd on the model, feeding random segments while it waits."""
    key = (cmd["PORT"], cmd["QUEUE"])
    want += model.run(cmd)
    while key in model._active:
        model.feed(*key, random_segment(p, rng))
        want += model.run(cmd)


def close_drops(model, p, rng):
    for key in list(model._dropping):
        model.feed(*key, random_segment(p, rng))


class Bench:
    def __init__(self, dut, rng, windows=(), errors=None, slave_kw=None, src_gap=0.2, res_ready=0.8):
        self.dut, self.rng = dut, rng
        self.p = p = Params(dut)
        init = rng.randbytes(MEM_BYTES)
        self.errors = errors or {}
        self.windows = list(windows)
        set_windows(dut, p, self.windows)
        self.model_mem = TopMem(p.base, init)
        self.slave_mem = TopMem(p.base, init)
        self.model = LoggedWriteMover(self.model_mem, p.build, windows=self.windows, errors=self.errors)
        self.slave = Slave(dut, p, self.slave_mem, self.errors, rng, **(slave_kw or {}))
        self.src = Source(dut, p, rng, gap=src_gap)
        self.res = Results(dut, rng, ready=res_ready)
        self.sender = Sender(dut)
        self.cmds, self.want = [], []

    def issue(self, cmd):
        self.cmds.append(cmd)
        self.sender.put(cmd)

    async def wait_results(self, n=None, limit=400_000):
        """Wait for n results; with all of them, also for the mover to idle."""
        n = len(self.cmds) if n is None else n
        for _ in range(limit):
            await RisingEdge(self.dut.clk)
            if len(self.res.results) >= n and (n < len(self.cmds) or int(self.dut.idle.value)):
                return
        raise AssertionError(f"{len(self.res.results)} of {n} results")

    def check(self):
        p, model, dut = self.p, self.model, self.dut
        got = self.res.results
        assert len(got) == len(self.want) == len(self.cmds), (len(got), len(self.want), len(self.cmds))
        errs = check_results(self.cmds, got, "write")
        assert not errs, errs[:5]
        for i, (g, e) in enumerate(zip(got, self.want)):
            assert g == e, f"result {i}: {g} != model {e} (command {self.cmds[i]})"
        exp_aws = [(x.addr, x.beats - 1, x.size.bit_length() - 1) for x in model.xfers]
        got_aws = [a[:3] for a in self.slave.aws]
        if got_aws != exp_aws:
            i = next(i for i, (g, e) in enumerate(zip(got_aws + [None] * len(exp_aws),
                                                          exp_aws + [None] * len(got_aws))) if g != e)
            raise AssertionError(f"AW {i}: {got_aws[i:i + 2]} != model {exp_aws[i:i + 2]}")
        exp_ws, i, bursts = [], 0, []
        for c, r in zip(self.cmds, self.want):
            if r["WINDOW"] or not r["BYTES"]:
                bursts.append(i)
                continue
            got_bytes = model.got[id(c)]
            for x in plan_write(c["ADDR"], r["BYTES"], p.build):
                attrs = (1, c.get("CACHE", 0) & 0xE, c.get("PROT", 0), c.get("QOS", 0), 0)
                assert self.slave.aws[i][3:] == attrs, \
                    (self.slave.aws[i], c)
                st = write_strobes(x, c["ADDR"], r["BYTES"])
                for k, s in enumerate(st):
                    base = x.addr + k * x.size - c["ADDR"]
                    data = bytes(got_bytes[base + n] for n in range(x.size) if s >> n & 1)
                    exp_ws.append((s, int(k == len(st) - 1), data))
                i += 1
            bursts.append(i)
        if self.slave.ws != exp_ws:
            j = next(j for j, (g, e) in enumerate(zip(self.slave.ws + [None] * len(exp_ws),
                                                        exp_ws + [None] * len(self.slave.ws))) if g != e)
            raise AssertionError(f"W beat {j} (strobe, last, data) differs from the model")
        for n, (seen, need) in enumerate(zip(self.res.b_seen, bursts)):
            assert seen >= need, f"result {n} before its B responses ({seen} of {need})"
        assert self.slave_mem.data == self.model_mem.data, "memory differs from the model"
        for key in set(model.drops) | set(self.src.drops):
            assert self.src.drops.get(key, []) == model.drops.get(key, []), \
                f"drop reports of {key}: {self.src.drops.get(key)} != model {model.drops.get(key)}"
        assert self.slave.w_gaps == 0, f"WVALID low {self.slave.w_gaps} clocks inside bursts"
        dut._log.info(f"{len(self.cmds)} commands, {len(self.slave.aws)} bursts, {len(self.slave.ws)} "
                      f"W beats, {sum(len(v) for v in model.drops.values())} drop reports match the model")


async def run_random(dut, rng, count, **kw):
    b = Bench(dut, rng, **kw)
    for _ in range(count):
        c = random_cmd(b.p, rng)
        model_run(b.model, b.p, rng, c, b.want)
        b.cmds.append(c)
    close_drops(b.model, b.p, rng)
    for key, beats in b.model.sources.items():
        b.src.feed(key, beats)
    for c in b.cmds:
        b.sender.put(c)
    await b.wait_results()
    b.check()


@cocotb.test()
async def random_commands(dut):
    """Random commands and segments, TRUNC drops, stalls everywhere."""
    await reset(dut)
    await run_random(dut, random.Random(seed()), 150)


@cocotb.test()
async def queue_writes_512(dut):
    """Check data, strobes, guard bytes and write results for both halves."""
    p = Params(dut)
    if p.dwb != 64:
        return
    await reset(dut)
    rng = random.Random(seed())
    b = Bench(dut, rng, errors={p.base + 0x10E0: "SLVERR"}, src_gap=0.4, res_ready=0.3)
    key = CONTROL, 0
    cases = [(0xFC0, 32), (0xFE0, 32), (0x1000, 96), (0x10A0, 23), (0x10E0, 32)]
    # A separate page crossing for each length makes the AXI word
    # boundaries and first B-error offset visible independently.
    cases.extend((0x1FE0 + i * 0x2000, n)
                 for i, n in enumerate((31, 33, 63, 64, 65, 95, 96, 97, 163)))
    b.errors.update({p.base + 0x4000: "DECERR", p.base + 0x8000: "SLVERR"})
    for tag, (off, n) in enumerate(cases):
        cmd = dict(OP=MOVE, PORT=CONTROL, CLASS=QUEUE, QUEUE=0, TAG=tag, ADDR=p.base + off, LEN=n)
        beats = segment(p, rng, n)
        b.model.feed(*key, beats)
        b.want += b.model.run(cmd)
        b.src.feed(key, beats)
        b.issue(cmd)
    cmd = dict(OP=MOVE, PORT=CONTROL, CLASS=QUEUE, QUEUE=0, TAG=len(cases),
               ADDR=p.base + 0x14020, LEN=127)
    beats = [Beat(rng.randbytes(64), False), Beat(b"", True)]
    b.model.feed(*key, beats)
    b.want += b.model.run(cmd)
    b.src.feed(key, beats)
    b.issue(cmd)
    await b.wait_results()
    b.check()


@cocotb.test()
async def dre_offsets_and_residuals(dut):
    p = Params(dut)
    if not p.dre:
        return
    await reset(dut)
    rng = random.Random(seed() + 12)
    page = p.base + 0x4000
    windows = [Window(p.base + 0x1201, p.base + MEM_BYTES - 1)] if p.num_windows else []
    b = Bench(dut, rng, windows=windows, errors={page: "SLVERR"}, res_ready=0.4)

    def feed(key, n, err=False):
        beats = segment(p, rng, n, err=err)
        b.model.feed(*key, beats)
        b.src.feed(key, beats)

    def move(key, addr, n, trunc=0):
        c = dict(OP=MOVE, PORT=key[0], CLASS=PAYLOAD, QUEUE=key[1], ADDR=addr, LEN=n,
                 TAG=len(b.cmds) + 1, TRUNC=trunc)
        b.want += b.model.run(c)
        b.issue(c)

    a, c = (STREAM, 0), (CONTROL, 0)
    for lane in range(p.dwb):
        n = 2 * p.dwb + 1
        feed(a, n)
        move(a, page - p.dwb + lane, n)

    # Both ports retain the same physical END beat across command
    # switches. A write outside the optional window consumes its share
    # of that beat. TRUNC on the last residual must produce one report.
    feed(a, p.dwb, err=True)
    feed(c, p.dwb, err=True)
    move(a, p.base + 0x1201, 1)
    move(c, p.base + 0x1402, 1)
    move(a, p.base + 0x0023, 1)
    move(c, p.base + 0x1502, p.dwb - 1)
    move(a, p.base + 0x1603, 1, trunc=1)
    feed(a, 0)
    move(a, p.base + 0x1707, p.dwb)

    await b.wait_results()
    b.check()


@cocotb.test()
async def dre_flush_with_buffered_destination(dut):
    p = Params(dut)
    if not p.dre:
        return
    await reset(dut)
    rng = random.Random(seed() + 13)
    b = Bench(dut, rng, src_gap=0.0, slave_kw=dict(latency=(8, 8)))
    active, finished = (STREAM, 0), (STREAM, 1)

    def feed(key, beats):
        b.model.feed(*key, beats)
        b.src.feed(key, beats)

    def flush(keys):
        b.model.flush = keys
        b.model.service()
        b.src.set_flush(keys)

    def issue(key, addr, n):
        c = dict(OP=MOVE, PORT=key[0], QUEUE=key[1], ADDR=addr, LEN=n, TAG=len(b.cmds))
        b.want += b.model.run(c)
        b.issue(c)
        return c

    # The first full source beat spans two destination words. No second
    # source beat is available, so the second destination word is partial.
    feed(active, [Beat(rng.randbytes(p.dwb))])
    cmd = issue(active, p.base + 3, 3 * p.dwb)
    for _ in range(2_000):
        await RisingEdge(dut.clk)
        if b.src.idx[active] == 1 and int(dut.g_dre.buffered.value):
            break
    else:
        raise AssertionError("the unaligned word was never buffered")
    flush({0})
    b.want += b.model.run(cmd)
    await b.wait_results()
    assert b.res.results[0]["FLUSHED"] == 1 and b.res.results[0]["BYTES"] == p.dwb
    feed(active, [Beat(b"", True)])
    flush(set())

    # Here the source END was already accepted when flush rises. Its
    # final wrapped physical word still needs an AXI response.
    feed(finished, segment(p, rng, p.dwb, err=True))
    issue(finished, p.base + 0x107, p.dwb)
    for _ in range(2_000):
        await RisingEdge(dut.clk)
        if int(dut.pending_tail.value):
            break
    else:
        raise AssertionError("the final wrapped word was never pending")
    flush({1})
    await b.wait_results()
    assert b.res.results[1]["END"] == 1 and b.res.results[1]["FLUSHED"] == 0
    assert b.res.results[1]["IN_ERR"] == 1
    b.check()


@cocotb.test()
async def burst_errors(dut):
    """SLVERR/DECERR on bursts: the first RESP and its ERR_OFFSET; every
    burst is still written."""
    await reset(dut)
    rng = random.Random(seed() + 1)
    p = Params(dut)
    errors = {}
    for _ in range(12):
        lo = p.base + rng.randrange(0, MEM_BYTES - 512)
        for a in range(lo, lo + rng.randint(1, 300)):
            errors[a] = rng.choice(("SLVERR", "DECERR"))
    await run_random(dut, rng, 150, errors=errors)


@cocotb.test()
async def slow_source(dut):
    """Long source gaps and a slow slave: W never waits inside a burst."""
    await reset(dut)
    await run_random(dut, random.Random(seed() + 2), 60, src_gap=0.7,
                     slave_kw=dict(aw_ready=0.3, w_ready=0.5, latency=(1, 30)), res_ready=0.3)


@cocotb.test()
async def address_windows(dut):
    """Window violations: the source is consumed (TRUNC drop included),
    nothing is written, WINDOW set."""
    p = Params(dut)
    if p.num_windows < 2:
        return
    await reset(dut)
    rng = random.Random(seed() + 3)
    if p.dwb == 64:
        addr = p.base + 0xFE0
        b = Bench(dut, rng, windows=[Window(addr, addr + 95, read=False, write=True, queue=True, payload=False)])
        for n in (96, 97):
            key = CONTROL, 0
            cmd = dict(OP=MOVE, PORT=CONTROL, CLASS=QUEUE, QUEUE=0, TAG=n, ADDR=addr, LEN=n)
            beats = segment(p, rng, n)
            b.model.feed(*key, beats)
            b.want += b.model.run(cmd)
            b.src.feed(key, beats)
            b.issue(cmd)
        await b.wait_results()
        b.check()
        return
    half = p.base + MEM_BYTES // 2
    windows = [Window(p.base + 0x1000, half - 1, read=True, write=True, queue=True, payload=False),
               Window(half, p.base + MEM_BYTES - 0x800, read=False, write=True, queue=True, payload=True)]
    await run_random(dut, rng, 150, windows=windows)


@cocotb.test()
async def flush_and_resync(dut):
    """Flush: a waiting command stops with the bytes consumed, later STREAM
    commands of the queue retire with BYTES = 0, CONTROL commands run, the
    port resynchronises to the next END, and an owed drop report goes out
    early with FLUSHED."""
    await reset(dut)
    rng = random.Random(seed() + 4)
    b = Bench(dut, rng)
    p, m = b.p, b.model
    dw = p.dwb

    def both_feed(key, beats):
        m.feed(*key, beats)
        b.src.feed(key, [Beat(x.data, x.end, x.err) for x in beats])

    def both_flush(queues):
        m.flush = set(queues)
        m.service()
        b.src.set_flush(queues)

    def cmd(key, n, trunc=0):
        c = random_cmd(p, rng, key)
        c.update(LEN=n, TRUNC=trunc, ADDR=(p.base + rng.randrange(0, MEM_BYTES - n)) & ~(dw - 1))
        return c

    async def settle(n):
        await b.wait_results(n)
        await ClockCycles(dut.clk, 20)

    def run(c):
        b.issue(c)
        b.want += m.run(c)
        return c

    k1, k2, kc = (STREAM, 1), (STREAM, 2), (CONTROL, 1)
    # queue 2: a TRUNC command ends inside a segment whose END is not in yet
    seg2 = segment(p, rng, 30 * dw, err=True)
    both_feed(k2, seg2[:12])
    run(cmd(k2, 5 * dw + 3, trunc=1))
    assert k2 in m._dropping
    # queue 1: the last command waits inside a segment (no END yet)
    seg = segment(p, rng, 40 * dw + 5)
    both_feed(k1, seg[:7])
    c = cmd(k1, min(32, p.max_len // dw) * dw)           # more than the 7 beats fed
    if dw == 64:
        c.update(CLASS=QUEUE, ADDR=p.base + 0x1FE0)
    run(c)
    assert k1 in m._active
    await settle(1)
    await ClockCycles(dut.clk, 200)
    assert len(b.res.results) == 1 and b.src.idx[k1] == 7
    # flush both: the waiting command stops, the owed report goes early
    both_flush({1, 2})
    b.want += m.run(c)
    both_feed(kc, segment(p, rng, 3 * dw + 1))
    for key in (k1, k1, kc, k2):
        run(cmd(key, 4 * dw))
    await settle(len(b.cmds))
    # the rest of the segments arrive: the ports drop them up to END
    both_feed(k1, seg[7:] + segment(p, rng, 100))
    both_feed(k2, seg2[12:] + segment(p, rng, 2 * dw))
    await ClockCycles(dut.clk, 10)
    both_flush(set())
    for key in (k1, k2):
        run(cmd(key, 8 * dw))
    await settle(len(b.cmds))
    assert not m._active
    b.check()
    flushed = [r for r in b.res.results if r["FLUSHED"]]
    assert len(flushed) == 4 and [r["BYTES"] for r in flushed] == [7 * dw, 0, 0, 0], flushed
    assert b.src.drops[k2][0]["FLUSHED"] == 1


@cocotb.test()
async def full_bandwidth(dut):
    """Ideal source and slave: one beat per clock across bursts and commands."""
    await reset(dut)
    rng = random.Random(seed() + 5)
    b = Bench(dut, rng, slave_kw=dict(aw_ready=1.0, w_ready=1.0, latency=(4, 4)), src_gap=0.0,
              res_ready=1.0)
    p = b.p
    n_cmds, words = 24, max(2, 256 // p.dwb)              # 256-byte packets, exact capacity
    for i in range(n_cmds):
        c = dict(OP=MOVE, PORT=STREAM, QUEUE=0, ADDR=p.base + i * words * p.dwb, LEN=words * p.dwb, TAG=i)
        b.model.feed(STREAM, 0, segment(p, rng, words * p.dwb))
        model_run(b.model, p, rng, c, b.want)
        b.cmds.append(c)
    b.src.feed((STREAM, 0), b.model.sources[(STREAM, 0)])
    first = last = None
    beats = 0
    for c in b.cmds:
        b.sender.put(c)
    for cyc in range(20_000):
        await RisingEdge(dut.clk)
        if int(dut.m_axi_wvalid.value) and int(dut.m_axi_wready.value):
            beats += 1
            first = cyc if first is None else first
            last = cyc
        if beats == n_cmds * words:
            break
    await b.wait_results()
    b.check()
    span = last - first + 1
    dut._log.info(f"{beats} W beats in {span} clocks ({beats / span:.3f} beats/clock)")
    # with two bursts in flight and a W buffer of two bursts, the B latency
    # is hidden: one beat per clock apart from a small fixed slack. With one
    # burst in flight every burst waits for the previous B.
    two = 2 * int(dut.MAX_BURST.value)
    if int(dut.WR_OUTSTANDING.value) >= 2 and (1 << int(dut.BUF_LOG2.value)) >= two:
        assert span <= beats + 8, f"{beats} W beats took {span} clocks"
