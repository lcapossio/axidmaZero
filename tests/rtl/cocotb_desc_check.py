# axidmaZero - cocotb tests for rtl/axidmaz_desc_check.v
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Packet SQ entry validation (docs/abi.md section 9) against the model's
desc.validate_pkt_sq: random entries, mostly legal packets with one field
broken at a time, near every limit, one entry per clock. The model keeps
the open-packet state (desc.GatherState); after a rejected entry both
sides start over, as the queue faults and nothing younger is judged."""

import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "model"))
from axidmazero_model import load_abi  # noqa: E402
from axidmazero_model.desc import Build, GatherState, validate_pkt_sq  # noqa: E402

ABI = load_abi()
QTYPE = ABI.enums["qtype"]
ERRC = ABI.enums["errclass"]
OPC = ABI.enums["opcode"]
CTRL = {f.name: f for f in ABI.pkt_sq_control}
SOP, EOP, NOTIFY = (CTRL[n].mask for n in ("SOP", "EOP", "NOTIFY"))
PKT = CTRL["OPCODE"].put(OPC["PKT"])
RESERVED = ABI.pkt_sq_control_reserved
FIELDS = (("SRC_ADDR", 0, 64), ("DST_ADDR", 64, 64), ("LENGTH", 128, 32), ("COOKIE", 160, 32),
          ("CONTROL", 192, 32), ("METADATA", 224, 32))
M32 = (1 << 32) - 1


def seed():
    return int(os.environ.get("AXDZ_SEED", "1"))


def pack(e):
    return sum((e[n] & ((1 << w) - 1)) << lsb for n, lsb, w in FIELDS)


class Params:
    def __init__(self, dut):
        g = lambda n: int(getattr(dut, n).value)           # noqa: E731
        self.qtype = QTYPE.name_of(g("QTYPE"))
        self.tx = self.qtype == "PKT_TX"
        self.pa, self.mmb = g("P_ADDR_BITS"), 1 << g("MM_BYTES_LOG2")
        self.max_len, self.max_gather = g("MAX_LEN"), g("MAX_GATHER")
        self.log2_max, self.dre = g("RING_LOG2_MAX"), g("DRE")
        caps = {"DRE"} if self.dre else set()
        if self.max_gather > 1:
            caps.add("TX_GATHER")
        if g("META"):
            caps.add("TX_METADATA")
        self.build = Build(caps=frozenset(caps), max_len=self.max_len, p_addr_bits=self.pa,
                           mm_bytes=self.mmb, max_gather=self.max_gather)


class Cfg:
    """One queue configuration (held while entries flow)."""

    def __init__(self, p, rng):
        # small rings often: they bound the segments below MAX_GATHER;
        # CONFIGURE accepts no ring above RING_LOG2_MAX
        small = min(5, p.log2_max)
        self.sq_log2 = rng.choice([4, small, rng.randint(4, p.log2_max)])
        self.cq_log2 = rng.choice([4, small, rng.randint(4, p.log2_max)])
        self.max_packet = rng.choice([0, 0, rng.randint(1, 2 * p.max_len), rng.randint(1, 200), M32])
        self.rx_spill = rng.getrandbits(1)
        self.rx_offset = rng.choice([0, 0, 2, rng.randint(0, 7)])
        self.limit = min(p.max_len, self.max_packet) if self.max_packet else p.max_len
        self.seg_limit = min(p.max_gather, 1 << self.sq_log2, 1 << self.cq_log2)


class Gen:
    """Entries of legal packets, with one rule broken now and then."""

    def __init__(self, p, rng):
        self.p, self.rng = p, rng
        self.left = 0                   # segments still to send of the open packet
        self.room = 0
        self.meta = 0
        self.small = False              # a long packet of one-word segments (the segment limit)
        self.clean = False              # only legal entries

    def addr(self, length):
        p, rng = self.p, self.rng
        top = 1 << p.pa
        k = rng.random()
        if k < 0.1:
            a = top - length                                  # ends exactly at the top
        elif k < 0.15 and not self.clean:
            a = top - length + rng.randint(1, 64)             # runs past it
        elif k < 0.2:
            a = rng.randrange(top >> 1, top)
        else:
            a = rng.randrange(0, 1 << 20) << 6
        if not p.dre and (self.clean or rng.random() < 0.9):
            a -= a % p.mmb
        return max(0, min(a, (1 << 64) - 1))

    def length(self, cont, cfg):
        p, rng = self.p, self.rng
        k = rng.random()
        hi = max(1, min(cfg.limit if p.tx else 4 * p.max_len, self.room if p.tx and self.room else 1 << 14))
        if k < 0.1:
            n = hi
        elif k < 0.15 and not self.clean:
            n = hi + rng.randint(1, 3)
        elif k < 0.2 and not self.clean:
            n = p.max_len + rng.choice([0, 1])
        else:
            n = rng.randint(1, min(hi, 2048))
        if cont and not p.dre and (self.clean or rng.random() < 0.9):
            n = max(p.mmb, n - n % p.mmb)
        return n

    def entry(self, cfg):
        p, rng = self.p, self.rng
        e = {"SRC_ADDR": 0, "DST_ADDR": 0, "COOKIE": rng.getrandbits(32), "METADATA": 0}
        ctrl = PKT | (NOTIFY if rng.random() < 0.3 else 0)
        if p.tx:
            if self.left == 0:
                self.small = p.max_gather > 1 and rng.random() < 0.25
                if self.clean:
                    # a packet that fits: one word or more per segment within the limit
                    self.left = rng.randint(1, max(1, min(cfg.seg_limit, cfg.limit // p.mmb)))
                elif self.small:
                    self.left = max(1, cfg.seg_limit + rng.choice([-1, 0, 0, 1]))
                else:
                    self.left = rng.randint(1, cfg.seg_limit + (1 if rng.random() < 0.1 else 0))
                self.meta = rng.getrandbits(32)
                self.room = cfg.limit
                ctrl |= SOP
            self.left -= 1
            if self.left == 0:
                ctrl |= EOP
            if self.clean:
                spare = self.room - self.left * p.mmb       # a word kept for each later segment
                n = rng.randint(1, max(1, self.room)) if ctrl & EOP else                     p.mmb * rng.randint(1, max(1, min(64, spare // p.mmb + 1)))
            elif self.small:
                n = rng.randint(1, p.mmb) if ctrl & EOP else p.mmb
            else:
                n = self.length(not ctrl & EOP, cfg)
            self.room = max(0, self.room - n)
            e.update(LENGTH=n, SRC_ADDR=self.addr(n), METADATA=self.meta)
        else:
            n = self.length(cfg.rx_spill, cfg)
            if rng.random() < 0.05 and not self.clean:
                n = rng.randint(0, cfg.rx_offset + 1)
            e.update(LENGTH=n, DST_ADDR=self.addr(n))
        e["CONTROL"] = ctrl
        self.mutate(e)
        return e

    def mutate(self, e):
        rng = self.rng
        if self.clean or rng.random() > (0.01 if self.small else 0.12):   # a long packet mostly reaches its end
            return
        k = rng.randrange(9)
        if k == 0:
            e["CONTROL"] |= 1 << rng.choice([b for b in range(32) if RESERVED >> b & 1])
        elif k == 1:
            e["CONTROL"] = (e["CONTROL"] & ~0xF) | rng.choice([0, 2, 3, 15])
        elif k == 2:
            e["LENGTH"] = 0
        elif k == 3:
            e["DST_ADDR" if self.p.tx else "SRC_ADDR"] = 1 << rng.randrange(64)
        elif k == 4:
            e["METADATA"] ^= 1 << rng.randrange(32)
        elif k == 5:
            e["CONTROL"] ^= SOP
        elif k == 6:
            e["CONTROL"] ^= EOP
        elif k == 7:
            a = "SRC_ADDR" if self.p.tx else "DST_ADDR"
            e[a] ^= 1 << rng.randrange(6)
        else:
            e["LENGTH"] ^= 1 << rng.randrange(6)

    def restart(self):
        self.left = 0


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for n in ("clear", "cfg_max_packet", "cfg_sq_log2", "cfg_cq_log2", "cfg_rx_spill", "cfg_rx_offset",
              "in_valid", "in_entry"):
        getattr(dut, n).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")
    return Params(dut)


def set_cfg(dut, cfg):
    dut.cfg_max_packet.value = cfg.max_packet
    dut.cfg_sq_log2.value, dut.cfg_cq_log2.value = cfg.sq_log2, cfg.cq_log2
    dut.cfg_rx_spill.value, dut.cfg_rx_offset.value = cfg.rx_spill, cfg.rx_offset


async def run(dut, n_entries, seed_off):
    p = await setup(dut)
    rng = random.Random(seed() + seed_off)
    gen = Gen(p, rng)
    seen = {}
    expect = []                         # (entry, class) in flight
    cfg = None
    g = GatherState()
    sent = 0

    async def clock(entry=None, clear=0):
        dut.in_valid.value = int(entry is not None)
        dut.in_entry.value = pack(entry) if entry is not None else 0
        dut.clear.value = clear
        await RisingEdge(dut.clk)
        await ReadOnly()
        if int(dut.out_valid.value):
            e, cls, end = expect.pop(0)
            got = (ERRC.name_of(int(dut.out_class.value)), int(dut.out_end.value), int(dut.out_entry.value))
            assert got == (cls, end, pack(e)), f"entry {e}: got {got[:2]}, expected {(cls, end)}"
            seen[cls] = seen.get(cls, 0) + 1
        await Timer(1, unit="ns")

    async def drain(clear=0):
        await clock()
        await clock()
        assert not expect
        await clock(clear=clear)

    while sent < n_entries:
        if cfg is None or rng.random() < 0.005:
            await drain(clear=1)
            cfg = Cfg(p, rng)
            set_cfg(dut, cfg)
            await clock()               # the limits are registered
            g, gen.left = GatherState(), 0
        if rng.random() < 0.01:
            await drain(clear=1)        # STOP reached QUIESCENT: an open packet is forgotten
            g, gen.left = GatherState(), 0
        e = gen.entry(cfg)
        cls = validate_pkt_sq(e, p.qtype, p.build, max_packet=cfg.max_packet, gather=g,
                              sq_entries=1 << cfg.sq_log2, rx_spill=bool(cfg.rx_spill),
                              cq_entries=1 << cfg.cq_log2, rx_offset=cfg.rx_offset)
        end = int(not p.tx or bool(e["CONTROL"] & EOP) or cls != "NONE")
        expect.append((e, cls, end))
        await clock(e)
        sent += 1
        if cls != "NONE":
            await drain(clear=1)        # the queue faults: start over
            g, gen.left = GatherState(), 0
        elif rng.random() < 0.2:
            await clock()               # a gap
    await drain()
    dut._log.info(", ".join(f"{k} {v}" for k, v in sorted(seen.items())))
    return p, seen


@cocotb.test()
async def random_entries(dut):
    """Thousands of entries against validate_pkt_sq; every class the queue
    type can produce is seen."""
    p, seen = await run(dut, 6000, 0)
    want = ["NONE", "DESC_MALFORMED", "BOUNDS"]
    if p.tx or not p.dre:
        want.append("DESC_UNSUPPORTED")
    else:
        # RX LENGTH is buffer capacity, and DRE accepts unaligned buffers.
        assert seen.get("DESC_UNSUPPORTED", 0) == 0
    for c in want:
        assert seen.get(c, 0) >= 20, f"class {c} seen {seen.get(c, 0)} times"
