# axidmaZero - cocotb tests for rtl/axidmaz_counters.v
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Queue snapshot counters (docs/abi.md section 7, Counters). Random
increments, byte amounts, snapshots and clears against the model's
CounterSnapshot; every snapshot register is read back every clock at a
random offset of 0x100..0x17F, and the whole map after each snapshot.
Half the counters are set just below 2^COUNTER_BITS so they wrap."""

import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "model"))
from axidmazero_model import load_abi  # noqa: E402
from axidmazero_model.rxin import CounterSnapshot, counter_mask  # noqa: E402

ABI = load_abi()
NAMES = [c["name"] for c in ABI.counters["names"]]
CLOCKS = 20_000


def seed():
    return int(os.environ.get("AXDZ_SEED", "1"))


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for n in ("clear", "inc", "inc_bytes", "inc_faults", "snapshot", "rd_off"):
        getattr(dut, n).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")
    return int(dut.COUNTER_BITS.value), int(dut.BYTES_W.value)


class Bench:
    def __init__(self, dut, bits, bw, rng):
        self.dut, self.bits, self.bw, self.rng = dut, bits, bw, rng
        self.mask = counter_mask(bits)
        self.live = {n: 0 for n in NAMES}
        self.snap = CounterSnapshot(bits)
        self.snap.latch(self.live)          # reset: the snapshot reads 0
        self.seen = {}

    def count(self, what):
        self.seen[what] = self.seen.get(what, 0) + 1

    def near_top(self):
        """Set some live counters just below the wrap (inside the RTL)."""
        if not self.bits:
            return
        for i, n in enumerate(NAMES):
            if self.rng.random() < 0.5:
                v = self.mask - self.rng.randint(0, 40)
                self.dut.g_cnt.live[i].value = v
                self.live[n] = v

    def expect(self, off):
        """The register at queue offset 0x100 + off."""
        i, hi = off >> 3, (off >> 2) & 1
        if i >= len(NAMES):
            return 0
        return self.snap.read(NAMES[i], hi=bool(hi))

    async def clock(self, inc_p, snap_p, clear=False):
        d, rng = self.dut, self.rng
        inc = [rng.random() < inc_p for _ in NAMES]
        nb = rng.choice([0, 1, rng.getrandbits(self.bw), (1 << self.bw) - 1])
        nf = rng.choice([1, 1, 2, rng.randrange(0, 8)])
        snap = rng.random() < snap_p
        off = rng.randrange(0, 0x80) & ~3
        d.inc.value = sum(1 << i for i, x in enumerate(inc) if x)
        d.inc_bytes.value = nb
        d.inc_faults.value = nf
        d.snapshot.value = int(snap)
        d.clear.value = int(clear)
        d.rd_off.value = off
        await ReadOnly()
        got = int(d.rd_data.value)
        assert got == self.expect(off), f"offset {0x100 + off:#x}: {got:#x} != {self.expect(off):#x}"
        await RisingEdge(d.clk)
        if clear:
            self.live = {n: 0 for n in NAMES}
            self.snap.latch(self.live)
            self.count("clear")
        else:
            if snap:                        # the values before this clock's increments
                before = {n: v for n, v in self.live.items()}
                if any(v > 0xFFFF_FFFF for v in before.values()):
                    self.count("snap_hi")
                self.snap.latch(before)
                self.count("snapshot")
            for i, n in enumerate(NAMES):
                if inc[i]:
                    old = self.live[n]
                    self.live[n] = (old + (nb if n == "BYTES" else nf if n == "FAULTS" else 1)) & self.mask
                    if self.mask and self.live[n] < old:
                        self.count("wrap")
        await Timer(1, unit="ns")

    async def read_all(self):
        d = self.dut
        d.inc.value = d.snapshot.value = d.clear.value = 0
        for off in range(0, 0x80, 4):
            d.rd_off.value = off
            await Timer(1, unit="ns")
            got = int(d.rd_data.value)
            assert got == self.expect(off), f"offset {0x100 + off:#x}: {got:#x} != {self.expect(off):#x}"


@cocotb.test()
async def random_counts(dut):
    """Random increments, snapshots and clears; reads every clock."""
    bits, bw = await setup(dut)
    b = Bench(dut, bits, bw, random.Random(seed()))
    await b.read_all()
    t = 0
    while t < CLOCKS:
        b.near_top()
        inc_p = b.rng.choice([0.05, 0.5, 1.0])
        for _ in range(b.rng.randint(50, 600)):
            await b.clock(inc_p, 0.02)
            t += 1
        await b.clock(inc_p, 1.0)
        await b.read_all()
        if b.rng.random() < 0.2:
            await b.clock(inc_p, 0.5, clear=True)
            await b.read_all()
    dut._log.info(", ".join(f"{k} {v}" for k, v in sorted(b.seen.items())))
    for k in ("snapshot", "clear") + (("wrap",) if bits else ()) + (("snap_hi",) if bits > 32 else ()):
        assert b.seen.get(k, 0) > 0, f"never seen: {k}"
