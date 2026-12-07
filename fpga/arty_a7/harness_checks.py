# axidmaZero - register checks of the Arty harness, shared by sim and board
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""The checks of tests/rtl/cocotb_mgmt_csr.py that a bus master can make,
run against every CSR instance of rtl/axidmaz_arty_core.v. The bus is
abstract: cocotb drives it in simulation (tests/rtl/cocotb_arty_core.py),
the fcapz JTAG-to-AXI bridge on the board (hw_test.py).

    rd(addr) -> int          raises BusError on a non-OKAY response
    wr(addr, value, wstrb)   raises BusError on a non-OKAY response
"""

from __future__ import annotations

import random
import sys
from pathlib import Path
from typing import Awaitable, Callable

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "model"))
from axidmazero_model import load_abi  # noqa: E402
from axidmazero_model.build import PROFILES  # noqa: E402

ABI = load_abi()
WINDOW = {"minimal": 0x0_0000, "ethernet": 0x1_0000, "performance": 0x2_0000, "video": 0x3_0000}
STATUS = 0xF_0000                       # one word per instance, in WINDOW order
UNMAPPED = 0x8_0000
STATUS_IRQ_EN = 1 << 16
STATUS_RESETS = 0xFFFF

Rd = Callable[[int], Awaitable[int]]
Wr = Callable[[int, int, int], Awaitable[None]]


class BusError(Exception):
    """A non-OKAY AXI response."""


def reg(name: str) -> int:
    return ABI.mreg(name).offset


async def status(rd: Rd, name: str) -> int:
    return await rd(STATUS + 4 * list(WINDOW).index(name))


async def check_discovery(rd: Rd, name: str) -> int:
    base = WINDOW[name]
    expect = PROFILES[name].discovery_regs(ABI)
    for r, value in expect.items():
        got = await rd(base + reg(r))
        assert got == value, f"{name} {r}: read {got:#010x}, expected {value:#010x}"
    return len(expect)


async def check_reserved(rd: Rd, wr: Wr, name: str, seed: int) -> int:
    base = WINDOW[name]
    rng = random.Random(seed)
    defined = {r.offset for r in ABI.mgmt_regs}
    probes = [0x02C, 0x03C, 0x044, 0x0FC, 0x1000, 0x4FFC, 0xFFFC]
    probes += [rng.randrange(0x200, 0x10000) & ~3 for _ in range(16)]
    probes = [a for a in probes if a not in defined]
    for a in probes:
        await wr(base + a, 0xFFFFFFFF, 0xF)
        got = await rd(base + a)
        assert got == 0, f"{name} reserved {a:#06x}: read {got:#010x}"
    for r in ("ID", "VERSION"):                      # read-only
        await wr(base + reg(r), 0, 0xF)
    expect = PROFILES[name].discovery_regs(ABI)
    assert await rd(base + reg("ID")) == expect["ID"], name
    assert await rd(base + reg("VERSION")) == expect["VERSION"], name
    return len(probes)


async def check_global_ctrl(rd: Rd, wr: Wr, name: str) -> None:
    base = WINDOW[name]
    gc = base + reg("GLOBAL_CTRL")
    irq = ABI.mreg("GLOBAL_CTRL").field("IRQ_EN").mask
    others = [n for n in WINDOW if n != name]
    await wr(gc, irq, 0x1)                           # partial write: ignored
    assert await rd(gc) == 0 and not await status(rd, name) & STATUS_IRQ_EN, name
    await wr(gc, irq, 0xF)
    assert await rd(gc) == irq and await status(rd, name) & STATUS_IRQ_EN, name
    for n in others:                                 # the decoder hit one instance
        assert not await status(rd, n) & STATUS_IRQ_EN, (name, n)
    await wr(gc, 0, 0x3)                             # partial write: ignored
    assert await status(rd, name) & STATUS_IRQ_EN, name
    await wr(gc, 0, 0xF)
    assert await rd(gc) == 0 and not await status(rd, name) & STATUS_IRQ_EN, name


async def check_soft_reset(rd: Rd, wr: Wr, name: str) -> None:
    gc = WINDOW[name] + reg("GLOBAL_CTRL")
    rst = ABI.mreg("GLOBAL_CTRL").field("RESET").mask
    before = {n: await status(rd, n) & STATUS_RESETS for n in WINDOW}

    async def pulses(write: str, want_here: int) -> None:
        for n in WINDOW:
            got = await status(rd, n) & STATUS_RESETS
            want = (before[n] + (want_here if n == name else 0)) & STATUS_RESETS
            assert got == want, f"{name}, {write}: {n} saw {(got - before[n]) & STATUS_RESETS} reset pulses"

    await wr(gc, rst, 0x3)                           # partial write: no pulse
    await pulses("partial write", 0)
    await wr(gc, rst, 0xF)                           # full word: exactly one pulse, here only
    await pulses("full-word write", 1)
    assert await rd(gc) == 0, name                   # RESET reads 0


async def expect_bus_error(op: Awaitable) -> None:
    try:
        await op
    except BusError:
        return
    raise AssertionError("expected a non-OKAY response")


async def check_decode(rd: Rd, wr: Wr) -> None:
    await expect_bus_error(rd(UNMAPPED))
    await expect_bus_error(wr(UNMAPPED, 0, 0xF))
    await expect_bus_error(wr(STATUS, 0, 0xF))       # harness window is read-only
    assert await rd(WINDOW["minimal"] + reg("ID")) == ABI.meta["id"]   # bus still alive


async def run_all(rd: Rd, wr: Wr, log: Callable[[str], None] = print, seed: int = 0x0AD2) -> None:
    for name in WINDOW:
        n = await check_discovery(rd, name)
        log(f"{name}: {n} discovery registers match the model")
    for name in WINDOW:
        n = await check_reserved(rd, wr, name, seed)
        log(f"{name}: {n} reserved offsets read 0 and ignore writes; ID/VERSION read-only")
    for name in WINDOW:
        await check_global_ctrl(rd, wr, name)
        await check_soft_reset(rd, wr, name)
        log(f"{name}: GLOBAL_CTRL full-word rule, irq_en output, one soft_reset pulse")
    await check_decode(rd, wr)
    log("decoder: unmapped window and harness writes answered with an error")
