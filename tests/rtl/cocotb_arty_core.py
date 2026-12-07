# axidmaZero - cocotb run of the Arty harness checks (fpga/arty_a7)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""The board register checks (fpga/arty_a7/harness_checks.py), run in
simulation against fpga/arty_a7/rtl/axidmaz_arty_core.v before the board."""

import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, RisingEdge, Timer
from cocotbext.axi import AxiLiteBus, AxiLiteMaster

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "fpga" / "arty_a7"))
import harness_checks as hc  # noqa: E402

HEARTBEAT_NS = 10_000
# AxiLiteMaster derives WSTRB from the byte span written
SPAN = {0x1: 1, 0x3: 2, 0xF: 4}
WAIT_CYCLES = 64        # a lost beat fails the test instead of hanging it


async def heartbeat(dut):
    while True:
        await Timer(HEARTBEAT_NS, unit="ns")
        dut._log.info("heartbeat: sim alive")


async def start(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    cocotb.start_soon(heartbeat(dut))
    for s in ("awvalid", "wvalid", "arvalid", "bready", "rready"):
        getattr(dut, "s_axil_" + s).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


@cocotb.test()
async def harness_checks(dut):
    axil = AxiLiteMaster(AxiLiteBus.from_prefix(dut, "s_axil"), dut.clk, dut.rst_n, reset_active_level=False)
    await start(dut)

    async def rd(addr):
        resp = await axil.read(addr, 4)
        if resp.resp != 0:
            raise hc.BusError(f"read {addr:#x}: resp {resp.resp}")
        return int.from_bytes(resp.data, "little")

    async def wr(addr, value, wstrb):
        n = SPAN[wstrb]
        resp = await axil.write(addr, (value & ((1 << 8 * n) - 1)).to_bytes(n, "little"))
        if resp.resp != 0:
            raise hc.BusError(f"write {addr:#x}: resp {resp.resp}")

    await hc.run_all(rd, wr, log=dut._log.info)
    assert int(dut.irq_en.value) == 0


async def raw_write(dut, addr, data, w_first, gap):
    """Drive AW and W by hand, in a chosen order, `gap` cycles apart; return BRESP."""
    dut.s_axil_bready.value = 0

    async def chan(valid, ready, assign):
        assign()
        valid.value = 1
        for _ in range(WAIT_CYCLES):
            await RisingEdge(dut.clk)
            if int(ready.value):
                break
        else:
            raise AssertionError(f"write {addr:#x}: no handshake")
        valid.value = 0

    def aw():
        dut.s_axil_awaddr.value = addr

    def w():
        dut.s_axil_wdata.value = data
        dut.s_axil_wstrb.value = 0xF

    a = (dut.s_axil_awvalid, dut.s_axil_awready, aw)
    b = (dut.s_axil_wvalid, dut.s_axil_wready, w)
    first, second = (b, a) if w_first else (a, b)
    t1 = cocotb.start_soon(chan(*first))
    await ClockCycles(dut.clk, gap)
    t2 = cocotb.start_soon(chan(*second))
    await t1
    await t2
    for _ in range(WAIT_CYCLES):
        if int(dut.s_axil_bvalid.value):
            break
        await RisingEdge(dut.clk)
    else:
        raise AssertionError(f"write {addr:#x}: no response (w_first={w_first}, gap={gap})")
    resp = int(dut.s_axil_bresp.value)
    await ClockCycles(dut.clk, 2)                            # B held while not ready
    assert int(dut.s_axil_bvalid.value) == 1 and int(dut.s_axil_bresp.value) == resp
    dut.s_axil_bready.value = 1
    await RisingEdge(dut.clk)
    dut.s_axil_bready.value = 0
    return resp


@cocotb.test()
async def decoder_aw_and_w_in_any_order(dut):
    """W may come before AW: the decoder must still route it by the AW address."""
    await start(dut)
    irq = hc.ABI.mreg("GLOBAL_CTRL").field("IRQ_EN").mask
    gc = hc.reg("GLOBAL_CTRL")
    want = 0
    # every set and clear is tried with W first, AW first and both together
    cases = [(True, 3, irq), (False, 3, 0), (False, 5, irq), (True, 7, 0), (True, 0, irq), (True, 2, 0)]
    for i, name in enumerate(hc.WINDOW):
        bit = 1 << list(hc.WINDOW).index(name)
        for w_first, gap, value in cases:
            assert await raw_write(dut, hc.WINDOW[name] + gc, value, w_first, gap) == 0
            want = (want | bit) if value else (want & ~bit)
            assert int(dut.irq_en.value) == want, (name, w_first, gap)
        await raw_write(dut, hc.WINDOW[name] + gc, irq, w_first=bool(i & 1), gap=2)
        want |= bit
        assert int(dut.irq_en.value) == want, name                # instances keep their own state
    for w_first, gap in ((True, 4), (False, 4)):
        assert await raw_write(dut, hc.UNMAPPED, 0, w_first, gap) == 3          # DECERR
        assert await raw_write(dut, hc.STATUS, 0, w_first, gap) == 2            # SLVERR
    assert int(dut.irq_en.value) == 0xF
