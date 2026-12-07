# SPDX-License-Identifier: Apache-2.0
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
"""Aligned queue bursts, AXI stalls, error aggregation, and lane arbitration."""

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, FallingEdge, RisingEdge, Timer

from axidmazero_model.mover import load_mover


@cocotb.test()
async def aligned_bursts(dut):
    rng = random.Random(86)
    write = int(dut.WRITE.value)
    mover = load_mover()

    def cmd(addr, length, tag):
        return mover.cmd.pack({
            "OP": mover.enums["op"]["MOVE"],
            "PORT": mover.enums["port"]["CONTROL"],
            "ADDR": addr, "LEN": length, "TAG": tag,
            "CACHE": 2, "PROT": 4, "QOS": 7,
        })

    dut.rst_n.value = 0
    for signal in (dut.cmd_valid, dut.axready, dut.step, dut.rresp, dut.rlast, dut.bvalid, dut.bresp):
        signal.value = 0
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1

    # Both queues request together. TX keeps a second command pending while
    # the first crosses 4 KiB, encounters errors, and drains its final record.
    offers = [[cmd(0xFFE0, 128, 1), cmd(0xA020, 32, 3)], [cmd(0x8020, 32, 2)]]
    grants = [1, 2, 1]
    bursts = [(0xFFE0, 8, 1), (0x10000, 16, 2), (0x10040, 8, 3), (0x8020, 8, 0), (0xA020, 8, 0)]
    results = [(1, 2, 1), (2, 0, 2), (1, 0, 3)]
    command = burst = beat = 0
    address_taken = False
    for _ in range(500):
        await FallingEdge(dut.clk)
        if not results:
            assert int(dut.idle.value) and burst == len(bursts)
            return
        dut.cmd_valid.value = sum(bool(lane) << i for i, lane in enumerate(offers))
        dut.cmd_tx.value = offers[0][0] if offers[0] else 0
        dut.cmd_rx.value = offers[1][0] if offers[1] else 0
        addr, count, resp = bursts[min(burst, len(bursts) - 1)]
        # The write slave accepts W first, and gates AWREADY on W progress.
        ready = (not write or beat >= 3) and rng.randrange(3) != 0
        dut.axready.value = ready
        lane = int(dut.lane.value)
        if lane:
            assert lane == results[0][0]
            assert write or address_taken
            assert int(dut.last.value) == (beat == count - 1)
        step = bool(lane) and rng.randrange(3) != 0
        dut.step.value = step
        dut.rlast.value = beat == count - 1
        dut.rresp.value = resp if beat == 1 else 0
        bvalid = write and address_taken and beat == count and rng.randrange(3) != 0
        dut.bvalid.value = bvalid
        dut.bresp.value = resp

        await Timer(1, unit="ns")
        if grant := int(dut.cmd_ready.value):
            assert grant == grants[command]
            offers[grant - 1].pop(0)
            command += 1
        if int(dut.axvalid.value):
            assert not address_taken
            assert int(dut.axaddr.value) == addr and int(dut.axlen.value) + 1 == count
            assert (int(dut.axcache.value), int(dut.axprot.value), int(dut.axqos.value)) == (2, 4, 7)
            address_taken = ready
        if step:
            beat += 1
        if write and bvalid:
            assert int(dut.bready.value)
        if bvalid or (not write and step and beat == count):
            assert address_taken and beat == count
            burst += 1
            beat = 0
            address_taken = False
        if owner := int(dut.res_valid.value):
            assert (owner, int(dut.res_resp.value), int(dut.res_kind.value)) == results.pop(0)
            assert burst in (3, 4, 5)
        await RisingEdge(dut.clk)
    assert False, "queue commands did not drain"
