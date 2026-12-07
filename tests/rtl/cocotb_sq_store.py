# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

"""Shared SQ RAM retains order through contention and simultaneous pops."""

from collections import deque
import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import FallingEdge, RisingEdge, Timer


@cocotb.test()
async def both_queues(dut):
    depth = 1 << int(dut.DEPTH_LOG2.value)
    pending = [deque(), deque()]
    rng = random.Random(921)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    dut.rst_n.value = 0
    dut.push.value = dut.pop.value = dut.din.value = 0
    await RisingEdge(dut.clk)
    await FallingEdge(dut.clk)
    dut.rst_n.value = 1

    async def step(push, take):
        await FallingEdge(dut.clk)
        valid = int(dut.valid.value)
        assert int(dut.full.value) == sum((len(pending[q]) == depth) << q for q in (0, 1))
        for q in (0, 1):
            if valid & (1 << q):
                assert pending[q]
                assert int(dut.dout.value[139*q + 138:139*q]) == pending[q][0]
        pop = valid & take
        if push is not None:
            assert len(pending[push]) < depth
            data = rng.getrandbits(139)
            dut.din.value = data
            dut.push.value = 1 << push
            pending[push].append(data)
        else:
            dut.push.value = 0
        dut.pop.value = pop
        for q in (0, 1):
            if pop & (1 << q):
                pending[q].popleft()
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
        return pop

    for n in range(2 * depth):
        await step(n % 2, 0)
    assert await step(None, 3) == 3
    both = 1
    for _ in range(2000):
        writable = [q for q in (0, 1) if len(pending[q]) < depth]
        push = rng.choice(writable) if writable and rng.random() < 0.75 else None
        both += (await step(push, rng.randrange(4))) == 3
    for _ in range(2 * depth + 3):
        await step(None, 3)
    assert not any(pending) and int(dut.valid.value) == 0
    assert both > 10
