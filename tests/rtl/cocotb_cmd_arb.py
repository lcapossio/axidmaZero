# axidmaZero - cocotb tests for rtl/axidmaz_cmd_arb.v
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Command arbiter in front of one mover. N requesters offer random
commands and hold each until it is taken; a mover model takes commands
within its 2^CMD_LOG2 credits (a command counts until its result is taken,
docs/movers.md section 7; a credit retiring at an edge can take a command
at the same edge) and returns results in command order 0..8 clocks
after taking them, except that a JOIN command of a CHAIN requester holds
its result until the mover has taken that requester's next command (a DRE
chain whose last byte shares a beat with the next command); requesters hold their result READY
low at random, and issue a chain whole: after a JOIN command they keep
offering until a command without JOIN.

Checked every clock: commands reach the mover once each, unchanged, in the
order the arbiter took them; at most two are held in the arbiter, VALID
toward the mover while any is; a waiting command is taken whenever fewer
than two are held; the high class wins; each grant is the first waiting
requester of its class after that class's last grant (round robin), and a
waiting requester sees at most (its class size - 1) grants of its class
before its own, a chain counting as one; after a JOIN command of a CHAIN
requester only that requester is granted, whatever the classes, until its
command without JOIN, and other requesters' JOIN commands change nothing;
each result goes
only to the requester of the oldest outstanding command, whose READY is
the mover's; idle. reset_mid_traffic: resets with JOIN commands offered
leave no chain, command or result behind. full_rate: one command per
clock at saturation."""

import os
import random
from collections import deque

import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "model"))
from axidmazero_model.mover import load_mover  # noqa: E402

CW, RW = 160, 112
JOIN = 1 << load_mover().cmd.field("JOIN").lsb


def seed():
    return int(os.environ.get("AXDZ_SEED", "1"))


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for n in ("rq_cmd_valid", "rq_cmd_data", "rq_res_ready", "m_cmd_ready", "m_res_valid", "m_res_data"):
        getattr(dut, n).value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")


class Bench:
    def __init__(self, dut, rng):
        self.dut, self.rng = dut, rng
        self.n = int(dut.N.value)
        prio = int(dut.PRIO.value)
        self.credits = 1 << int(dut.CMD_LOG2.value)
        self.hi = [bool(prio >> i & 1) for i in range(self.n)]
        self.chain = [bool(int(dut.CHAIN.value) >> i & 1) for i in range(self.n)]
        self.size = {c: sum(1 for h in self.hi if h == c) for c in (True, False)}
        self.offer = [None] * self.n        # the command requester i shows
        self.held = deque()                 # (requester, command) taken here, not by the mover
        self.outst = deque()                # [requester, command, result, due, held] taken by the mover
        self.open = [False] * self.n        # requester i's last command taken had JOIN
        self.lock = None                    # the requester of an open chain
        self.wait = [0] * self.n            # same-class grants seen while waiting
        self.rr = {True: self.n - 1, False: self.n - 1}   # each class's last grant
        self.sent = [0] * self.n
        self.got = [0] * self.n
        self.mover_took = 0
        self.t = 0
        self.seen = {}
        self.knobs(p_valid=0.5, p_ready=0.7, p_res=0.7, dmax=8)

    def knobs(self, p_valid, p_ready, p_res, dmax, p_join=0.3):
        pv = p_valid if isinstance(p_valid, list) else [p_valid] * self.n
        pr = p_res if isinstance(p_res, list) else [p_res] * self.n
        self.p_valid, self.p_ready, self.p_res, self.dmax, self.p_join = pv, p_ready, pr, dmax, p_join

    def count(self, what):
        self.seen[what] = self.seen.get(what, 0) + 1

    async def reset(self):
        """Reset with JOIN commands offered (by the CHAIN requesters, if
        any); the command the arbiter would take then is withdrawn after
        it (its frontend was reset too), so a lock left by it would block
        the others."""
        d, rng = self.dut, self.rng
        self.offer = [rng.getrandbits(CW) | JOIN if c or not any(self.chain) else None for c in self.chain]
        d.rq_cmd_valid.value = sum(1 << i for i in range(self.n) if self.offer[i] is not None)
        d.rq_cmd_data.value = sum((c or 0) << (CW * i) for i, c in enumerate(self.offer))
        d.rq_res_ready.value = d.m_cmd_ready.value = d.m_res_valid.value = 0
        d.rst_n.value = 0
        await ClockCycles(d.clk, 2)
        await ReadOnly()
        rdy = int(d.rq_cmd_ready.value)
        await RisingEdge(d.clk)
        await Timer(1, unit="ns")
        d.rst_n.value = 1
        if rdy:
            v = rdy.bit_length() - 1
            self.offer[v] = None
            if self.chain[v] and self.n > 1:
                self.count("reset_lock")
        self.held.clear()
        self.outst.clear()
        self.open = [False] * self.n
        self.lock = None
        self.wait = [0] * self.n
        self.rr = {True: self.n - 1, False: self.n - 1}
        self.sent = [0] * self.n
        self.got = [0] * self.n

    async def clock(self, quiet=False):
        d, rng = self.dut, self.rng
        for i in range(self.n):
            # an open chain is owed: its requester keeps offering, and
            # closes it when quiet
            p = max(self.p_valid[i], 0.3) if self.open[i] else self.p_valid[i]
            if self.offer[i] is None and (self.open[i] or not quiet) and rng.random() < p:
                join = not quiet and rng.random() < self.p_join
                self.offer[i] = rng.getrandbits(CW) & ~JOIN | (JOIN if join else 0)
        vmask = sum(1 << i for i in range(self.n) if self.offer[i] is not None)
        d.rq_cmd_valid.value = vmask
        d.rq_cmd_data.value = sum((self.offer[i] or 0) << (CW * i) for i in range(self.n))
        res_rdy = [rng.random() < self.p_res[i] for i in range(self.n)]
        d.rq_res_ready.value = sum(1 << i for i in range(self.n) if res_rdy[i])
        # mover: a free credit, or the one a result retires at this edge
        # (the count never exceeds the credits)
        show = bool(self.outst) and self.outst[0][3] <= self.t and not self.outst[0][4]
        if self.outst and self.outst[0][3] <= self.t and self.outst[0][4]:
            self.count("join_hold")
        retiring = show and res_rdy[self.outst[0][0]]
        mready = (len(self.outst) < self.credits or retiring) and rng.random() < self.p_ready
        d.m_cmd_ready.value = int(mready)
        d.m_res_valid.value = int(show)
        d.m_res_data.value = self.outst[0][2] if show else rng.getrandbits(RW)
        await ReadOnly()
        rdy = int(d.rq_cmd_ready.value)
        rv = int(d.rq_res_valid.value)
        mrr = int(d.m_res_ready.value)
        mcv = int(d.m_cmd_valid.value)
        # commands
        assert rdy & ~vmask == 0, "READY to a requester with no command"
        assert rdy & (rdy - 1) == 0, "two commands taken at once"
        if self.lock is not None:
            assert rdy & ~(1 << self.lock) == 0, f"requester {rdy.bit_length() - 1} granted inside requester {self.lock}'s chain"
            if self.offer[self.lock] is None and vmask:
                self.count("chain_gap")
        offered = vmask if self.lock is None else vmask & (1 << self.lock)
        if offered and len(self.held) < 2:
            assert rdy, f"a waiting command not taken with {len(self.held)} held"
        if len(self.held) >= 2:
            assert not rdy, "a command taken with two held"
        assert mcv == (len(self.held) > 0), "mover VALID does not match the commands held"
        if mcv:
            assert int(d.m_cmd_data.value) == self.held[0][1], "command changed or out of order"
            if not mready:
                self.count("mover_stall")
        if len(self.held) == 2:
            self.count("skid")
        g = rdy.bit_length() - 1 if rdy else None
        if g is not None and self.lock is not None:
            self.count("chain")
            if not self.hi[g] and any(self.offer[i] is not None and self.hi[i] for i in range(self.n)):
                self.count("chain_over_hi")
        elif g is not None:
            if any(self.offer[i] is not None and self.hi[i] for i in range(self.n)):
                assert self.hi[g], "a low-class command taken while a high-class one waits"
                if any(self.offer[i] is not None and not self.hi[i] for i in range(self.n)):
                    self.count("hi_over_lo")
            # round robin: the first waiting requester of the class after
            # the class's last grant
            cls = self.hi[g]
            order = [(self.rr[cls] + k) % self.n for k in range(1, self.n + 1)]
            want = next(i for i in order if self.offer[i] is not None and self.hi[i] == cls)
            assert g == want, f"requester {g} granted, round robin gives {want}"
            if sum(1 for i in range(self.n) if self.offer[i] is not None and self.hi[i] == cls) > 1:
                self.count("rr_choice_" + ("hi" if cls else "lo"))
        # results
        if self.outst:
            h = self.outst[0][0]
            assert rv == ((1 << h) if show else 0), "result VALID not (only) at the oldest command's requester"
            assert mrr == int(res_rdy[h]), "result READY is not its requester's"
            if show:
                assert int(d.rq_res_data.value) == self.outst[0][2], "result data changed"
                ab = int(d.ADDR_BITS.value)
                c, r = self.outst[0][1], self.outst[0][2]
                want = ((c >> 96) & ((1 << ab) - 1)) + (r >> 80 & 0xFFFF_FFFF) & (1 << 64) - 1 if ab else 0
                assert int(d.rq_res_addr.value) == want, "result address is not ADDR + ERR_OFFSET"
                if not mrr:
                    self.count("res_stall")
        else:
            assert rv == 0, "result VALID with nothing outstanding"
        if len(self.outst) == self.credits:
            self.count("credits_full")
            if mready and mcv:
                self.count("full_turnover")     # a command taken as a result retires
        await RisingEdge(d.clk)
        self.t += 1
        if g is not None:
            for j in range(self.n):
                if j != g and self.offer[j] is not None and self.hi[j] == self.hi[g] and self.lock is None:
                    self.wait[j] += 1
                    assert self.wait[j] <= self.size[self.hi[j]] - 1, \
                        f"requester {j} passed over {self.wait[j]} times in its class"
            self.wait[g] = 0
            self.rr[self.hi[g]] = g
            self.open[g] = bool(self.offer[g] & JOIN)
            self.lock = g if self.open[g] and self.chain[g] else None
            if self.open[g] and not self.chain[g]:
                self.count("join_free")
            self.held.append((g, self.offer[g]))
            self.offer[g] = None
            self.sent[g] += 1
            self.count(f"grant_{g}")
        if mcv and mready:
            i, c = self.held.popleft()
            delay = rng.randint(0, self.dmax)
            for o in self.outst:
                o[4] = o[4] and o[0] != i           # the beat it shares has come
            self.outst.append([i, c, rng.getrandbits(RW), self.t + delay, bool(c & JOIN) and self.chain[i]])
            self.mover_took += 1
            if delay == 0:
                self.count("result_next")
        if show and mrr:
            self.got[self.outst.popleft()[0]] += 1
        await ReadOnly()
        assert int(d.idle.value) == int(not self.held and not self.outst), "idle"
        await Timer(1, unit="ns")

    async def drain(self, limit=5000):
        self.knobs(p_valid=0.0, p_ready=1.0, p_res=1.0, dmax=0, p_join=0.0)
        for _ in range(limit):
            if not self.held and not self.outst and all(o is None for o in self.offer):
                break
            await self.clock(quiet=True)
        assert not self.held and not self.outst and all(o is None for o in self.offer), "did not drain"
        assert self.sent == self.got, f"results {self.got} for commands {self.sent}"


@cocotb.test()
async def random_traffic(dut):
    await setup(dut)
    rng = random.Random(seed())
    b = Bench(dut, rng)
    for _ in range(14):
        b.knobs(p_valid=[rng.choice([0.05, 0.3, 0.7, 1.0]) for _ in range(b.n)],
                p_ready=rng.choice([0.2, 0.6, 1.0]),
                p_res=[rng.choice([0.1, 0.5, 1.0]) for _ in range(b.n)],
                dmax=rng.choice([0, 3, 8]), p_join=rng.choice([0.0, 0.2, 0.5]))
        for _ in range(1500):
            await b.clock()
    # the low class alone for several rotations (queue traffic is usually
    # present, so the random phases rarely leave it to itself)
    b.knobs(p_valid=[0.0 if h else rng.choice([0.7, 1.0]) for h in b.hi], p_ready=rng.choice([0.6, 1.0]),
            p_res=1.0, dmax=3)
    for _ in range(1500):
        await b.clock()
    # long low-class chains with gaps, the high class arriving now and then:
    # a chain keeps its grant over it
    b.knobs(p_valid=[0.2 / max(1, b.size[True]) if h else 0.6 for h in b.hi], p_ready=1.0, p_res=1.0, dmax=1,
            p_join=0.7)
    for _ in range(1500):
        await b.clock()
    await b.drain()
    need = [f"grant_{i}" for i in range(b.n)] + ["skid", "mover_stall", "result_next", "res_stall",
                                                  "credits_full", "full_turnover"]
    need += ["chain", "join_hold"] if any(b.chain) else []
    need += ["chain_gap"] if any(b.chain) and b.n > 1 else []
    need += ["join_free"] if not all(b.chain) else []
    need += ["rr_choice_" + ("hi" if c else "lo") for c in (True, False) if b.size[c] > 1]
    if b.size[True] and b.size[False]:
        need.append("hi_over_lo")
    if b.size[True] and any(c and not h for c, h in zip(b.chain, b.hi)):
        need.append("chain_over_hi")
    missing = [k for k in need if not b.seen.get(k)]
    dut._log.info(f"N {b.n} commands {sum(b.sent)} coverage {dict(sorted(b.seen.items()))}")
    assert not missing, f"not covered: {missing}"


@cocotb.test()
async def reset_mid_traffic(dut):
    """Resets in the middle of traffic and chains, JOIN commands offered
    through them: no chain, command or result survives a reset."""
    await setup(dut)
    rng = random.Random(seed() + 2)
    b = Bench(dut, rng)
    for _ in range(8):
        b.knobs(p_valid=rng.choice([0.3, 1.0]), p_ready=rng.choice([0.5, 1.0]), p_res=rng.choice([0.5, 1.0]),
                dmax=3, p_join=0.6)
        for _ in range(rng.randint(50, 400)):
            await b.clock()
        await b.reset()
        for _ in range(200):
            await b.clock()
    await b.drain()
    if any(b.chain) and b.n > 1:
        assert b.seen.get("reset_lock"), "no reset with a CHAIN requester's JOIN command taken"


@cocotb.test()
async def full_rate(dut):
    """Every requester always offering, the mover always ready, results
    taken at once: one command per clock."""
    await setup(dut)
    b = Bench(dut, random.Random(seed() + 1))
    b.knobs(p_valid=1.0, p_ready=1.0, p_res=1.0, dmax=0)
    for _ in range(20):
        await b.clock()
    t0, n0 = b.t, b.mover_took
    for _ in range(1000):
        await b.clock()
    rate = (b.mover_took - n0) / (b.t - t0)
    dut._log.info(f"N {b.n} commands per clock {rate:.3f}")
    assert rate == 1.0, f"commands per clock {rate:.3f}"
    await b.drain()
