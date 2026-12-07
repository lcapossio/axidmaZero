# axidmaZero - cocotb tests for rtl/axidmaz_cq_pub.v
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Packet CQ publication (docs/abi.md sections 8, 9, 11 and 12;
docs/movers.md sections 2, 5, 7 and 12). The bench plays four parts:

- the scheduler: completions in SQ order with random fields and gaps,
  in publication groups (TX packets of several entries, or single RX
  entries), and the fault boundary from what it has completed;
- the write mover's CONTROL side: commands taken at random, source bytes
  pulled at random, the memory written once a command's bytes are in,
  one result per command in order after a delay, SLVERR or a window
  violation now and then;
- software: reads the published CQ producer, checks the entries up to it
  and the status record in memory, consumes at random;
- the queue: the first fault with or without an SQ entry, a global reset
  (cancel), RESET; half the queues start their sequences a few rings
  below 2^32.

Every command field, every CQ entry and status record byte, the slot
rule (no unconsumed entry rewritten), the publication order (a status
write only after the CQ results it covers, one at a time, never
backwards, never inside a group), the published producer, the fault boundary, the faults of
failed writes and the busy flag are checked."""

import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "model"))
from axidmazero_model import load_abi  # noqa: E402
from axidmazero_model.mover import load_mover  # noqa: E402

ABI = load_abi()
MV = load_mover()
STATE = ABI.enums["qstate"]
ERRC = ABI.enums["errclass"]
M32 = (1 << 32) - 1
CLOCKS = 40_000
KIND_CQ, KIND_ST = 1, 2


def seed():
    return int(os.environ.get("AXDZ_SEED", "1"))


class Params:
    def __init__(self, dut):
        g = lambda n: int(getattr(dut, n).value)           # noqa: E731
        self.queue, self.qab = g("QUEUE"), g("Q_ADDR_BITS")
        self.dwb = 1 << g("MM_BYTES_LOG2")
        self.ring_log2_max = g("RING_LOG2_MAX")
        self.serial = bool(g("SERIAL_QUEUE"))
        self.cpl, self.bmax, self.out = 1 << g("CPL_LOG2"), 1 << g("BATCH_LOG2"), 1 << g("OUT_LOG2")


INPUTS = ("state", "q_reset", "cancel", "gen", "cfg_cq_base", "cfg_cq_log2", "cfg_status_addr", "cfg_epoch",
          "cfg_q_cache", "cfg_q_prot", "cfg_qos", "cq_consumer", "sq_consumer", "q_status", "cpl_valid",
          "cpl_cookie", "cpl_actual", "cpl_packet", "cpl_meta", "cpl_status", "cpl_last", "flt_valid",
          "flt_end", "cmd_ready", "src_ready", "res_valid", "res_data")


async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for n in INPUTS:
        getattr(dut, n).value = 0
    dut.state.value = STATE["DISABLED"]
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)
    await Timer(1, unit="ns")
    return Params(dut)


def rfield(name):
    return MV.result.field(name)


class Bench:
    def __init__(self, dut, p, rng):
        self.dut, self.p, self.rng = dut, p, rng
        self.seen = {}
        self.state = "DISABLED"
        self.gen_ = 0
        self.t = 0
        self.cmd_ready_p, self.src_p, self.cpl_p, self.eat_p = 0.7, 0.8, 0.5, 0.3
        self.fail_p = 0.01
        self.result_delay_max = 8
        self.fault_p = 0.0008           # the queue's first fault, per clock while RUNNING
        self.fault_on = None            # "ready"/"held": only on a clock where cpl_ready is high/low
        self.seq_fault_p = 0.5          # a fault with an SQ entry, else without one
        self.cancel_idle_p = 0.0001     # cancel per clock with no command on offer
        self.gmax = 1                   # publication groups of 1..gmax entries (1: RX)

    def count(self, what, n=1):
        self.seen[what] = self.seen.get(what, 0) + n

    # ------------------------------------------------------------------
    # queue lifetime: CONFIGURE ... RESET
    # ------------------------------------------------------------------
    def configure(self, log2=None):
        p, rng, d = self.p, self.rng, self.dut
        self.log2 = log2 or rng.choice([n for n in (4, 4, 5, 6, 8, 10, 16) if n <= p.ring_log2_max])
        self.ring_n = 1 << self.log2
        # half the lifetimes start one ring below the 32-bit wrap (a whole
        # ring: a queue reset starts at slot 0), on a small ring so that
        # the wrap is reached
        if log2 is None and rng.random() < 0.5:
            self.log2 = min(self.log2, 5)
            self.ring_n = 1 << self.log2
            self.s0 = (1 << 32) - self.ring_n
        else:
            self.s0 = 0
        lim = 1 << p.qab
        self.base = (lim - self.ring_n * 32) if rng.random() < 0.2 else \
            rng.randrange(0, (lim - self.ring_n * 32) // 64) * 64
        self.st_addr = rng.randrange(0, lim // 64) * 64
        self.epoch = rng.getrandbits(32)
        self.attr = (rng.getrandbits(4), rng.getrandbits(3), rng.getrandbits(4))
        for n in ("cq_accepted", "iss", "str", "cqd", "st_last", "cq_producer"):
            getattr(d, n).value = self.s0
        self.wrapped = False
        self.cpls = []                  # completions generated, by relative sequence
        self.glen = min(self.gmax, self.ring_n)
        self.g_left = 0                 # entries left in the group being generated
        self.ends = {0}                 # group ends (the sequence after a group's last entry)
        self.offered = 0                # completions the scheduler has shown (completed)
        self.acc = 0                    # accepted
        self.iss = 0                    # entries in CQ writes taken
        self.cq_ok = 0                  # entries whose CQ writes returned OKAY (results in order)
        self.streamed = 0               # entries whose bytes the mover took
        self.consumer = 0               # software's CQ consumer
        self.pub = 0                    # expected published producer
        self.mem = {}                   # slot -> relative sequence written there
        self.rec = None                 # last status record written
        self.cmds = []                  # taken commands still owed source bytes, in order
        self.results = []               # (due, word, cmd) in command order
        self.st_open = False            # a status write taken, its result not given
        self.last_rec_prod = 0
        self.faulted = False
        self.endq = None
        self.ended = False
        self.ended_next = False
        self.failq = []
        self.dropped = 0
        self.last_offer = 0
        self.last_busy = False
        self.sqc = self.rng.getrandbits(20)
        self.qst = self.rng.getrandbits(32)
        self.sqc_seen, self.qst_seen = {self.sqc}, {self.qst}
        self.producing = True
        d.cfg_cq_base.value, d.cfg_cq_log2.value, d.cfg_status_addr.value = self.base, self.log2, self.st_addr
        d.cfg_epoch.value = self.epoch
        d.cfg_q_cache.value, d.cfg_q_prot.value, d.cfg_qos.value = self.attr
        d.cq_consumer.value = self.s0
        d.sq_consumer.value, d.q_status.value = self.sqc, self.qst

    def rel(self, seq):
        return (seq - self.s0) & M32

    def completion(self, s):
        while len(self.cpls) <= s:
            r = self.rng
            if not self.g_left:
                self.g_left = r.randint(1, self.glen)
            self.g_left -= 1
            self.cpls.append({"COOKIE": r.getrandbits(32), "ACTUAL_BYTES": r.getrandbits(32),
                              "PACKET_BYTES": r.getrandbits(32), "METADATA": r.getrandbits(32),
                              "STATUS": r.getrandbits(16), "last": not self.g_left})
            if not self.g_left:
                self.ends.add(len(self.cpls))
        return self.cpls[s]

    def group_end(self, s):
        """The first group end at or after relative sequence s."""
        while True:
            if s in self.ends:
                return s
            self.completion(s)
            s += 1

    def open_group(self):
        """The accepted completions stop inside a group."""
        return self.acc not in self.ends

    def owed_to(self):
        return self.endq if self.faulted else self.acc

    def drop_mode(self):
        return self.ended or (self.faulted and self.acc == self.endq)

    # ------------------------------------------------------------------
    # mover side
    # ------------------------------------------------------------------
    def take_cmd(self, w):
        p = self.p
        f = lambda n: MV.cmd.field(n).get(w)                  # noqa: E731
        tag = f("TAG")
        kind = tag & 3
        exp = {"OP": MV.enums["op"]["MOVE"], "PORT": MV.enums["port"]["CONTROL"],
               "CLASS": MV.enums["class"]["QUEUE"], "OVERFETCH": 0, "JOIN": 0, "TRUNC": 0, "QUEUE": p.queue,
               "GEN": self.gen_, "CACHE": self.attr[0], "PROT": self.attr[1], "QOS": self.attr[2]}
        got = {k: f(k) for k in exp}
        assert got == exp, f"command {got} != {exp}"
        assert w >> 160 == 0
        if kind == KIND_CQ:
            n = f("LEN") // 32
            slot = (self.s0 + self.iss) % self.ring_n
            assert f("LEN") % 32 == 0 and 1 <= n <= p.bmax and slot + n <= self.ring_n, \
                f"CQ write of {f('LEN')} bytes at slot {slot}"
            if p.dwb == 64 and slot & 1:
                self.count("upper_slot")
            assert tag == (slot << 2) | KIND_CQ and f("ADDR") == self.base + slot * 32,                 f"CQ write TAG {tag:#x} ADDR {f('ADDR'):#x}, expected slot {slot} (ring {self.ring_n}, "                 f"{self.iss} issued, {self.acc} accepted, {self.cq_ok} written)"
            assert self.iss + n <= self.acc, "CQ write of entries never accepted"
            assert self.iss + n - self.consumer <= self.ring_n, "CQ write over an unconsumed entry"
            cmd = {"kind": KIND_CQ, "first": self.iss, "n": n, "len": 32 * n, "data": b""}
            self.iss += n
            self.count("cq_writes")
            if n > 1:
                self.count("cq_batched")
        else:
            assert kind == KIND_ST and tag == KIND_ST, f"TAG {tag:#x}"
            assert f("LEN") == 64 and f("ADDR") == self.st_addr
            assert not self.st_open, "a second status write before the first one's result"
            self.st_open = True
            cmd = {"kind": KIND_ST, "len": 64, "data": b"", "cq_ok": self.cq_ok,
                   "sqc": set(self.sqc_seen), "qst": set(self.qst_seen)}
            self.sqc_seen, self.qst_seen = {self.sqc}, {self.qst}
            self.count("st_writes")
        self.cmds.append(cmd)

    def took_beat(self, data, side):
        p = self.p
        assert self.cmds, "source bytes with no command taken"
        c = self.cmds[0]
        nb, end = side & 0x7F, (side >> 7) & 1
        assert nb == min(p.dwb, c["len"] - len(c["data"])) and side >> 8 == 0, f"beat sideband {side:#x}"
        c["data"] += data.to_bytes(p.dwb, "little")[:nb]
        if p.dwb == 64 and c["kind"] == KIND_CQ:
            self.count("pair_beat" if nb == 64 else "half_beat")
        last = len(c["data"]) == c["len"]
        assert end == int(last), "END not on the command's last beat"
        if not last:
            return
        self.cmds.pop(0)
        if c["kind"] == KIND_CQ:
            self.streamed += c["n"]
            for i in range(c["n"]):
                s = c["first"] + i
                e = ABI.pkt_cq.unpack(c["data"][32 * i: 32 * i + 32])
                exp = {k: v for k, v in self.completion(s).items() if k != "last"}
                exp.update(SQ_SEQ=(self.s0 + s) & M32, CQ_SEQ=(self.s0 + s) & M32, EPOCH=self.epoch)
                got = {k: e[k] for k in exp}
                assert got == exp, f"CQ entry {s}: {got} != {exp}"
                assert ABI.pkt_cq.pack(e) == c["data"][32 * i: 32 * i + 32], "reserved CQ bytes not 0"
        else:
            r = ABI.status_record.unpack(c["data"])
            assert ABI.status_record.pack(r) == c["data"], "reserved status bytes not 0"
            prod = self.rel(r["CQ_PRODUCER"])
            assert prod <= c["cq_ok"], f"status covers {prod} entries, {c['cq_ok']} CQ writes returned"
            assert prod in self.ends, f"status producer {prod} inside a group"
            assert prod > self.last_rec_prod, f"status record producer {prod} after {self.last_rec_prod}"
            assert r["SQ_CONSUMER"] in c["sqc"] and r["STATE"] in c["qst"] and r["EPOCH"] == self.epoch
            self.last_rec_prod = prod
            c["prod"] = prod
        k = self.rng.random()
        # status writes are fewer: they fail more often, so both classes are seen
        fp = self.fail_p * (3 if c["kind"] == KIND_ST else 1)
        fail = "WINDOW" if k < fp / 3 else "SLVERR" if k < fp else None
        word = rfield("QUEUE").put(self.p.queue) | rfield("GEN").put(self.gen_) | rfield("BYTES").put(c["len"])
        word |= rfield("TAG").put(KIND_ST if c["kind"] == KIND_ST else ((self.s0 + c["first"]) % self.ring_n) << 2
                                  | KIND_CQ)
        if fail == "WINDOW":
            word |= rfield("WINDOW").put(1)
        elif fail:
            word |= rfield("RESP").put(MV.enums["resp"]["SLVERR"])
        c["fail"] = fail
        # (a delay of 0 shows the result on the clock right after the last
        # beat's edge, the earliest the mover can give it; an older result
        # still waiting comes first)
        due = max([self.t + self.rng.randint(0, self.result_delay_max)] + [r[0] for r in self.results])
        c["t_last"] = self.t
        self.results.append((due, word, c))

    def result_given(self, c):
        """At the edge the result was taken: memory and expectations."""
        if c["fail"]:
            self.failq.append((c["kind"], c["fail"]))
            self.ended_next = True
            self.count(f"fail_{c['fail']}")
            if c["kind"] == KIND_ST:
                self.st_open = False
            return
        if c["kind"] == KIND_CQ:
            for i in range(c["n"]):
                s = c["first"] + i
                slot = (self.s0 + s) % self.ring_n
                old = self.mem.get(slot)
                assert old is None or old < self.consumer, f"slot {slot} of entry {old} rewritten before consumed"
                self.mem[slot] = s
            if not self.ended:
                assert c["first"] == self.cq_ok
                self.cq_ok += c["n"]
        else:
            self.st_open = False
            self.rec = c["prod"]
            self.pub = c["prod"]            # the register follows the record

    # ------------------------------------------------------------------
    async def clock(self, q_reset=0, cancel=0, flt=None, cpl=False):
        d, rng = self.dut, self.rng
        self.ended = self.ended or self.ended_next
        self.ended_next = False
        offer = int(d.cmd_valid.value)
        if offer and not self.last_offer:
            # (ended includes a cancel or failed result at the last edge,
            # the edge that made this offer)
            assert not self.ended, "a write issued after publication ended"
        self.last_offer = offer
        d.state.value = STATE[self.state]
        d.q_reset.value, d.cancel.value, d.gen.value = q_reset, cancel, self.gen_
        # software
        if rng.random() < 0.02:
            self.sqc = (self.sqc + rng.randint(1, 9)) & M32
            self.sqc_seen.add(self.sqc)
            d.sq_consumer.value = self.sqc
        if rng.random() < 0.01:
            self.qst = rng.getrandbits(32)
            self.qst_seen.add(self.qst)
            d.q_status.value = self.qst
        if self.pub != self.consumer and rng.random() < self.eat_p:
            self.eat()
        # scheduler
        # (after the end of traffic, only what the fault boundary still
        # owes, or the rest of a group it has started)
        fv = flt is not None
        noseq = flt == "noseq"
        if self.faulted:
            more = self.producing or (not self.ended and self.acc < self.endq)
        else:
            more = self.producing or (not self.ended and self.open_group())
        cv = more and (cpl or rng.random() < self.cpl_p) and not (fv and not noseq)
        d.cpl_valid.value = int(cv)
        if cv:
            c = self.completion(len(self.cpls) if self.drop_mode() else self.acc)
            d.cpl_cookie.value, d.cpl_actual.value = c["COOKIE"], c["ACTUAL_BYTES"]
            d.cpl_packet.value, d.cpl_meta.value, d.cpl_status.value = c["PACKET_BYTES"], c["METADATA"], c["STATUS"]
            d.cpl_last.value = int(c["last"])
            if not self.drop_mode():
                self.offered = max(self.offered, self.acc + 1)
        # the queue's first fault: the end of what is owed. Without an SQ
        # entry, the completed entries: those shown so far, a held one
        # included, to the end of their group (a packet completes whole).
        if noseq:
            fend = self.group_end(max(self.acc, self.offered))
        else:
            fend = flt
        d.flt_valid.value = int(fv)
        d.flt_end.value = ((self.s0 + fend) & M32) if fv else 0
        # mover
        ready = rng.random() < self.cmd_ready_p
        sr = bool(self.cmds) and rng.random() < self.src_p
        d.src_ready.value = int(sr)
        res = self.results.pop(0) if self.results and self.results[0][0] <= self.t else None
        if self.p.serial and (self.cmds or self.results):
            ready = False
        d.cmd_ready.value = int(ready)
        d.res_valid.value, d.res_data.value = int(res is not None), res[1] if res else 0
        if res and res[2]["kind"] == KIND_CQ and res[2]["t_last"] == self.t:
            self.count("result_next")           # shown on the clock right after the last beat
        await ReadOnly()
        cpl_hs = cv and int(d.cpl_ready.value)
        if cv and self.drop_mode():
            assert cpl_hs, "a completion held after publication ended or past the boundary"
        if cpl_hs and not self.drop_mode():
            assert self.acc - self.consumer < self.ring_n, "a completion accepted with no free CQ slot"
        cmd = int(d.cmd_data.value) if offer and ready else None
        beat = (int(d.src_data.value), int(d.src_beat.value)) if sr and int(d.src_valid.value) else None
        if int(d.src_valid.value):
            assert self.cmds, "source bytes offered with no command"
        await RisingEdge(d.clk)
        self.t += 1
        took = cpl_hs and not self.drop_mode()
        if cpl_hs:                              # before the fault of the same clock
            if took:
                self.acc += 1
                self.count("accepted")
            else:
                self.dropped += 1
                self.count("dropped")
        if fv and not self.faulted:
            self.faulted = True
            self.endq = fend
            self.count("fault_noseq" if noseq else "fault_seq")
            if noseq and took:
                self.count("fault_with_cpl")
            if noseq and cv and not cpl_hs and not self.ended:
                self.count("fault_held")       # a completed entry waiting for cpl_ready is owed
        if cancel:
            self.ended_next = True
            if took:
                self.count("cancel_with_cpl")
        if cmd is not None:
            self.take_cmd(cmd)
            if res is not None:
                self.count("command_with_result")
        if beat is not None:
            self.took_beat(*beat)
        if res is not None:
            self.result_given(res[2])
        await ReadOnly()
        if int(d.fault.value):
            assert self.failq, "a fault without a failed write"
            kind, fail = self.failq.pop(0)
            exp = "BOUNDS" if fail == "WINDOW" else "AXI_WR_STATUS" if kind == KIND_ST else "AXI_WR_CQ"
            assert ERRC.name_of(int(d.fault_class.value)) == exp
            assert q_reset or self.last_busy, "a fault after busy fell"
            assert q_reset or int(d.busy.value), "busy low while a fault is presented"
            self.count(f"fault_{exp}")
        busy = bool(int(d.busy.value))
        self.last_busy = busy
        if not q_reset:
            assert self.rel(int(d.cq_accepted.value)) == self.acc, "cq_accepted"
            assert self.rel(int(d.cq_producer.value)) == self.pub, \
                f"CQ producer {self.rel(int(d.cq_producer.value))}, expected {self.pub}"
            if not busy:
                assert not self.results and not self.cmds and not int(d.cmd_valid.value), \
                    "not busy with a write outstanding"
                # (internal: a completion still buffered would survive the
                # queue reset that may follow quiescence)
                assert int(d.u_cpl.occupied.value) == 0, "not busy with a completion buffered"
                assert self.ended or self.ended_next or self.owed_to() == self.pub, \
                    f"not busy with {self.owed_to() - self.pub} entries owed"
        if self.s0 and not self.wrapped and self.s0 + self.acc > M32:
            self.wrapped = True
            self.count("seq_wrap")
        await Timer(1, unit="ns")

    def eat(self):
        """Software: the status record and the entries up to the producer,
        then consume some."""
        assert self.rec == self.pub, "the register ahead of the status record"
        k = self.rng.randint(1, self.pub - self.consumer)
        for s in range(self.consumer, self.consumer + k):
            assert self.mem.get((self.s0 + s) % self.ring_n) == s, f"entry {s} published, not in memory"
        self.consumer += k
        self.dut.cq_consumer.value = (self.s0 + self.consumer) & M32
        self.count("consumed", k)

    def idle(self):
        return not self.cmds and not self.results and not int(self.dut.cmd_valid.value)

    async def settle(self, limit=6000):
        """Run until nothing is outstanding and nothing owed is unpublished
        (software keeps consuming)."""
        for _ in range(limit):
            if not int(self.dut.busy.value) and self.idle() and not self.ended_next:
                return
            await self.clock()
        raise AssertionError(f"still busy after {limit} clocks: acc {self.acc}, owed to {self.owed_to()}, "
                             f"published {self.pub}, ended {self.ended}")

    async def lifetime(self, clocks):
        rng = self.rng
        self.configure()
        self.state = "CONFIGURED"
        await self.clock()
        await self.clock()
        self.state = "RUNNING"
        for _ in range(clocks):
            if self.state == "RUNNING" and rng.random() < self.fault_p \
                    and (not self.fault_on or int(self.dut.cpl_ready.value) == (self.fault_on == "ready")):
                # the queue's first fault: with an SQ entry no older than
                # the accepted completions (its group's end), or without one
                self.state = "FAULT"
                if rng.random() < self.seq_fault_p and self.acc:
                    await self.clock(flt=self.group_end(self.acc + rng.randint(0, 6)))
                else:
                    # mostly with a completion
                    await self.clock(flt="noseq", cpl=bool(self.fault_on) or rng.random() < 0.8)
                if rng.random() < 0.3:
                    # a later pulse changes nothing
                    await self.clock(flt=self.acc + 50)
            elif self.state == "RUNNING" and rng.random() < (0.001 if int(self.dut.cmd_valid.value)
                                                             else self.cancel_idle_p):
                # (mostly with a command on offer: it is still taken and
                # needs its entries after the end)
                self.count("cancel")
                # (often with a completion taken on that clock)
                await self.clock(cancel=1, cpl=rng.random() < 0.5)
            else:
                await self.clock()
            if self.state == "FAULT" and rng.random() < 0.002:
                break
        self.producing = False
        if self.state == "RUNNING":
            self.state = "STOPPING"
        await self.settle()
        if not self.ended:
            assert self.pub == self.owed_to(), f"published {self.pub}, owed to {self.owed_to()}"
            if self.pub != self.consumer:
                self.eat()
        assert not self.failq, f"failed writes never reported: {self.failq}"
        self.state = "QUIESCENT" if self.state == "STOPPING" else self.state
        await self.clock()
        self.state = "DISABLED"
        await self.clock(q_reset=1)
        self.gen_ = (self.gen_ + 1) % 16
        assert int(self.dut.cq_producer.value) == 0 and int(self.dut.cq_accepted.value) == 0
        self.count("lifetimes")


@cocotb.test()
async def random_publish(dut):
    """Queue lifetimes with random completions, mover and software pace,
    failed writes, faults with and without an SQ entry, and cancels."""
    p = await setup(dut)
    b = Bench(dut, p, random.Random(seed()))
    while b.t < CLOCKS:
        b.cmd_ready_p, b.src_p = b.rng.choice([(0.7, 0.8), (1.0, 1.0), (0.3, 0.5)])
        b.cpl_p, b.eat_p = b.rng.choice([(0.5, 0.3), (0.9, 0.9), (0.2, 0.05), (0.9, 0.02), (0.9, 0.002)])
        b.fail_p = b.rng.choice([0.0, 0.002, 0.01, 0.05])
        b.gmax = b.rng.choice([1, 2, 4, 16, 64])
        b.producing = True
        await b.lifetime(b.rng.randint(500, 4000))
    dut._log.info(", ".join(f"{k} {v}" for k, v in sorted(b.seen.items())))
    for k in ("accepted", "consumed", "cq_writes", "st_writes", "dropped", "fault_seq", "fault_noseq",
              "cancel", "seq_wrap", "result_next") + (("cq_batched",) if p.bmax > 1 else ()):
        assert b.seen.get(k, 0) > 0, f"never seen: {k}"
    if p.dwb == 64:
        for k in ("upper_slot", "pair_beat", "half_beat"):
            assert b.seen.get(k, 0) > 0, f"never seen: {k}"
    if p.serial:
        assert b.seen.get("command_with_result", 0) > 0


@cocotb.test()
async def lone_failures(dut):
    """Completions one at a time and writes failing often, so a failed
    write is often the only thing outstanding: busy must stay high until
    the queue has seen the fault."""
    p = await setup(dut)
    b = Bench(dut, p, random.Random(seed() + 2))
    b.cmd_ready_p = b.src_p = 1.0
    b.cpl_p, b.eat_p = 0.01, 0.5
    for _ in range(40):
        b.fail_p = b.rng.choice([0.2, 0.5])
        b.gmax = b.rng.choice([1, 3])
        # idle cancels: a completion taken on the cancel clock is the only
        # thing left, busy must cover it
        b.cancel_idle_p = 0.003
        b.producing = True
        await b.lifetime(b.rng.randint(200, 600))
    for k in ("fail_SLVERR", "fail_WINDOW", "fault_AXI_WR_CQ", "fault_AXI_WR_STATUS", "fault_BOUNDS",
              "cancel_with_cpl"):
        assert b.seen.get(k, 0) > 0, f"never seen: {k}"


@cocotb.test()
async def fault_meets_completion(dut):
    """Early faults without an SQ entry and no failed writes, on a clock
    where a completion is accepted (it is owed) or where one waits for
    cpl_ready under backpressure (it is completed, so owed too)."""
    p = await setup(dut)
    b = Bench(dut, p, random.Random(seed() + 3))
    b.fail_p, b.fault_p = 0.0, 0.01
    b.seq_fault_p = 0.0
    for _ in range(40):
        # cpl_ready depends on registers only, so the bench can pick the clock
        b.fault_on = b.rng.choice(["ready", "held"])
        if b.fault_on == "ready":
            b.cmd_ready_p = b.src_p = 1.0
            b.cpl_p, b.eat_p = 0.9, 0.9
        else:                           # a slow mover fills the buffer
            b.cmd_ready_p, b.src_p = 0.2, 0.5
            b.cpl_p, b.eat_p = 0.9, 0.3
        b.gmax = b.rng.choice([1, 4])
        b.producing = True
        await b.lifetime(b.rng.randint(100, 300))
    for k in ("fault_with_cpl", "fault_held"):
        assert b.seen.get(k, 0) > 0, f"never seen: {k}"


@cocotb.test()
async def full_rate(dut):
    """No errors, mover always ready, software consumes at once:
    completions flow at the bus rate less the status writes. With writes
    of fewer than 4 entries the command and status overhead rules, and
    only progress is required."""
    p = await setup(dut)
    b = Bench(dut, p, random.Random(seed() + 1))
    b.cmd_ready_p = b.src_p = b.cpl_p = b.eat_p = 1.0
    b.fail_p = 0.0
    b.result_delay_max = 0
    b.configure(log2=p.ring_log2_max)   # enough slots for the rate test
    b.state = "CONFIGURED"
    await b.clock()
    b.state = "RUNNING"
    start = None
    for _ in range(3000):
        await b.clock()
        if start is None and b.streamed:
            start = (b.t, b.streamed)
    # entries whose bytes went to the mover, not accepted ones: the
    # completion buffer would hide a slow side (publication itself lags
    # by the writes outstanding)
    rate = (b.streamed - start[1]) / (b.t - start[0])
    entry_rate = min(p.dwb, 32) / 32   # at most one completion arrives per clock
    dut._log.info(f"{b.streamed} entries written, {b.pub} published, {rate:.3f} entries per clock (limit: {entry_rate:.3f}), "
                  f"{b.seen.get('cq_writes', 0)} CQ writes, {b.seen.get('st_writes', 0)} status writes")
    assert rate >= (0.75 if p.bmax >= 4 else 0.25) * entry_rate, "the publisher does not keep up"
