# axidmaZero - cocotb tests for rtl/axidmaz_sq_fetch.v
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Packet SQ fetch (docs/abi.md sections 8, 9 and 12; docs/movers.md
sections 2, 3, 7 and 12). The bench plays three parts:

- software: entries written into a ring in memory, then the producer
  doorbell, never into a slot the fetch consumer has not passed;
- the read mover's CONTROL side: commands taken at random, dense beats
  in command order with gaps, ERR per beat (movers.md section 4): from
  a failing beat on, any later beat may carry it or not (a window
  violation marks all of them), one result per command after its last
  beat;
- the queue and the scheduler: STOP, ENABLE, RESET, a fault elsewhere
  (cancel), entries and units taken at random.

Every command field and slot, every buffered entry with its class
(desc.validate_pkt_sq, in SQ order, the packet state cleared where the
queue reached QUIESCENT), the unit counts, the fetch consumer, the busy
and tail_open flags and the faults are checked. Outside RUNNING the bench
takes the entries of a packet cut by STOP (no unit) only once tail_open
sealed the buffer, as the scheduler does; nothing may come after that."""

import os
import random
import sys
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "model"))
sys.path.insert(0, str(Path(__file__).resolve().parent))
from axidmazero_model import load_abi  # noqa: E402
from axidmazero_model.desc import Build, GatherState, validate_pkt_sq  # noqa: E402
from axidmazero_model.mover import load_mover  # noqa: E402
from cocotb_desc_check import EOP, NOTIFY, PKT, SOP, Cfg, Gen, pack  # noqa: E402

ABI = load_abi()
MV = load_mover()
QTYPE = ABI.enums["qtype"]
STATE = ABI.enums["qstate"]
ERRC = ABI.enums["errclass"]
M32 = (1 << 32) - 1
CLOCKS = 40_000


def seed():
    return int(os.environ.get("AXDZ_SEED", "1"))


class Params:
    def __init__(self, dut):
        g = lambda n: int(getattr(dut, n).value)           # noqa: E731
        self.qtype = QTYPE.name_of(g("QTYPE"))
        self.tx = self.qtype == "PKT_TX"
        self.queue, self.qab, self.pa = g("QUEUE"), g("Q_ADDR_BITS"), g("P_ADDR_BITS")
        self.dwb = self.mmb = 1 << g("MM_BYTES_LOG2")
        self.max_len, self.max_gather = g("MAX_LEN"), g("MAX_GATHER")
        self.log2_max, self.dre = g("RING_LOG2_MAX"), g("DRE")
        self.depth, self.fmax = 1 << g("ENT_LOG2"), 1 << g("FETCH_LOG2")
        caps = {"DRE"} if self.dre else set()
        if self.max_gather > 1:
            caps.add("TX_GATHER")
        if g("META"):
            caps.add("TX_METADATA")
        self.build = Build(caps=frozenset(caps), max_len=self.max_len, p_addr_bits=self.pa,
                           mm_bytes=self.mmb, max_gather=self.max_gather)


INPUTS = ("state", "q_reset", "cancel", "g_cancel", "gen", "cfg_sq_base", "cfg_sq_log2", "cfg_cq_log2", "cfg_max_packet",
          "cfg_rx_policy", "cfg_rx_offset", "cfg_q_cache", "cfg_q_prot", "cfg_qos", "sq_producer", "cmd_ready",
          "beat_valid", "beat_data", "beat_side", "res_valid", "res_data", "ent_ready", "unit_ready")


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
        self.cmd_ready_p = 0.7
        self.beat_p = 0.8
        self.take_p = 0.5
        self.fail_p = 0.04
        self.fail_plan = []             # failures of the next commands, before the random ones
        self.res_delay = None           # clocks after a command's last beat to its result (else random)
        self.res_same = False           # a result on the clock of its command's last beat, when in order
        self.same_sent = False

    def count(self, what, n=1):
        self.seen[what] = self.seen.get(what, 0) + n

    # ------------------------------------------------------------------
    # queue lifetime: CONFIGURE ... RESET
    # ------------------------------------------------------------------
    def configure(self):
        p, rng, d = self.p, self.rng, self.dut
        self.cfg = Cfg(p, rng)
        self.ring_n = 1 << self.cfg.sq_log2
        lim = 1 << p.qab
        nbytes = self.ring_n * 32
        self.base = (lim - nbytes) if rng.random() < 0.2 else rng.randrange(0, (lim - nbytes) // 64) * 64
        self.attr = (rng.getrandbits(4), rng.getrandbits(3), rng.getrandbits(4))
        self.mem = {}                   # slot -> (sequence, entry)
        self.entries = []               # published entries, by sequence
        self.classes = []               # model class of each, judged in SQ order
        self.g = GatherState()
        self.clears = set()             # sequences where the packet state starts over
        self.producer = 0
        self.req = 0                    # next sequence a command must ask for
        self.cmds = []                  # [first sequence, entries, failure] in command order
        self.beats = []                 # beats still to send, in order
        self.results = []               # (clock due, result word)
        self.arrived = 0                # entries fully sent, before the first ERR
        self.err_from = None            # first entry with ERR beats
        self.err_kind = None            # its command's failure
        self.popped = 0
        self.ucur, self.urun = 0, 0     # next unit's first sequence, entries counted so far
        self.unit_left = 0              # TX: entries still to take of the unit taken
        self.orphans = 0                # TX: entries taken outside RUNNING with no unit shown
        self.faults = []
        self.failq = []                 # kinds of failed results sent, not yet reported
        self.cancelled = False
        self.dead = False               # a failed result or a cancel took effect: buffer discarded
        self.fault_next = 0             # a fault was reported: clocks until the queue shows FAULT
        self.dead_next = False
        self.last_offer, self.last_state, self.last_stop = 0, self.state, False
        self.gen = Gen(p, rng)
        self.gen.clean = rng.random() < 0.7         # most queues stream; the rest meet rejections
        self.fail_p = 0.005 if self.gen.clean else 0.04
        self.res_p = 1.0
        if rng.random() < 0.1:
            self.fail_p, self.res_p = 0.4, 0.3      # results held, then back to back
        # half the queues start their sequences a few rings below 2^32, so
        # the fetch, the consumer and fault sequences cross the wrap; a
        # multiple of the ring keeps slot 0 at the base
        self.s0 = (1 << 32) - self.ring_n * rng.randint(1, 3) if rng.random() < 0.5 else 0
        d.fetch_seq.value = self.s0
        d.sq_consumer.value = self.s0
        self.wrapped = False
        self.dead_wait = 0              # clocks until a failed result's discard is known
        self.seq_fault = False          # a fault with an SQ entry was reported
        self.last_busy = False
        self.last_res_fail = False
        self.seal = None                # sq_consumer when tail_open fell outside RUNNING
        d.cfg_sq_base.value, d.cfg_sq_log2.value, d.cfg_cq_log2.value = self.base, self.cfg.sq_log2, self.cfg.cq_log2
        d.cfg_max_packet.value, d.cfg_rx_policy.value = self.cfg.max_packet, self.cfg.rx_spill
        d.cfg_rx_offset.value = self.cfg.rx_offset
        d.cfg_q_cache.value, d.cfg_q_prot.value, d.cfg_qos.value = self.attr
        d.sq_producer.value = self.s0

    def judge(self, seq):
        """The model's class of entry seq, judged in SQ order."""
        while len(self.classes) <= seq:
            s = len(self.classes)
            if s in self.clears:
                self.g = GatherState()
            e = self.entries[s]
            self.classes.append(validate_pkt_sq(
                e, self.p.qtype, self.p.build, max_packet=self.cfg.max_packet, gather=self.g,
                sq_entries=self.ring_n, rx_spill=bool(self.cfg.rx_spill), cq_entries=1 << self.cfg.cq_log2,
                rx_offset=self.cfg.rx_offset))
        return self.classes[seq]

    def first_reject(self, upto):
        """The first rejected sequence before upto, if any."""
        return next((s for s in range(upto) if self.judge(s) != "NONE"), None)

    def end(self):
        """First sequence the fetcher may never buffer: past a rejected
        entry, or from the first entry with ERR beats."""
        upto = self.arrived if self.err_from is None else self.err_from
        r = self.first_reject(upto)
        return upto if r is None else r + 1

    def publish(self):
        """Software writes entries into free slots, then rings the doorbell."""
        consumer = self.rel(int(self.dut.sq_consumer.value))
        free = self.ring_n - ((self.producer - consumer) & M32)
        if free <= 0:
            return
        for _ in range(self.rng.randint(1, min(free, 12))):
            self.put(self.gen.entry(self.cfg))

    def put(self, e):
        """Write one entry into the next slot and ring the doorbell."""
        self.mem[self.producer % self.ring_n] = (self.producer, e)
        self.entries.append(e)
        self.producer += 1
        self.count("published")
        self.dut.sq_producer.value = (self.s0 + self.producer) & M32
        if self.s0 and not self.wrapped and self.s0 + self.producer > M32:
            self.wrapped = True
            self.count("seq_wrap")

    def rel(self, seq):
        """A sequence read from the DUT, relative to the queue's start."""
        return (seq - self.s0) & M32

    # ------------------------------------------------------------------
    # mover side
    # ------------------------------------------------------------------
    def take_cmd(self, w):
        p = self.p
        f = lambda n: MV.cmd.field(n).get(w)                  # noqa: E731
        n = f("LEN") // 32
        slot = self.req % self.ring_n
        exp = {"OP": MV.enums["op"]["MOVE"], "PORT": MV.enums["port"]["CONTROL"],
               "CLASS": MV.enums["class"]["QUEUE"], "OVERFETCH": 0, "JOIN": 0, "TRUNC": 0, "QUEUE": p.queue,
               "GEN": self.gen_, "TAG": slot << 2, "CACHE": self.attr[0], "PROT": self.attr[1],
               "QOS": self.attr[2], "ADDR": self.base + slot * 32}
        got = {k: f(k) for k in exp}
        assert got == exp, f"command {got} != {exp}"
        assert f("LEN") % 32 == 0 and 1 <= n <= p.fmax and slot + n <= self.ring_n, \
            f"command of {f('LEN')} bytes at slot {slot}"
        assert self.producer - self.req >= n, "fetch past the producer"
        if not self.faults and not self.cancelled:
            held = self.req - self.popped
            assert held + n <= p.depth, f"fetch of {n} with {held} entries held: no room reserved"
        k = self.rng.random()
        fail = ("WINDOW", 0) if k < self.fail_p / 3 else ("SLVERR", self.rng.randrange(n)) if k < self.fail_p else None
        if self.res_p < 1 and self.cmds and self.cmds[-1][2] is not None and fail is None:
            fail = ("SLVERR", self.rng.randrange(n))        # failures in a row, results held together
        if self.fail_plan:
            fail = self.fail_plan.pop(0)
        self.cmds.append((self.req, n, fail))
        kb = 256 // (8 * p.dwb)
        for i in range(n):
            s = self.req + i
            si = s % self.ring_n
            assert self.mem.get(si, (None,))[0] == s, \
                f"slot {si} read for entry {s} holds entry {self.mem.get(si, (None,))[0]}: software rewrote it"
            data = pack(self.mem[si][1])
            if fail is None or (fail[0] != "WINDOW" and i < fail[1]):
                errs = [False] * kb
            elif fail[0] == "WINDOW":
                errs = [True] * kb
            elif i == fail[1]:                  # the first failing beat, then any
                b0 = self.rng.randrange(kb)
                errs = [b == b0 or (b > b0 and self.rng.random() < 0.5) for b in range(kb)]
            else:
                errs = [self.rng.random() < 0.5 for _ in range(kb)]
            for b in range(kb):
                last = i == n - 1 and b == kb - 1
                side = (p.dwb & 0x7F) | (int(last) << 7) | (int(errs[b]) << 8) | ((slot << 2) << 16)
                part = (data >> (8 * p.dwb * b)) & ((1 << (8 * p.dwb)) - 1)
                self.beats.append((part, side, s, any(errs), b == kb - 1, last))
        self.req += n
        self.count("fetches")
        if fail:
            self.count(f"fail_{fail[0]}")

    def sent(self, beat):
        _, _, s, err, entry_last, cmd_last = beat
        if entry_last:
            if err and self.err_from is None:
                self.err_from, self.err_kind = s, next(c[2][0] for c in self.cmds if c[0] <= s < c[0] + c[1])
            if self.err_from is None:
                assert s == self.arrived
                self.arrived += 1
        if cmd_last:
            word, fail = self.result_word()
            self.cmds.pop(0)
            if self.same_sent:
                self.same_sent = False                       # its result went with this beat
                return
            due = self.t + (self.rng.randint(1, 6) if self.res_delay is None else self.res_delay)
            self.results.append((due, word, fail and fail[0]))

    def result_word(self):
        """The result of the oldest command."""
        first, n, fail = self.cmds[0]
        word = rfield("QUEUE").put(self.p.queue) | rfield("GEN").put(self.gen_) \
            | rfield("TAG").put((first % self.ring_n) << 2) | rfield("BYTES").put(n * 32)
        if fail is not None and fail[0] == "WINDOW":
            word |= rfield("WINDOW").put(1)                    # no AXI transaction: RESP OKAY
        elif fail is not None:
            word |= rfield("RESP").put(MV.enums["resp"]["SLVERR"]) | rfield("ERR_OFFSET").put(fail[1] * 32)
        return word, fail

    # ------------------------------------------------------------------
    # scheduler side
    # ------------------------------------------------------------------
    def took_entry(self, got):
        s = self.popped
        assert s < self.end(), f"entry {s} buffered past the end ({self.end()})"
        e = self.entries[s]
        cls = self.judge(s)
        c = e["CONTROL"]
        exp = {"addr": e["SRC_ADDR" if self.p.tx else "DST_ADDR"] & ((1 << self.p.pa) - 1), "len": e["LENGTH"],
               "cookie": e["COOKIE"],
               "meta": e["METADATA"] if not self.p.tx or "TX_METADATA" in self.p.build.caps else 0,
               "sop": int(bool(c & SOP)), "eop": int(bool(c & EOP)),
               "notify": int(bool(c & NOTIFY)), "class": ERRC[cls]}
        assert got == exp, f"entry {s}: {got} != {exp}"
        self.popped += 1
        self.count("entries")
        if self.p.tx and self.unit_left:
            self.unit_left -= 1
        elif self.p.tx:
            assert s == self.ucur + self.orphans, f"entry {s} retired as cut by STOP before the unit at {self.ucur}"
            assert not got["eop"] and cls == "NONE", f"entry {s} retired as cut by STOP ends a unit"
            self.orphans += 1
            self.count("orphans")
        if cls != "NONE":
            self.count("rejected_taken")

    def took_unit(self, segs):
        """The next unit: entries up to EOP or a rejected entry; the count
        starts over where the packet state was cleared."""
        s, run = self.ucur, self.urun
        while True:
            assert s < self.end(), (f"unit of {segs} entries past the end ({self.end()}): arrived {self.arrived}, "
                                    f"ERR from {self.err_from}, taken {self.popped}, faults {self.faults}, "
                                    f"cancelled {self.cancelled}, state {self.state}")
            if s in self.clears:
                run = 0
            run += 1
            if self.entries[s]["CONTROL"] & EOP or self.judge(s) != "NONE":
                break
            s += 1
        assert segs == run, f"unit ending at entry {s}: {segs} entries, expected {run}"
        assert not self.orphans, "a unit after entries retired as cut by STOP"
        assert not self.unit_left, "a unit taken before the last one's entries"
        self.unit_left = segs
        self.ucur, self.urun = s + 1, 0
        self.count("units")

    def faulted(self, cls, has_seq, fseq):
        name = ERRC.name_of(cls)
        first = not self.faults
        self.faults.append(name)
        self.count(f"fault_{name}")
        if has_seq:
            fseq = self.rel(fseq)
            self.seq_fault = True
            r = self.first_reject(self.arrived if self.err_from is None else self.err_from)
            assert r == fseq and name == self.judge(r), f"fault {name} at entry {fseq}, expected entry {r}"
        else:
            # each failed fetch is reported once, in result order; the first
            # holds the first entry with ERR beats
            assert self.failq, f"fault {name} without a failed fetch"
            kind = self.failq.pop(0)
            assert name == ("BOUNDS" if kind == "WINDOW" else "AXI_RD_SQ"), f"fault {name} for {kind}"
            assert self.err_from is not None
        if first:
            # the queue block registers the fault: the fetcher sees RUNNING
            # (or STOPPING) for one more edge, then FAULT
            self.fault_next = 2

    # ------------------------------------------------------------------
    async def clock(self, q_reset=0, cancel=0, take=True):
        d, rng = self.dut, self.rng
        if self.fault_next:
            self.fault_next -= 1
            if not self.fault_next and self.state in ("RUNNING", "STOPPING"):
                self.state = "FAULT"
        self.dead = self.dead or self.dead_next
        offer = int(d.cmd_valid.value)
        if offer and not self.last_offer:
            # a new command was issued at the last edge: from RUNNING, and
            # not after a fault or a discard known before that edge
            assert self.last_state == "RUNNING", f"fetch issued in {self.last_state}"
            assert not self.last_stop, "fetch issued after a fault or a discard"
        self.last_offer, self.last_state = offer, self.state
        self.last_stop = bool(self.faults) or self.dead
        if self.dead:
            assert not int(d.ent_valid.value) and not int(d.unit_valid.value), "entries shown after the discard"
        d.state.value = STATE[self.state]
        if self.state == "RUNNING" or q_reset:
            self.seal = None
        d.q_reset.value, d.cancel.value, d.gen.value = q_reset, cancel, self.gen_
        ready = rng.random() < self.cmd_ready_p
        d.cmd_ready.value = int(ready)
        beat = self.beats.pop(0) if self.beats and rng.random() < self.beat_p else None
        d.beat_valid.value = int(beat is not None)
        d.beat_data.value, d.beat_side.value = (beat[0], beat[1]) if beat else (0, 0)
        res = (self.results.pop(0) if self.results and self.results[0][0] <= self.t and rng.random() < self.res_p
               else None)
        if beat is not None and beat[5] and self.res_same and res is None and not self.results:
            word, fail = self.result_word()
            res, self.same_sent = (self.t, word, fail and fail[0]), True
            self.count("res_same_edge")
        d.res_valid.value, d.res_data.value = int(res is not None), res[1] if res else 0
        if res and res[2]:
            # discards the buffer unless a rejection was buffered by this
            # edge, which is known from its fault a clock later
            self.failq.append(res[2])
            self.dead_wait = 2
            if self.last_res_fail:
                self.count("fail_adjacent")
        self.last_res_fail = bool(res and res[2])
        if cancel:
            self.dead_next = True
        # TX: a unit is taken no later than its first entry and after the
        # last entry of the one before; outside RUNNING the entries of a cut
        # packet are taken while no unit is shown
        go = take and not self.cancelled
        ue, uu = go and rng.random() < self.take_p, go and rng.random() < self.take_p
        uv, ev = int(d.unit_valid.value), int(d.ent_valid.value)
        utake = uu and (self.unit_left == 0 or (self.unit_left == 1 and ue and ev))
        etake = ue and (not self.p.tx or self.unit_left > 0 or (uv and utake)
                        or (self.seal is not None and not uv))
        d.ent_ready.value, d.unit_ready.value = int(etake), int(utake)
        await ReadOnly()
        assert int(d.beat_ready.value) == 1, "CONTROL beats must always be taken"
        if self.seal is None and self.state != "RUNNING" and not q_reset and not int(d.tail_open.value):
            self.seal = int(d.sq_consumer.value)    # a scheduler may seal on this clock
        ent = self.read_entry() if int(d.ent_valid.value) and etake else None
        unit = int(d.unit_segs.value) if int(d.unit_valid.value) and utake else None
        cmd = int(d.cmd_data.value) if offer and ready else None
        await RisingEdge(d.clk)
        self.t += 1
        if cmd is not None:
            # issued in RUNNING; one on offer may still be taken after STOP or a fault
            assert self.state in ("RUNNING", "STOPPING", "FAULT"), f"fetch taken in {self.state}"
            self.take_cmd(cmd)
        if beat is not None:
            self.sent(beat)
        if unit is not None and self.unit_left == 0:
            self.took_unit(unit)
            unit = None
        if ent is not None:
            self.took_entry(ent)
        if unit is not None:
            self.took_unit(unit)
        await ReadOnly()
        if int(d.fault.value):
            # the queue samples busy and the fault at the same edge: a fault
            # must not come after busy fell, or the queue goes QUIESCENT first
            assert q_reset or self.last_busy, "a fault after busy fell"
            # nor fall while the fault is presented: a top that registers
            # the fault would see quiescence first
            assert q_reset or int(d.busy.value), "busy low while a fault is presented"
            self.faulted(int(d.fault_class.value), int(d.fault_has_seq.value), int(d.fault_seq.value))
        tail = int(d.tail_open.value)
        assert not tail or int(d.busy.value), "tail_open without busy"
        assert tail or not int(d.fault.value), "a fault presented with tail_open low"
        raw = int(d.sq_consumer.value)
        if self.seal is not None:
            assert raw == self.seal, "an entry buffered after tail_open sealed the buffer"
            assert not int(d.unit_valid.value) and not int(d.fault.value), "a unit or fault after the seal"
        elif not tail and self.state != "RUNNING" and not q_reset:
            self.seal = raw
            if int(d.busy.value):
                self.count("sealed_held")       # entries still buffered: cut by STOP
        self.last_busy = bool(int(d.busy.value))
        if not self.last_busy:
            assert not self.cmds and not self.results, "not busy with a fetch outstanding"
        if self.dead_wait:
            self.dead_wait -= 1
            if not self.dead_wait:
                if self.seq_fault:
                    self.count("fail_kept")         # the rejection fixed the boundary first
                self.dead = self.dead or not self.seq_fault
        cons = self.rel(int(d.sq_consumer.value))
        assert q_reset or self.popped <= cons <= self.arrived,             f"SQ_CONSUMER {cons} outside [{self.popped}, {self.arrived}]"
        await Timer(1, unit="ns")

    def read_entry(self):
        d = self.dut
        return {"addr": int(d.ent_addr.value), "len": int(d.ent_len.value), "cookie": int(d.ent_cookie.value),
                "meta": int(d.ent_meta.value), "sop": int(d.ent_sop.value), "eop": int(d.ent_eop.value),
                "notify": int(d.ent_notify.value), "class": int(d.ent_class.value)}

    def idle(self):
        return not self.cmds and not self.beats and not self.results and not int(self.dut.cmd_valid.value)

    async def settle(self, limit=4000):
        """Run until the fetcher is not busy and every unit was taken (the
        mover and scheduler keep going)."""
        for _ in range(limit):
            if (not int(self.dut.busy.value) and self.idle() and not int(self.dut.unit_valid.value)
                    and not self.fault_next and not self.dead_wait):
                return
            await self.clock()
        raise AssertionError(f"still busy after {limit} clocks in {self.state}")

    async def lifetime(self, clocks):
        """CONFIGURE, ENABLE, traffic with STOP/ENABLE, a fault or a cancel
        now and then, and a final RESET; checks the end state."""
        rng = self.rng
        self.configure()
        self.state = "CONFIGURED"
        await self.clock()
        await self.clock()
        self.state = "RUNNING"
        for _ in range(clocks):
            if self.state in ("RUNNING", "STOPPING", "QUIESCENT") and rng.random() < 0.08:
                self.publish()
            if self.state == "RUNNING" and rng.random() < 0.002:
                self.state = "STOPPING"
                self.count("stop")
                await self.settle()
                if self.state == "STOPPING":
                    self.quiesce()
                    await self.clock()
                    if rng.random() < 0.3:
                        break                           # RESET from QUIESCENT
                    self.state = "RUNNING"
                    self.count("enable")
            elif self.state == "RUNNING" and rng.random() < 0.0007:
                self.state = "FAULT"                    # a fault elsewhere, older than the buffer
                self.cancelled = True
                self.count("cancel")
                await self.clock(cancel=1)
            elif self.state == "FAULT":
                break
            else:
                await self.clock()
        if self.state == "RUNNING":
            # liveness: with no fault, every published entry is fetched
            for _ in range(4000):
                if self.req == self.producer or self.faults or self.dead:
                    break
                await self.clock()
            assert self.req == self.producer or self.faults or self.dead,                 f"published entries never fetched: {self.req} of {self.producer}"
        await self.finish()

    async def finish(self):
        """End a lifetime: STOP, settle, check what is owed, RESET."""
        if self.state == "RUNNING":
            self.state = "STOPPING"
        await self.settle()
        if self.state == "STOPPING":
            self.state = "QUIESCENT"
        if not self.dead:
            self.check_drained()                # what was not discarded is owed and taken
        assert not int(self.dut.ent_valid.value) and not int(self.dut.unit_valid.value)
        await self.clock()
        assert not self.failq, f"failed fetches never reported: {self.failq}"
        self.state = "DISABLED"
        await self.clock(q_reset=1)
        self.gen_ = (self.gen_ + 1) % 16
        assert int(self.dut.sq_consumer.value) == 0
        self.count("lifetimes")

    def quiesce(self):
        """STOPPING reached QUIESCENT: the packet state starts over, the
        next unit follows the entries retired as cut."""
        self.state = "QUIESCENT"
        self.clears.add(self.req)
        self.ucur += self.orphans
        self.orphans = 0
        self.check_drained()

    def check_drained(self):
        """Nothing held: every arrived entry up to a rejected one was
        taken, the fetch consumer stands there, a rejection was reported."""
        end = self.end()
        assert self.popped == end, f"{self.popped} entries taken, expected {end}"
        assert self.rel(int(self.dut.sq_consumer.value)) == end
        if self.first_reject(end) is not None:
            assert self.faults, "a rejected entry without a fault"


@cocotb.test()
async def random_fetch(dut):
    """Queue lifetimes with random traffic, STOP/ENABLE, rejected
    entries, failed fetches and cancels."""
    p = await setup(dut)
    b = Bench(dut, p, random.Random(seed()))
    while b.t < CLOCKS:
        await b.lifetime(b.rng.randint(500, 4000))
    dut._log.info(", ".join(f"{k} {v}" for k, v in sorted(b.seen.items())))
    want = ("published", "fetches", "entries", "stop", "enable", "cancel", "fail_WINDOW", "fail_SLVERR",
            "fault_BOUNDS", "fault_AXI_RD_SQ", "rejected_taken", "seq_wrap")
    # a two-entry buffer rarely holds a rejection while a fetch fails:
    # failure_after_rejection covers that case in every variant
    want += ("fail_kept",) if p.depth > 2 else ()
    for k in want + (("units",) if p.tx else ()) + (("orphans", "sealed_held") if p.tx and p.max_gather > 1 else ()):
        assert b.seen.get(k, 0) > 0, f"never seen: {k}"


def clean_entry(p, rng):
    """A legal single-entry packet or RX buffer."""
    e = {"SRC_ADDR": 0, "DST_ADDR": 0, "COOKIE": rng.getrandbits(32), "METADATA": 0,
         "CONTROL": PKT | (SOP | EOP if p.tx else 0), "LENGTH": 64 if p.tx else 2048}
    e["SRC_ADDR" if p.tx else "DST_ADDR"] = rng.randrange(1, 1 << 16) << 6
    return e


@cocotb.test()
async def adjacent_failures(dut):
    """Failed fetch results on consecutive clocks: commands pile up with
    no beats sent, every one fails, and their results are held, then
    released together. Each failure is reported once; the first discards
    the buffer."""
    p = await setup(dut)
    b = Bench(dut, p, random.Random(seed() + 2))
    for _ in range(12):
        b.configure()
        b.gen.entry = lambda cfg: clean_entry(p, b.rng)
        b.cmd_ready_p, b.beat_p, b.take_p, b.fail_p, b.res_p = 1.0, 0.0, 1.0, 1.0, 0.0
        b.state = "CONFIGURED"
        await b.clock()
        b.state = "RUNNING"
        while b.producer < min(b.ring_n, 24):
            b.publish()
        for _ in range(200):
            if len(b.cmds) >= 2:
                break
            await b.clock()
        assert len(b.cmds) >= 2, "commands did not pile up"
        b.beat_p = 1.0
        for _ in range(1000):
            if not b.cmds and all(r[0] <= b.t for r in b.results):
                break
            await b.clock()
        assert len(b.results) >= 2
        before = b.seen.get("fail_adjacent", 0)
        b.res_p = 1.0
        await b.finish()
        # discarded, unless a rejection (a small MAX_PACKET) came first
        assert b.seen.get("fail_adjacent", 0) > before and (b.dead or b.seq_fault)
    dut._log.info(", ".join(f"{k} {v}" for k, v in sorted(b.seen.items())))


def bad_entry(p, rng):
    """An entry of length 0: DESC_MALFORMED on either queue type."""
    return dict(clean_entry(p, rng), LENGTH=0)


async def start(b, p, ready=1.0):
    b.configure()
    b.gen.entry = lambda cfg: clean_entry(p, b.rng)
    b.cmd_ready_p, b.beat_p, b.take_p, b.fail_p, b.res_p = ready, 0.0, 1.0, 0.0, 1.0
    b.state = "CONFIGURED"
    await b.clock()


async def until(b, cond, what, limit=500, take=False):
    for _ in range(limit):
        if cond():
            return
        await b.clock(take=take)
    raise AssertionError(f"never happened: {what}")


@cocotb.test()
async def failure_after_rejection(dut):
    """A rejection fixes the fault boundary first; a fetch that fails
    after it discards nothing: the entries before it and the rejected one
    stay buffered while the scheduler waits, and are taken after."""
    p = await setup(dut)
    b = Bench(dut, p, random.Random(seed() + 3))
    for _ in range(10):
        await start(b, p)
        goods = b.rng.randint(0, min(3, p.depth - 2))
        for _ in range(goods):
            b.put(clean_entry(p, b.rng))
        b.put(bad_entry(p, b.rng))
        b.state = "RUNNING"
        await until(b, lambda: b.req == goods + 1, "the rejected entry requested")
        b.fail_plan = [("SLVERR", 0)]
        b.put(clean_entry(p, b.rng))
        await until(b, lambda: b.req == goods + 2, "the failing fetch requested")
        b.beat_p, b.res_p = 1.0, 0.0
        await until(b, lambda: b.seq_fault, "the rejection reported")
        b.res_p = 1.0
        await until(b, lambda: not b.cmds and not b.results and not b.dead_wait, "the failed result")
        assert not b.dead and b.failq == [] and "AXI_RD_SQ" in b.faults
        await b.finish()                            # takes the owed entries, checks them all
        b.count("kept_after_reject")
    dut._log.info(", ".join(f"{k} {v}" for k, v in sorted(b.seen.items())))


@cocotb.test()
async def rejection_meets_failures(dut):
    """256-bit buses only, where a failed fetch's result can arrive on the
    clock a rejection is buffered: then the failure waits a clock, and a
    second failure right behind it must still be reported. The result
    timing is swept across the rejection."""
    p = await setup(dut)
    if p.dwb != 32 or p.fmax < 2:
        dut._log.info("needs a 256-bit bus and two-entry fetches")
        return
    b = Bench(dut, p, random.Random(seed() + 4))
    pend = 0
    for r in range(6):
        await start(b, p)
        b.put(bad_entry(p, b.rng))
        b.put(clean_entry(p, b.rng))
        b.fail_plan = [("SLVERR", 1), ("SLVERR", 0)]
        b.res_delay = 0                             # a result right after its last beat
        b.state = "RUNNING"
        await until(b, lambda: b.req == 2, "the first fetch")
        b.put(clean_entry(p, b.rng))
        await until(b, lambda: b.req == 3, "the second fetch")
        b.beat_p, b.res_p = 1.0, 0.0
        release = b.t + r
        while b.t < release:
            await b.clock(take=False)
        b.res_p = 1.0
        for _ in range(20):
            pend += int(dut.rf_pend.value)
            await b.clock(take=False)
        b.res_delay = None
        await b.finish()
        assert b.faults[0] in ("DESC_MALFORMED", "AXI_RD_SQ") and len(b.faults) == 3, b.faults
    assert pend, "no failure ever met the rejection"


@cocotb.test()
async def full_rate(dut):
    """No errors, scheduler always ready, mover never stalls: entries
    flow at the bus rate (one 32-byte entry per 32/DW-byte beats)."""
    p = await setup(dut)
    b = Bench(dut, p, random.Random(seed() + 1))
    b.cmd_ready_p = b.beat_p = b.take_p = 1.0
    b.configure()
    b.fail_p = 0.0
    b.gen.entry = lambda cfg: clean_entry(p, b.rng)
    b.state = "CONFIGURED"
    await b.clock()
    b.state = "RUNNING"
    start = None
    for _ in range(3000):
        if b.producer - b.popped < b.ring_n // 2:
            b.publish()
        await b.clock()
        if b.faults:
            break
        if start is None and b.popped:
            start = (b.t, b.popped)
    rate = (b.popped - start[1]) / (b.t - start[0])
    beats = 256 // (8 * p.dwb)
    dut._log.info(f"{b.popped} entries, {rate:.3f} entries per clock (bus: {1 / beats:.3f}), faults {b.faults}")
    assert not b.faults and rate >= 0.9 / beats, "the fetcher does not keep the bus busy"


@cocotb.test()
async def stop_in_validation(dut):
    """STOP on the clock a fetch's last entry is still in validation after
    its result, the result on the edge of the last beat or a clock later:
    tail_open must stay high until that entry is buffered, or the
    scheduler would seal the buffer one entry short. Some fetches fail
    (SLVERR or WINDOW): then the fault keeps the tail open."""
    p = await setup(dut)
    b = Bench(dut, p, random.Random(seed() + 5))
    for r in range(12):
        await start(b, p)
        b.put(clean_entry(p, b.rng))               # one fetch: nothing overlaps its result
        fail = r % 4 == 3
        if fail:
            b.fail_plan = [(("SLVERR", 0), ("WINDOW", 0))[r // 4 % 2]]
        b.res_delay, b.res_same = 0, r % 2 == 0
        b.beat_p = 1.0
        b.state = "RUNNING"
        if fail:
            await until(b, lambda: b.req == 1, "the fetch", take=True)
            await until(b, lambda: int(dut.outst.value) == 0, "the failed result", take=True)
        else:
            await until(b, lambda: int(dut.chk_n.value) != 0 and int(dut.outst.value) == 0,
                        "an entry in validation with no fetch outstanding", take=True)
        b.state = "STOPPING"
        b.count("stop_in_validation")
        b.res_delay, b.res_same = None, False
        await b.finish()
    dut._log.info(", ".join(f"{k} {v}" for k, v in sorted(b.seen.items())))
    assert b.seen.get("res_same_edge", 0) >= 6, "results on the last beat's edge never sent"


@cocotb.test()
async def cut_twice(dut):
    """Two packets cut by STOP in one queue lifetime, QUIESCENT and ENABLE
    between: each one's entry is retired as cut once the buffer is
    sealed, then a complete packet follows."""
    p = await setup(dut)
    if not p.tx or p.max_gather < 2:
        dut._log.info("needs a TX queue with gather")
        return
    b = Bench(dut, p, random.Random(seed() + 6))
    await start(b, p)
    b.beat_p = 1.0
    for r in range(2):
        b.put(dict(clean_entry(p, b.rng), CONTROL=PKT | SOP))
        b.state = "RUNNING"
        await until(b, lambda: b.arrived == r + 1, "the cut packet's entry fetched")
        b.state = "STOPPING"
        await b.settle()
        assert b.state == "STOPPING" and b.orphans == 1, (b.state, b.orphans)
        b.quiesce()
        b.count("cut")
        await b.clock()
    b.put(clean_entry(p, b.rng))
    b.state = "RUNNING"
    await until(b, lambda: b.popped == 3, "the complete packet taken", take=True)
    await b.finish()
    assert b.seen.get("cut") == 2 and b.seen.get("units") == 1, b.seen
