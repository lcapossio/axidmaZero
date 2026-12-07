# axidmaZero - cocotb tests for rtl/axidmaz_tx_sched.v
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""TX packet scheduler against the reference model (txcpl.TxCompleter).

The bench plays every neighbour:

- software and the SQ fetch: random packets (1..MAX_GATHER entries, now
  and then a unit ended by a rejected entry, after which the fetch halts
  and reports the fault with its sequence), pushed into an entry buffer
  shown two clocks later, a unit with its last entry; in STOPPING a few
  fetches still land, so a packet may be cut (no unit), then tail_open
  falls; a failed fetch (a fault without an entry) and f_cancel discard
  the buffer;
- the read mover: commands taken with random READY, results in order
  after random latency, some with SLVERR, DECERR or WINDOW;
- the TX buffer: a packet stored some clocks after its last command, sent
  in order (cut-through: offered once its reads go; SAF: once stored, an
  errored one dropped), flush in FAULT drops what was not offered, no
  done under a global reset;
- the CQ publisher: cpl_ready only with a free CQ slot, cq_accepted, and
  software consuming at random;
- the queue: STOP, QUIESCENT, ENABLE, FAULT from the scheduler's report
  (two clocks later) or by itself, faults from elsewhere (x_fault), RESET,
  global reset.

The model is fed in the scheduler's own completion order (its retire
pointer), which is where ABORTED is decided, and gets each fault on the
clock the scheduler decides it. Checked: every command (fields, the entry
it reads, chains whole and consecutive, packets in SQ order, none after
the fault), each reservation's beats and metadata, at most one unissued
reservation and rsv_undo only for it, the first fault (the bench's own
rule: one without an entry first, then a read result, then a rejection;
flt_end against the model's boundary; the class reported once), every CQ
entry against the model (content, order, cpl_last at group ends, exactly
the owed ones), admission never overcommitting the CQ (accepted +
reserved - consumer within the ring), the unit contract, entries cut by
STOP taken only once tail_open sealed the buffer, and every queue ending
drained with busy low."""

import os
import random
import sys
from collections import deque
from pathlib import Path

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import ClockCycles, ReadOnly, RisingEdge, Timer

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "model"))
from axidmazero_model import load_abi  # noqa: E402
from axidmazero_model.mover import load_mover  # noqa: E402
from axidmazero_model.queue import CqCredits, CqPublisher  # noqa: E402
from axidmazero_model.txcpl import Segment, TxCompleter  # noqa: E402

ABI = load_abi()
M32 = 0xFFFFFFFF
MV = load_mover()
STATE = ABI.enums["qstate"]
ERRC = ABI.enums["errclass"]
RESP = MV.enums["resp"]
CLOCKS = 30_000

INPUTS = ("state", "q_reset", "cancel", "gen", "cfg_nonhalt", "cfg_p_cache", "cfg_p_prot", "cfg_qos",
          "cfg_cq_log2", "cq_consumer", "ent_valid", "ent_addr", "ent_len", "ent_cookie", "ent_meta", "ent_sop",
          "ent_eop", "ent_notify", "ent_class", "unit_valid", "unit_segs", "tail_open", "sq_consumer", "f_fault",
          "f_fault_class", "f_fault_has_seq", "f_fault_seq", "x_fault", "x_fault_class", "rsv_ready", "done",
          "done_drop", "cmd_ready", "res_valid", "res_data", "cpl_ready", "cq_accepted")


def seed():
    return int(os.environ.get("AXDZ_SEED", "1"))


def cfield(name):
    return MV.cmd.field(name)


def rfield(name):
    return MV.result.field(name)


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


class Pkt:
    """A unit (or a packet cut by STOP) as the scheduler took it."""

    def __init__(self, k, ents, kind):
        self.k, self.ents, self.kind = k, ents, kind        # kind: normal, reject, orphan
        self.segs = [Segment(e["seq"], cookie=e["cookie"], sop=bool(e["sop"]), eop=bool(e["eop"]),
                             nbytes=e["len"]) for e in ents]
        self.issued = False
        self.results = []               # (seq, bytes, error class name or None)
        self.err = False                # a read error: the SAF buffer drops it
        self.stored = None              # clock the buffer holds all of it
        self.offered = None             # clock it goes onto the stream
        self.cmds = 0


class Bench:
    def __init__(self, dut, rng):
        self.dut, self.rng = dut, rng
        g = lambda n: int(getattr(dut, n).value)           # noqa: E731
        self.queue, self.pa = g("QUEUE"), g("P_ADDR_BITS")
        self.dwb = 1 << g("DW_LOG2")
        self.buf_beats = 1 << g("BUF_LOG2")
        self.max_gather = g("MAX_GATHER")
        self.npkt = 1 << g("PKT_LOG2")
        self.nseg = 1 << g("SEG_LOG2")
        self.seen = {}
        self.trace = deque(maxlen=80)    # recent events, logged on a failure
        self.t = 0
        self.gen_ = 0
        self.state = "DISABLED"
        self.last_busy = 0
        self.configure()

    def count(self, what, n=1):
        self.seen[what] = self.seen.get(what, 0) + n

    # ------------------------------------------------------------------
    # queue lifetime: CONFIGURE ... RESET
    # ------------------------------------------------------------------
    def configure(self, wrap=False):
        """A fresh queue. wrap: its sequences start just below the 32-bit
        wrap (the RTL's are set to match), the CQ counters too."""
        rng = self.rng
        # a state a queue reaches: s_rd restarts at 0, and the packet
        # pointers (PKT_LOG2 + 1 bits) agree with the sequences modulo
        # their range (one entry per packet without gather)
        step = max(self.nseg, 2 * self.npkt)
        self.seq0 = (1 << 32) - step * rng.randint(1, 8) if wrap else 0
        cq0 = (1 << 32) - rng.randint(1, 64) if wrap else 0
        self.cq_log2 = rng.randint(max(2, (self.max_gather - 1).bit_length()), 6)
        self.nonhalt = rng.random() < 0.3
        self.saf = rng.random() < 0.5
        self.attr = (rng.getrandbits(4), rng.getrandbits(3), rng.getrandbits(4))
        self.gen_ = (self.gen_ + 1) % 16
        self.model = TxCompleter(CqPublisher(CqCredits(1 << 30), first_seq=self.seq0), nonhalt=self.nonhalt,
                                 abi=ABI)
        self.oblig = set()              # entries of issued packets still owed: all CQ-reserved
        # knobs
        self.push_p = rng.choice((0.3, 0.7, 1.0))
        self.cmd_p = rng.choice((0.3, 0.8, 1.0))
        self.rsv_p = rng.choice((0.5, 1.0))
        self.cpl_p = rng.choice((0.2, 0.7, 1.0))
        self.consume_p = rng.choice((0.05, 0.3))
        self.res_lat = rng.choice((3, 12))
        clean = rng.random() < 0.5
        self.err_p = 0.0 if clean else rng.choice((0.01, 0.05))
        self.rej_p = 0.0 if clean else 0.02
        self.ffail_p = 0.0 if clean else 0.0005
        if wrap:                        # faults near the wrap: boundaries on both sides of it
            self.err_p, self.rej_p, self.ffail_p = 0.05, 0.05, 0.002
        # software / SQ fetch
        self.sq = deque()               # entries still to fetch, in SQ order
        self.next_seq = self.seq0
        self.vis = deque()              # (clock shown, entry) buffered in the fetch
        self.units = deque()            # (clock shown, entries)
        self.u_n = 0                    # units not taken
        self.pushed = self.seq0         # sq_consumer
        self.urun = 0                   # entries of the unit being buffered
        self.halted = False             # a rejection was buffered
        self.f_dead = False             # failed fetch or cancel: buffer discarded
        self.stop_tail = 0              # fetches still landing after STOP
        self.ffault = deque()           # (clock, has_seq, seq, class)
        self.tail_busy = 0
        # the scheduler, as seen
        self.take_left = 0
        self.taking = []
        self.take_kind = "normal"
        self.taken = self.seq0
        self.pkts = {}                  # ordinal -> Pkt, until retired
        self.nk = 0
        self.k_iss = -1                 # newest packet with a command
        self.k_ret = 0                  # next packet to retire
        self.chain = None               # (packet, next segment) of a chain being issued
        self.rsv = deque()              # reservation not yet bound to a first command
        self.res_q = deque()            # (clock due, word, packet, segment, error)
        self.buf = deque()              # packets in the TX buffer, in order
        self.outcomes = deque()         # done results (True: dropped), in order
        self.accepted = cq0
        self.consumer = cq0
        # faults and resets
        self.faulted = False
        self.expect = None              # (clock, boundary seq or None, class or None, reported)
        self.queue_fault_t = None
        self.dead = False
        self.cancel_next = False
        self.x_next = False

    def gen_packets(self, n=1):
        """Software writes n packets (a unit ended by a rejected entry now
        and then: nothing after it is ever fetched)."""
        rng = self.rng
        for _ in range(n):
            segs = 1 if self.max_gather == 1 or rng.random() < 0.5 else rng.randint(2, self.max_gather)
            room = self.buf_beats * self.dwb
            total = rng.randint(segs, max(segs, min(room, rng.choice((64, 256, 1518, room)))))
            lens = [1] * segs
            for _ in range(total - segs):
                lens[rng.randrange(segs)] += 1
            rej = rng.randrange(segs) if rng.random() < self.rej_p else None
            for i in range(segs):
                e = {"seq": self.next_seq & M32, "addr": rng.getrandbits(self.pa), "len": lens[i],
                     "cookie": rng.getrandbits(32), "meta": rng.getrandbits(32), "sop": int(i == 0),
                     "eop": int(i == segs - 1), "class": 0}
                if rej == i:
                    e["class"] = rng.choice((ERRC["DESC_MALFORMED"], ERRC["DESC_UNSUPPORTED"], ERRC["BOUNDS"]))
                self.sq.append(e)
                self.next_seq += 1
                if rej == i:
                    break

    def enable(self):
        """ENABLE after QUIESCENT. The rest of a packet cut by STOP is still
        in the SQ: a continuation without an open packet, DESC_MALFORMED
        (abi.md section 5), unless software rewrote those slots first."""
        self.state = "RUNNING"
        self.count("enable")
        if self.sq and not self.sq[0]["sop"]:
            if self.rng.random() < 0.5:
                self.sq[0]["class"] = ERRC["DESC_MALFORMED"]
                self.count("cut_rest_rejected")
            else:
                while self.sq and not self.sq[0]["sop"]:
                    self.sq.popleft()
                self.renumber()

    def renumber(self):
        """Entries not yet fetched take consecutive sequence numbers."""
        s = self.pushed
        for e in self.sq:
            e["seq"] = s & M32
            s += 1
        self.next_seq = s

    def quiet(self):
        """Nothing left anywhere: the scheduler idle, the fetch sealed and
        empty, the buffer and the mover done."""
        if self.dead:
            return not self.last_busy and not self.res_q and self.chain is None
        fetch_idle = (not self.vis and not self.units and self.u_n == 0 and self.stop_tail == 0
                      and self.tail_busy == 0 and not self.ffault)
        return (not self.last_busy and fetch_idle and not self.buf and not self.res_q and not self.rsv
                and self.chain is None)

    # ------------------------------------------------------------------
    # one clock
    # ------------------------------------------------------------------
    async def clock(self, q_reset=0):
        d, rng = self.dut, self.rng
        t = self.t
        if self.queue_fault_t is not None and t >= self.queue_fault_t:
            if self.state in ("RUNNING", "STOPPING"):
                self.state = "FAULT"
            self.queue_fault_t = None
        d.state.value = STATE[self.state]
        d.q_reset.value = q_reset
        cancel = self.cancel_next
        self.cancel_next = False
        d.cancel.value = int(cancel)
        d.gen.value = self.gen_
        d.cfg_nonhalt.value = int(self.nonhalt)
        d.cfg_p_cache.value, d.cfg_p_prot.value, d.cfg_qos.value = self.attr
        d.cfg_cq_log2.value = self.cq_log2

        # --- SQ fetch -------------------------------------------------------
        push = None
        fetching = self.state == "RUNNING" or (self.state == "STOPPING" and self.stop_tail > 0)
        if (fetching and not self.halted and not self.f_dead and self.sq and len(self.vis) < max(16, self.max_gather)
                and rng.random() < self.push_p):
            push = self.sq.popleft()
            if self.state == "STOPPING":
                self.stop_tail -= 1
        if self.state != "STOPPING" or not self.sq or self.halted or self.f_dead:
            self.stop_tail = 0
        if (self.state == "RUNNING" and not self.halted and not self.f_dead and not q_reset
                and rng.random() < self.ffail_p):
            push = None                 # a failed fetch: no entry, the buffer discarded
            self.f_dead = True
            self.vis.clear()
            self.units.clear()
            self.u_n = 0
            self.ffault.append((t + 1, 0, 0, rng.choice((ERRC["AXI_RD_SQ"], ERRC["BOUNDS"]))))
            self.tail_busy = 3
        if push is not None:
            self.pushed += 1
            self.vis.append((t + 2, push))
            self.urun += 1
            if push["class"]:
                self.halted = True
                self.ffault.append((t + 1, 1, push["seq"], push["class"]))
            if push["eop"] or push["class"]:
                self.units.append((t + 2, self.urun))
                self.u_n += 1
                self.urun = 0
            self.tail_busy = 2
        if self.state not in ("RUNNING", "STOPPING") or (self.state == "STOPPING" and self.stop_tail == 0):
            self.urun = 0               # a cut packet is never continued
        ff = self.ffault.popleft() if self.ffault and self.ffault[0][0] <= t else None
        d.f_fault.value = int(ff is not None)
        d.f_fault_has_seq.value, d.f_fault_seq.value, d.f_fault_class.value = ff[1:] if ff else (0, 0, 0)
        tail = (self.state == "RUNNING" or self.stop_tail > 0 or self.tail_busy > 0 or self.u_n > 0
                or bool(self.ffault) or ff is not None)
        if self.tail_busy:
            self.tail_busy -= 1
        d.tail_open.value = int(tail)
        d.sq_consumer.value = self.pushed & M32
        ev = self.vis[0][1] if self.vis and self.vis[0][0] <= t else None
        d.ent_valid.value = int(ev is not None)
        if ev:
            d.ent_addr.value, d.ent_len.value, d.ent_cookie.value = ev["addr"], ev["len"], ev["cookie"]
            d.ent_meta.value, d.ent_sop.value, d.ent_eop.value = ev["meta"], ev["sop"], ev["eop"]
            d.ent_notify.value, d.ent_class.value = rng.getrandbits(1), ev["class"]
        uv = self.units[0][1] if self.units and self.units[0][0] <= t else None
        d.unit_valid.value = int(uv is not None)
        d.unit_segs.value = uv or 0

        # --- faults from elsewhere --------------------------------------------
        x = self.x_next
        self.x_next = False
        d.x_fault.value = int(x)
        d.x_fault_class.value = ERRC["WATCHDOG"] if x else 0

        # --- read mover ----------------------------------------------------------
        d.cmd_ready.value = int(rng.random() < self.cmd_p)
        res = self.res_q.popleft() if self.res_q and self.res_q[0][0] <= t else None
        d.res_valid.value = int(res is not None)
        d.res_data.value = res[1] if res else 0

        # --- TX buffer ------------------------------------------------------------
        d.rsv_ready.value = int(rng.random() < self.rsv_p)
        dn = self.buf_done(t)
        d.done.value = int(dn is not None)
        d.done_drop.value = int(bool(dn))

        # --- CQ publisher -------------------------------------------------------
        room = self.accepted - self.consumer < (1 << self.cq_log2)
        d.cpl_ready.value = int(room and rng.random() < self.cpl_p)
        d.cq_accepted.value = self.accepted & 0xFFFFFFFF
        d.cq_consumer.value = self.consumer & 0xFFFFFFFF

        # --- the first fault, by the bench's rule ------------------------------
        r_halt = res is not None and res[4] is not None and (res[4] == "BOUNDS" or not self.nonhalt)
        own = self.state == "FAULT" and not self.faulted
        noseq = (ff is not None and not ff[1]) or x or own
        cut = False
        if not self.faulted and not self.dead and (noseq or r_halt or ff is not None):
            self.faulted = True
            cut = noseq or r_halt
            if noseq:
                cls = ff[3] if ff is not None and not ff[1] else ERRC["WATCHDOG"] if x else None
                self.expect = (t, None, cls, ff is not None or x or r_halt)
            elif r_halt:
                self.expect = (t, res[2].segs[res[3]].seq, ERRC[res[4]], True)
            else:
                self.expect = (t, ff[2], ff[3], True)
            self.count("fault_" + ("own" if own and cls is None else "noseq" if noseq
                                   else "result" if r_halt else "reject"))

        await ReadOnly()
        busy = int(d.busy.value)
        if int(d.flt_valid.value):
            assert self.expect is not None and self.expect[0] == t - 1, f"flt_valid at {t}, expected {self.expect}"
            _, seq, cls, report = self.expect
            self.model.fault(seq)
            self.oblig = {s for s in self.oblig if self.model.pub._owed_seq(s)}
            end = int(d.flt_end.value)
            assert self.model.pub.end == end, f"flt_end {end}, model boundary {self.model.pub.end}"
            if cls is not None:
                assert int(d.fault.value) == int(report), "fault report to the queue"
                if report:
                    assert int(d.fault_class.value) == cls, \
                        f"fault class {int(d.fault_class.value):#x}, expected {cls:#x}"
            if int(d.fault.value) and self.state in ("RUNNING", "STOPPING"):
                self.queue_fault_t = t + 2
            self.count("boundary_seq" if seq is not None else "boundary_noseq")
            if self.seq0 and end < self.seq0 and int(d.s_out.value) >= self.seq0:
                self.count("boundary_past_wrap")        # owed entries on both sides of the wrap
        else:
            assert not int(d.fault.value), "a fault reported without a boundary"
            assert self.expect is None or self.expect[0] != t - 1, f"no boundary for {self.expect}"
        if int(d.f_cancel.value):
            self.f_dead = True
            self.vis.clear()
            self.units.clear()
            self.u_n = 0
            self.tail_busy = 2

        # unit and entries taken
        u_hs = int(d.unit_valid.value) and int(d.unit_ready.value)
        e_hs = int(d.ent_valid.value) and int(d.ent_ready.value)
        if u_hs:
            assert self.take_left == 0, "a unit taken inside a packet"
            _, n = self.units.popleft()
            self.u_n -= 1
            self.take_left, self.take_kind = n, "normal"
        if e_hs:
            _, e = self.vis.popleft()
            assert e["seq"] == self.taken & M32, f"entry {e['seq']} taken, expected {self.taken & M32}"
            self.taken += 1
            if self.take_left == 0:
                # cut by STOP: taken only once the buffer is sealed, up to sq_consumer
                assert self.state == "STOPPING" and not tail and self.u_n == 0, "an entry taken without a unit"
                self.take_left, self.take_kind = (self.pushed - e["seq"]) & M32, "orphan"
                self.count("orphan")
            self.taking.append(e)
            self.take_left -= 1
            if e["class"]:
                self.take_kind = "reject"
            if self.take_left == 0:
                self.pkts[self.nk] = Pkt(self.nk, self.taking, self.take_kind)
                self.nk += 1
                self.taking = []
        if (cut or cancel) and self.take_left:
            self.take_left, self.taking = 0, []         # a packet partly taken is dropped
            self.count("cut_partial")

        # reservation and commands
        if int(d.rsv_valid.value) and int(d.rsv_ready.value):
            assert not self.rsv, "a second reservation before the first one's command"
            self.rsv.append((int(d.rsv_beats.value), int(d.rsv_meta.value)))
        if int(d.rsv_undo.value):
            assert len(self.rsv) == 1, "rsv_undo without an unissued reservation"
            self.rsv.clear()
            self.count("rsv_undo")
        if int(d.cmd_valid.value) and int(d.cmd_ready.value):
            self.command(int(d.cmd_data.value))
        if res is not None:
            _, _, p, i, err = res
            p.results.append((p.segs[i].seq, p.ents[i]["len"], err))
        if dn is not None:
            self.outcomes.append(dn)

        # retire: the model follows the scheduler's completion order
        if int(d.t_go.value) and not self.dead:
            assert int(d.pr.value) == self.k_ret % self.npkt, "retire out of order"
            self.retire(self.pkts.pop(self.k_ret))
            self.k_ret += 1

        # completions (reserved still counts one published on this clock)
        rsvd = int(d.reserved.value)
        assert self.accepted + rsvd - self.consumer <= (1 << self.cq_log2), \
            f"CQ overcommitted: {self.accepted} accepted, {rsvd} reserved, consumer {self.consumer}"
        # independent of the DUT's count: issued packets' owed entries are reserved
        assert self.accepted - self.consumer + len(self.oblig) <= (1 << self.cq_log2),             f"CQ overcommitted: {self.accepted - self.consumer} unconsumed, {len(self.oblig)} entries issued"
        if int(d.cpl_valid.value):
            assert not self.dead, "a completion during a global reset"
            if int(d.cpl_ready.value):
                self.published()

        ev = [n for n, c in (("unit", u_hs), ("ent", e_hs), ("rsv", int(d.rsv_valid.value) and int(d.rsv_ready.value)),
                             ("undo", int(d.rsv_undo.value)), ("res", res is not None), ("done", dn is not None),
                             ("retire", int(d.t_go.value)), ("cpl", int(d.cpl_valid.value) and int(d.cpl_ready.value)),
                             ("flt", int(d.flt_valid.value)), ("cut", cut), ("cancel", cancel)) if c]
        if int(d.cmd_valid.value) and int(d.cmd_ready.value):
            ev.append(f"cmd tag {cfield('TAG').get(int(d.cmd_data.value)):#x}")
        if ev:
            self.trace.append(f"{t} {self.state} ist {int(d.ist.value)} s_rd {int(d.s_rd.value)} p_iss "
                              f"{int(d.p_iss.value)} p_take {int(d.p_take.value)} s_take {int(d.s_take.value)} s_out {int(d.s_out.value)} tk {int(d.tk_left.value)}: {' '.join(ev)}")
        await RisingEdge(d.clk)
        self.t += 1
        if cancel:
            self.dead = True
            self.buf.clear()            # discard: no done any more
            self.rsv.clear()
        if self.accepted > self.consumer and rng.random() < self.consume_p:
            self.consumer += rng.randint(1, self.accepted - self.consumer)
        self.last_busy = busy
        await Timer(1, unit="ns")

    # ------------------------------------------------------------------
    def command(self, w):
        g = lambda n: cfield(n).get(w)                      # noqa: E731
        assert g("OP") == MV.enums["op"]["MOVE"] and g("PORT") == MV.enums["port"]["STREAM"]
        assert g("CLASS") == MV.enums["class"]["PAYLOAD"] and g("QUEUE") == self.queue and g("GEN") == self.gen_
        assert (g("CACHE"), g("PROT"), g("QOS")) == self.attr, "payload attributes"
        assert not g("OVERFETCH") and not g("TRUNC")
        tag = g("TAG")
        sop, eop, ctx = tag & 1, (tag >> 1) & 1, (tag >> 8) & 0xFF
        assert (tag >> 2) & 0x3F == 0, f"TAG {tag:#x}"
        if self.chain is None:
            assert sop, f"a chain starts at SOP: TAG {tag:#x} at {self.t}, state {self.state}, dead {self.dead}, expect {self.expect}, pkts {[(k, p.kind, p.issued, len(p.ents)) for k, p in self.pkts.items()]}"
            assert self.expect is None or self.expect[0] >= self.t, f"a packet read after the fault {self.expect} at {self.t}, {self.seen}"
            assert not self.dead, "a packet read during a global reset"
            # the oldest normal packet not issued (REJECT and ORPHAN ones skipped)
            k = next((k for k in sorted(self.pkts) if k > self.k_iss and self.pkts[k].kind == "normal"), None)
            assert k is not None and k % self.npkt == ctx, f"a command for CTX {ctx}: expected packet {k}"
            p = self.pkts[k]
            assert p.kind == "normal" and not p.issued, f"packet {k} ({p.kind}) read"
            assert len(self.rsv) == 1, "a packet read without a reservation"
            beats, meta = self.rsv.popleft()
            nbytes = sum(e["len"] for e in p.ents)
            assert beats == -(-nbytes // self.dwb), f"{beats} beats reserved for {nbytes} bytes"
            assert meta == p.ents[0]["meta"], "reservation metadata"
            p.issued = True
            self.k_iss = k
            self.model.pub.credits.reserve(len(p.segs))
            self.oblig |= {s.seq & M32 for s in p.segs}
            self.model.admit(p.segs)
            self.model.issue()
            self.buf.append(p)
            self.chain = (p, 0)
            self.count("gathered" if len(p.ents) > 1 else "issued")
        p, i = self.chain
        e = p.ents[i]
        assert ctx == p.k % self.npkt and (sop, eop) == (e["sop"], e["eop"]), "command TAG"
        assert tag >> 16 == (e["seq"] % self.nseg if self.max_gather > 1 else 0)
        assert g("JOIN") == int(not e["eop"]), "JOIN on all but the EOP segment"
        assert g("ADDR") == e["addr"] and g("LEN") == e["len"], f"command reads entry {e['seq']} wrong"
        p.cmds += 1
        err = None
        if self.rng.random() < self.err_p:
            err = self.rng.choice(("AXI_RD_PAYLOAD", "AXI_RD_PAYLOAD", "BOUNDS"))
            p.err = True
            self.count("err_" + err)
        word = rfield("QUEUE").put(self.queue) | rfield("GEN").put(self.gen_) | rfield("TAG").put(tag) \
            | rfield("BYTES").put(e["len"])
        if err == "BOUNDS":
            word |= rfield("WINDOW").put(1)
        elif err:
            word |= rfield("RESP").put(RESP[self.rng.choice(("SLVERR", "DECERR"))])
        due = max(self.t + self.rng.randint(2, self.res_lat), self.res_q[-1][0] if self.res_q else 0)
        self.res_q.append((due, word, p, i, err))
        self.chain = None if e["eop"] else (p, i + 1)
        if e["eop"]:
            p.stored = self.t + self.rng.randint(1, 6)

    def buf_done(self, t):
        """The TX buffer's done on this clock: None, False (sent) or True
        (dropped); one packet at a time, in order."""
        if self.dead or not self.buf:
            return None
        p = self.buf[0]
        if p.offered is None and not self.saf and p.cmds and self.state != "FAULT":
            p.offered = t + self.rng.randint(1, 4)          # cut-through: goes as its reads arrive
        if p.stored is None or p.stored > t:
            return None
        if p.offered is None:
            if self.state == "FAULT" or (self.saf and p.err):
                self.buf.popleft()
                self.count("flushed" if self.state == "FAULT" else "saf_drop")
                return True
            p.offered = t + self.rng.randint(1, 4)
        if p.offered <= t and self.rng.random() < 0.5:
            self.buf.popleft()
            return False
        return None

    def retire(self, p):
        m = self.model
        if p.kind == "reject":
            m.reject(p.segs, ERRC.name_of(p.ents[-1]["class"]))
            self.count("retired_reject")
        elif p.kind == "orphan":
            m.stop_unadmitted(p.segs)
            self.count("retired_orphan")
        elif not p.issued:
            m.stop_unadmitted(p.segs)
            self.count("retired_unissued")
        else:
            got = {seq: (b, err) for seq, b, err in p.results}
            assert len(got) == len(p.segs), "retired before every result"
            assert self.outcomes, "retired before its done"
            for s in p.segs:
                m.result(s.seq, *got[s.seq])
            dropped = self.outcomes.popleft()
            m.done(dropped, stream_bytes=sum(s.nbytes for s in p.segs))
            self.count("retired_dropped" if dropped else "retired_sent")

    def published(self):
        d, m = self.dut, self.model
        seq = m.pub.next_seq
        assert seq in m.entries, f"CQ entry {seq} published, not owed (owed: {sorted(m.entries)[:8]})"
        e = m.entries.pop(seq)
        self.oblig.discard(seq)
        got = {"COOKIE": int(d.cpl_cookie.value), "ACTUAL_BYTES": int(d.cpl_actual.value),
               "PACKET_BYTES": int(d.cpl_packet.value), "METADATA": int(d.cpl_meta.value),
               "STATUS": int(d.cpl_status.value)}
        exp = {k: e[k] for k in got}
        assert got == exp, f"CQ entry {seq}: {got} != {exp}"
        last = seq in m.group_ends
        assert int(d.cpl_last.value) == int(last), f"CQ entry {seq}: cpl_last {int(d.cpl_last.value)}"
        m.group_ends.discard(seq)
        reserved = m.pub.done.pop(seq)
        m.pub.credits.publish(1, reserved)
        m.pub.credits.consume(1)
        m.pub.next_seq = (seq + 1) & 0xFFFFFFFF
        self.accepted += 1
        status = e["STATUS"]
        self.count("cq_entries")
        if status >> 4 & 1:
            self.count("cq_aborted")
        if status >> 5 & 1:
            self.count("cq_error")

    # ------------------------------------------------------------------
    async def settle(self, what, limit=6000):
        calm = 0                        # busy is sampled before the edge: one quiet clock may hide a take
        for _ in range(limit):
            calm = calm + 1 if self.quiet() else 0
            if calm == 2:
                return
            await self.clock()
        raise AssertionError(f"{what}: still busy after {limit} clocks (state {self.state}, busy "
                             f"{self.last_busy}, buffer {len(self.buf)}, results {len(self.res_q)}, rsv {len(self.rsv)}, tail "
                             f"{self.stop_tail}/{self.tail_busy}/{len(self.ffault)}, "
                             f"fetch {len(self.vis)}/{self.u_n}, model owes {sorted(self.model.entries)[:6]})")

    async def lifetime(self, clocks):
        """CONFIGURE, ENABLE, traffic with STOP/ENABLE, now and then a fault
        or a global reset, then RESET; every owed entry published."""
        rng = self.rng
        wrap = self.seen.get("lifetimes", 0) and rng.random() < 0.3
        self.configure(wrap)
        if wrap:
            for n in ("s_take", "s_rdy", "s_out"):
                getattr(self.dut, n).value = self.seq0
            self.count("wrap")
        self.state = "CONFIGURED"
        await self.clock()
        self.state = "RUNNING"
        for _ in range(clocks):
            if self.dead or self.state == "FAULT":
                break
            if len(self.sq) < 8:
                self.gen_packets(rng.randint(1, 3))
            r = rng.random()
            if self.state == "RUNNING" and r < 0.002:
                self.state = "STOPPING"
                self.stop_tail = rng.randint(0, 3)
                self.count("stop")
                await self.settle("STOPPING")
                if self.state == "STOPPING":
                    self.state = "QUIESCENT"
                    self.owed_check()
                    await self.clock()
                    if rng.random() < 0.3:
                        break
                    self.enable()
                continue
            if self.state == "RUNNING" and r < 0.0025:
                self.state = "FAULT"                # a doorbell or command fault: the queue's own
            elif self.state == "RUNNING" and r < 0.003:
                self.x_next = True
                self.count("x_fault")
            elif self.state == "RUNNING" and r < 0.0033:
                self.cancel_next = True
                self.count("global_reset")
            await self.clock()
        if self.state == "RUNNING":
            self.state = "STOPPING"
            self.stop_tail = rng.randint(0, 3)
        await self.settle("end")
        if self.state == "STOPPING":
            self.state = "QUIESCENT"
        if not self.dead:
            self.owed_check()
        await self.clock()
        self.state = "DISABLED"
        await self.clock(q_reset=1)
        self.count("lifetimes")

    def owed_check(self):
        assert not self.model.entries, f"owed CQ entries never published: {sorted(self.model.entries)[:8]}"
        assert not self.pkts and not self.taking, f"packets never retired: {sorted(self.pkts)[:8]}"


@cocotb.test()
async def random_traffic(dut):
    """Queue lifetimes with random packets, gathers, STOP/ENABLE, read
    errors, rejections, failed fetches, faults from elsewhere, global
    resets."""
    await setup(dut)
    b = Bench(dut, random.Random(seed()))
    try:
        while b.t < CLOCKS:
            await b.lifetime(b.rng.randint(1000, 5000))
    except AssertionError:
        dut._log.info("\n".join(b.trace))
        raise
    dut._log.info(", ".join(f"{k} {v}" for k, v in sorted(b.seen.items())))
    want = ["lifetimes", "wrap", "issued", "retired_sent", "cq_entries", "stop", "enable", "boundary_seq",
            "boundary_noseq", "retired_reject", "retired_dropped", "cq_aborted", "cq_error", "flushed",
            "global_reset", "x_fault"]
    if b.max_gather > 1:
        want += ["gathered", "orphan", "retired_orphan"]
    missing = [k for k in want if not b.seen.get(k)]
    assert not missing, f"never seen: {missing}"
