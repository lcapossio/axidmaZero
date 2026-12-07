# axidmaZero - queue state machine (docs/abi.md, "Queue state machine")
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Reference model of the per-queue state machine and configuration checks."""

from __future__ import annotations

from dataclasses import dataclass

from .abi import ABI, load_abi
from .seq import MASK32, diff


@dataclass
class QueueConfig:
    sq_base: int = 0
    cq_base: int = 0
    status_addr: int = 0
    sq_log2: int = 4
    cq_log2: int = 4
    qtype: str = "PKT_TX"          # fixed at elaboration (Q_INFO.TYPE); selects entry sizes
    nonhalt: bool = False          # Q_CFG
    rx_policy: int = 0
    drain: bool = True
    rx_offset: int = 0


def config_valid(cfg: QueueConfig, q_addr_bits: int, log2_max: int,
                 abi: ABI | None = None, caps: frozenset[str] = frozenset(),
                 st_bytes: int = 1, mm_bytes: int = 8) -> bool:
    """CONFIGURE accepts a configuration only if every ring fits and is
    aligned, and every Q_CFG field is valid for this build (docs/abi.md
    section 4). RX fields are ignored by other queue types."""
    abi = abi or load_abi()
    if cfg.nonhalt and "NONHALT" not in caps:
        return False
    if cfg.qtype == "PKT_RX":
        if cfg.rx_policy not in (0, 1) or (cfg.rx_policy == 1 and "RX_SPILL" not in caps):
            return False
        width = abi.qreg("Q_CFG").field("RX_OFFSET").width
        if not 0 <= cfg.rx_offset < 1 << width:
            return False                   # not encodable in the register
        if cfg.rx_offset and ("RX_OFFSET" not in caps or cfg.rx_offset % st_bytes
                              or cfg.rx_offset >= mm_bytes):
            return False
    m = abi.meta
    align = m["ring_align"]
    for log2 in (cfg.sq_log2, cfg.cq_log2):
        if not m["ring_log2_min"] <= log2 <= log2_max:
            return False
    if cfg.qtype in ("PKT_TX", "PKT_RX"):
        sq_bytes, cq_bytes = abi.pkt_sq.nbytes, abi.pkt_cq.nbytes
    elif cfg.qtype in ("FRAME_WR", "FRAME_RD"):
        sq_bytes, cq_bytes = abi.frame_sq.nbytes, abi.frame_cq.nbytes
    else:
        raise ValueError(f"unknown queue type {cfg.qtype}")
    regions = (
        (cfg.sq_base, sq_bytes << cfg.sq_log2),
        (cfg.cq_base, cq_bytes << cfg.cq_log2),
        (cfg.status_addr, m["status_record_bytes"]),
    )
    for base, size in regions:
        if base % align or base + size > (1 << q_addr_bits):
            return False
    return True


class CqCredits:
    """CQ slot accounting (docs/abi.md section 9, TX packet admission).

    A slot is free, reserved (by an admitted TX packet), or published and not
    yet consumed by software. Hardware never overwrites an unconsumed entry,
    so ``reserved + published <= entries`` always holds.
    """

    def __init__(self, entries: int):
        self.entries = entries
        self.reserved = 0
        self.published = 0

    @property
    def free(self) -> int:
        return self.entries - self.reserved - self.published

    @staticmethod
    def _count(n: int) -> None:
        if n < 0:
            raise ValueError("negative slot count")

    def reserve(self, n: int) -> bool:
        """All or nothing: False means admission stalls (no payload read yet)."""
        self._count(n)
        if n > self.free:
            return False
        self.reserved += n
        return True

    def admit(self, waiting: list[int]) -> int:
        """TX packet admission in SQ order. ``waiting`` holds the segment
        counts of the fetched and validated packets, oldest first. The first
        packet that does not fit stalls every younger one, so a younger packet
        never takes the slots an older one waits for. Returns how many packets
        were admitted (they leave ``waiting``)."""
        n = 0
        while n < len(waiting) and self.reserve(waiting[n]):
            n += 1
        del waiting[:n]
        return n

    def publish(self, n: int, reserved: bool) -> bool:
        """Publish n entries, from a reservation or from free slots. False
        (free slots only) means the entries wait for CQ space."""
        self._count(n)
        if reserved:
            if n > self.reserved:
                raise ValueError("publishing more entries than were reserved")
            self.reserved -= n
        elif n > self.free:
            return False
        self.published += n
        return True

    def cancel(self, n: int) -> None:
        """FAULT/RESET: drop a reservation whose entries will never be written."""
        self._count(n)
        if n > self.reserved:
            raise ValueError("cancelling more slots than are reserved")
        self.reserved -= n

    def consume(self, n: int) -> None:
        """Software advances CQ_CONSUMER."""
        self._count(n)
        if n > self.published:
            raise ValueError("consuming unpublished entries")
        self.published -= n


class CqPublisher:
    """In-order CQ publication and the work it owes (docs/abi.md sections 9
    and 12, docs/movers.md section 9).

    Completed entries are written in SQ order, each into a slot of
    ``credits`` (its own reservation, or a free slot it waits for), and a
    status update publishes them. Sequences are 32-bit and wrap.

    The first fault latches the publication boundary: every entry up to and
    including the faulting one is owed from then on, completed or not;
    younger ones are cancelled and never written. Later faults change
    nothing. A failed CQ or status write, or a global reset, ends
    publication for good: what is left is cancelled.
    """

    def __init__(self, credits: CqCredits, first_seq: int = 0):
        self.credits = credits
        self.next_seq = first_seq & MASK32          # oldest entry not written yet
        self.done: dict[int, bool] = {}             # completed SQ seq -> uses a reservation
        self.end: int | None = None                 # FAULT: first seq no longer owed
        self.ended = False                          # publication over (failure, global reset)
        self.status_owed = False

    def _owed_seq(self, seq: int) -> bool:
        return self.end is None or diff(seq, self.next_seq) < diff(self.end, self.next_seq)

    def complete(self, seq: int, reserved: bool = False) -> None:
        seq &= MASK32
        if self.ended or not self._owed_seq(seq):
            if reserved:
                self.credits.cancel(1)
            return                                  # cancelled
        self.done[seq] = reserved

    def fault(self, seq: int | None) -> bool:
        """``seq`` is the faulting entry (its ERROR entry is the last one
        owed), or None for a fault without an SQ entry: then only the
        completed entries contiguous with ``next_seq`` stay owed, and
        completed entries after the first gap are cancelled. Returns False
        for a later fault, which moves nothing."""
        if self.end is not None or self.ended:
            return False
        if seq is None:
            end = self.next_seq
            while end in self.done:
                end = (end + 1) & MASK32
        else:
            end = (seq + 1) & MASK32
        self.end = end
        for s in [s for s in self.done if not self._owed_seq(s)]:
            if self.done.pop(s):
                self.credits.cancel(1)
        return True

    def _stop(self) -> None:
        for reserved in self.done.values():
            if reserved:
                self.credits.cancel(1)
        self.done.clear()
        self.end, self.ended, self.status_owed = self.next_seq, True, False

    def write_failed(self) -> None:
        """A CQ or status write failed: nothing more is written."""
        self._stop()

    def global_reset(self) -> None:
        """GLOBAL_CTRL.RESET cancels publication not yet issued."""
        self._stop()

    def step(self) -> int:
        """Write the CQ entries the slots allow, oldest first; return how many."""
        n = 0
        while self.next_seq in self.done and self.next_seq != self.end:
            if not self.credits.publish(1, self.done[self.next_seq]):
                break                               # waits for software to consume
            del self.done[self.next_seq]
            self.next_seq = (self.next_seq + 1) & MASK32
            n += 1
        self.status_owed = self.status_owed or n > 0
        return n

    def status_written(self) -> None:
        self.status_owed = False

    @property
    def owed(self) -> int:
        """CQ and status writes still owed: part of memory quiescence. After
        a fault every entry of the prefix counts, even before it completes."""
        cq = len(self.done) if self.end is None else diff(self.end, self.next_seq)
        return cq + int(self.status_owed)


class FaultRecord:
    """FAULT_INFO / FAULT_SEQ: one first-fault diagnostic for the whole core
    (docs/abi.md section 12). It is independent of each queue's FAULT state,
    notification and publication boundary.

    VALID and OVERFLOW are W1C bits; QUEUE, RESP, CLASS and the sequence and
    address registers are read-only and keep the last record until the
    next fault is recorded.
    """

    def __init__(self, abi: ABI | None = None):
        reg = (abi or load_abi()).mreg("FAULT_INFO")
        self._valid_mask = reg.field("VALID").mask
        self._overflow_mask = reg.field("OVERFLOW").mask
        self.valid, self.overflow = False, False
        self.queue: int | None = None
        self.cls: str | None = None
        self.seq: int | None = None

    def record(self, queue: int, cls: str, seq: int | None = None) -> bool:
        """Any fault of any queue: recorded if the record is empty, else
        OVERFLOW. Returns whether it was recorded."""
        if self.valid:
            self.overflow = True
            return False
        self.valid, self.queue, self.cls, self.seq = True, queue, cls, seq
        return True

    def write(self, value: int, strobe: int = 0xF) -> None:
        """A register write to FAULT_INFO with byte strobes: each W1C bit
        written 1 clears (VALID re-arms the record); other bits are ignored."""
        mask = sum(0xFF << (8 * i) for i in range(4) if strobe >> i & 1)
        value &= mask
        if value & self._valid_mask:
            self.valid = False
        if value & self._overflow_mask:
            self.overflow = False


class QueueFsm:
    """Commands, faults and quiescence. Returns whether a command was legal."""

    # Queues that drive a stream finish the packet/frame in flight before
    # QUIESCENT; queues that receive a stream truncate it and resynchronise.
    STREAM_OUT = ("PKT_TX", "FRAME_RD")

    def __init__(self, qtype: str = "PKT_TX", abi: ABI | None = None):
        self.abi = abi or load_abi()
        self.qtype = qtype
        self.resync = False        # receive side: discard input until the next boundary
        self.state = "DISABLED"
        self.cmd_err = False
        self.stopped_irq = False
        self.fault_irq = False
        self.fault_class: str | None = None    # Q_STATUS.FAULT_CLASS
        self.resets = 0            # accepted RESETs: each clears the queue's counters
        self.idle_fault = False    # FAULT entered from CONFIGURED or QUIESCENT: owes nothing

    def shadow_writable(self) -> bool:
        return self.state == "DISABLED"

    def mem_quiescent(self, frontend: bool) -> bool:
        """Q_STATUS.MEM_QUIESCENT given the frontends' own quiescence: a
        queue that faulted from CONFIGURED or QUIESCENT is memory-quiescent
        at once (abi.md section 12), whatever its frontends still settle."""
        return frontend or (self.state == "FAULT" and self.idle_fault)

    def command(self, cmd: str, *, mem_quiescent: bool = True, config_ok: bool = True) -> bool:
        s = self.state
        nxt = None
        if cmd == "NOP":
            return True
        if cmd == "CONFIGURE" and s == "DISABLED" and config_ok:
            nxt = "CONFIGURED"
        elif cmd == "ENABLE" and s in ("CONFIGURED", "QUIESCENT"):
            nxt = "RUNNING"
        elif cmd == "STOP" and s == "RUNNING":
            nxt = "STOPPING"
        elif cmd == "RESET" and (s in ("CONFIGURED", "QUIESCENT")
                                 or (s == "FAULT" and self.mem_quiescent(mem_quiescent))):
            nxt = "DISABLED"
        if nxt is None:
            self.cmd_err = True
            return False
        if cmd == "RESET":
            self.resets += 1
        self.state = nxt
        return True

    def fault(self, cls: str, *, mid_input: bool = False) -> None:
        """A fault-class error. Only the first fault changes the queue: it
        sets FAULT_CLASS before the FAULT notification. A later one changes
        nothing here (FaultRecord records it separately). CONFIGURED and
        QUIESCENT have no AXI work, so only an illegal doorbell faults
        them; DISABLED ignores doorbells and cannot fault."""
        errclass = self.abi.enums["errclass"]
        if cls not in errclass.values or not errclass.extra.get(cls, {}).get("fault"):
            raise ValueError(f"{cls!r} is not a fault class")
        idle = self.state in ("CONFIGURED", "QUIESCENT")
        if self.state == "DISABLED" or (idle and cls != "SEQ_ILLEGAL"):
            raise ValueError(f"{cls} cannot occur in {self.state}")
        if idle or self.state in ("RUNNING", "STOPPING"):
            self.idle_fault = idle
            self.state = "FAULT"
            self.fault_class = cls
            self.fault_irq = True
            if self.qtype not in self.STREAM_OUT and mid_input:
                self.resync = True

    def step(self, *, mem_quiescent: bool, stream_boundary: bool, mid_input: bool = False) -> None:
        """Advance autonomous transitions (STOPPING completes). Called
        every cycle.

        stream_boundary: an output queue's stream is between packets/frames.
        mid_input: a receive queue's input is inside a packet/frame.
        """
        if self.state != "STOPPING":
            return
        if self.qtype not in self.STREAM_OUT and mid_input:
            # flush starts resynchronisation at once, not at QUIESCENT
            # (movers.md section 9): the tail must never start a new packet
            self.resync = True
        if not mem_quiescent:
            return
        if self.qtype in self.STREAM_OUT and not stream_boundary:
            return
        self.state = "QUIESCENT"
        self.stopped_irq = True

    def input_boundary(self) -> None:
        """The receive input reached a packet end / frame start: resync done."""
        self.resync = False
