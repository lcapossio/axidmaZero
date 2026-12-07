# axidmaZero - TX completion (docs/abi.md sections 9 and 12)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""What each segment of a TX packet reports in its CQ entry, and when.

A packet completes once the TX packet buffer has reported it (``done``:
its TLAST left the stream, or ``done_drop``: it was dropped) and every
read command issued for it has returned its result. Completions follow
the buffer, not the results: the buffer reports packets in admission
order, so the CQ stays in SQ order without reordering.

Conventions (abi.md leaves them to the implementation):

- ``ACTUAL_BYTES`` is the bytes the read results report for the segment,
  0 for a segment whose reads were never issued.
- ``PACKET_BYTES`` (``EOF`` entry only) is the bytes the stream carried,
  saturating, and 0 for a packet that was dropped.
- A payload read error sets ``ERROR`` and ``CLASS`` on its own segment
  (``AXI_RD_PAYLOAD``, or ``BOUNDS`` for an address window violation).
  Without ``NONHALT``, and always for ``BOUNDS``, the first one faults the
  queue at that segment: younger segments of the packet are cancelled. A
  packet not sent (SAF error drop, ``flush`` on FAULT) that completes
  while the queue is in FAULT gives its other owed segments ``ABORTED``;
  the faulting segment itself has ``ERROR`` only.
- With ``NONHALT`` a SAF error drop is a packet result, not an abort: the
  failing segment has ``ERROR``, the others none, ``PACKET_BYTES`` 0.
- STOP sends the packets already admitted (they finish before
  ``QUIESCENT``); only the fetched segments of a packet whose ``EOP`` never
  came complete with ``ABORTED``. Open (architecture.md section 18,
  decision 4): abi.md does not say whether STOP sends or aborts them.
- On FAULT, an admitted packet none of whose reads were issued completes
  at once with ``ABORTED`` (``rsv_undo`` in the buffer), and every packet
  not yet offered to the stream is dropped (``flush``).
"""

from __future__ import annotations

from dataclasses import dataclass, field

from .abi import ABI, load_abi
from .queue import CqPublisher
from .seq import MASK32

SENT = "sent"                    # done: the packet left the stream
DROPPED = "dropped"              # done_drop: SAF error or flush


@dataclass
class Segment:
    seq: int                     # SQ sequence
    cookie: int = 0
    sop: bool = True
    eop: bool = True
    nbytes: int = 0              # LENGTH
    read_bytes: int = 0          # from the read results
    err: str | None = None       # payload read error class


def status_word(abi: ABI, **flags: int) -> int:
    word = 0
    for name, value in flags.items():
        word |= ABI.field_of(abi.cq_status, name).put(value)
    return word


def tx_entries(segs: list[Segment], outcome: str | None, *, stream_bytes: int = 0,
               aborted: bool = False, fault_seq: int | None = None, epoch: int = 0,
               abi: ABI | None = None) -> list[dict[str, int]]:
    """CQ entries (field dicts of abi.pkt_cq) of a packet's segments, oldest
    first. ``outcome`` is SENT, DROPPED, or None for a packet that never
    reached the buffer (rejected or unadmitted segments, unissued reads).
    ``aborted``: retired by STOP or FAULT without being sent; every segment
    but the queue's faulting entry ``fault_seq`` gets ABORTED. Which entries
    are owed is the publisher's business (younger ones are cancelled there).
    CQ_SEQ equals SQ_SEQ: both count from 0 at CONFIGURE (abi.md section 8)."""
    abi = abi or load_abi()
    cls = abi.enums["errclass"]
    out = []
    for s in segs:
        flags = {"SOF": int(s.sop), "EOF": int(s.eop)}
        if s.err is not None:
            flags.update(ERROR=1, CLASS=cls[s.err])
        if aborted and s.seq != fault_seq:
            flags["ABORTED"] = 1
        pkt = min(stream_bytes, MASK32) if s.eop and outcome == SENT else 0
        out.append({
            "COOKIE": s.cookie,
            "SQ_SEQ": s.seq & MASK32,
            "ACTUAL_BYTES": s.read_bytes,
            "PACKET_BYTES": pkt,
            "METADATA": 0,
            "EPOCH": epoch,
            "STATUS": status_word(abi, **flags),
            "CQ_SEQ": s.seq & MASK32,
        })
    return out


@dataclass
class _Packet:
    segs: list[Segment]
    issued: bool = False
    pending: int = 0                 # read results still to come
    outcome: str | None = None
    stream_bytes: int = 0


@dataclass
class TxCompleter:
    """Per-queue TX completion against a CqPublisher whose credits hold one
    reserved slot per admitted segment (CqCredits.admit).

    A packet's owed entries form one publication group (axidmaz_cq_pub's
    cpl_last): its EOF entry ends it, or its last owed entry when the FAULT
    boundary cuts it; a rejected or STOP-aborted packet ends at its last
    entry. ``published()`` is the producer one status update may publish:
    the end of the last whole group written."""

    pub: CqPublisher
    nonhalt: bool = False
    epoch: int = 0
    abi: ABI = field(default_factory=load_abi)
    packets: list[_Packet] = field(default_factory=list)    # admitted, not completed
    entries: dict[int, dict[str, int]] = field(default_factory=dict)
    group_ends: set[int] = field(default_factory=set)       # owed entries that end a group
    fault_seq: int | None = None
    trace: list[tuple] = field(default_factory=list)          # pubcheck events
    last_end: int | None = None                               # newest group end written

    @property
    def faulted(self) -> bool:
        return self.pub.end is not None

    def halts(self, err: str) -> bool:
        """NONHALT reports only payload AXI errors per entry; BOUNDS (an
        address window violation) always halts (abi.md section 3)."""
        return not (self.nonhalt and err == "AXI_RD_PAYLOAD")

    def admit(self, segs: list[Segment]) -> None:
        """A packet admitted (its CQ slots already reserved), in SQ order."""
        self.packets.append(_Packet(segs))

    def issue(self) -> _Packet:
        """The oldest admitted packet without reads: reserve it in the buffer
        and issue one command per segment. Never after FAULT."""
        assert not self.faulted, "no payload work is issued after FAULT"
        p = next(p for p in self.packets if not p.issued)
        p.issued, p.pending = True, len(p.segs)
        return p

    def result(self, seq: int, read_bytes: int, err: str | None = None) -> None:
        """A read command's result. An error that halts faults the queue at
        its segment (the first fault decides)."""
        p, s = next((p, s) for p in self.packets for s in p.segs if s.seq == seq)
        assert p.issued and p.pending > 0
        s.read_bytes, s.err = read_bytes, err
        p.pending -= 1
        if err is not None and self.halts(err):
            self.fault(seq)
        self._retire()

    def fault(self, seq: int | None) -> None:
        if self.pub.fault(seq) and seq is not None:
            self.fault_seq = seq
        # rsv_undo: admitted packets with no reads issued complete now
        for p in self.packets:
            if not p.issued:
                p.outcome = DROPPED
        self._retire()

    def done(self, dropped: bool, stream_bytes: int = 0) -> None:
        """The buffer's done for its oldest packet (done_drop if dropped)."""
        p = next(p for p in self.packets if p.issued and p.outcome is None)
        p.outcome = DROPPED if dropped else SENT
        p.stream_bytes = stream_bytes
        self._retire()

    def _retire(self) -> None:
        # A packet not sent is ABORTED if the queue is in FAULT when it
        # completes: its error result may come after its done_drop.
        while self.packets and self.packets[0].outcome is not None and self.packets[0].pending == 0:
            p = self.packets.pop(0)
            ents = tx_entries(p.segs, p.outcome if p.issued else None, stream_bytes=p.stream_bytes,
                              aborted=self.faulted and p.outcome != SENT, fault_seq=self.fault_seq,
                              epoch=self.epoch, abi=self.abi)
            self._group(p.segs, ents, reserved=True)

    def _group(self, segs: list[Segment], ents: list[dict[str, int]], reserved: bool = False) -> None:
        last = None
        for s, e in zip(segs, ents):
            if self.pub._owed_seq(s.seq) and not self.pub.ended:
                self.entries[s.seq & MASK32] = e
                self.trace.append(("payload_done", s.seq & MASK32))
                last = s.seq & MASK32
            self.pub.complete(s.seq, reserved=reserved)
        if last is not None:
            self.group_ends.add(last)

    def step(self) -> list[dict[str, int]]:
        """Write what the CQ allows; return the entries written, in order."""
        first = self.pub.next_seq
        n = self.pub.step()
        out = [self.entries.pop((first + i) & MASK32) for i in range(n)]
        for e in out:
            self.trace.append(("cq_done", e["CQ_SEQ"], e["SQ_SEQ"]))
            if e["CQ_SEQ"] in self.group_ends:
                self.group_ends.discard(e["CQ_SEQ"])
                self.trace.append(("group_end", e["CQ_SEQ"]))
                self.last_end = e["CQ_SEQ"]
        return out

    def published(self) -> int | None:
        """CQ_PRODUCER a status update may publish now (whole groups only)."""
        return None if self.last_end is None else (self.last_end + 1) & MASK32

    def stop_unadmitted(self, segs: list[Segment]) -> None:
        """STOP: the fetched segments of a packet whose EOP never came."""
        self._group(segs, tx_entries(segs, None, aborted=True, epoch=self.epoch, abi=self.abi))

    def reject(self, segs: list[Segment], cls: str) -> None:
        """Validation fault on the last of ``segs`` (a packet not admitted):
        the earlier segments complete with ABORTED, the rejected one with
        ERROR and its class."""
        segs[-1].err = cls
        self.fault(segs[-1].seq)
        self._group(segs, tx_entries(segs, None, aborted=True, fault_seq=segs[-1].seq,
                                     epoch=self.epoch, abi=self.abi))
