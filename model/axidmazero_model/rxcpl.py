# axidmaZero - RX completion and payload pieces (docs/abi.md sections 9 and 12)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""What each PKT_RX entry reports in its CQ entry, and when, for the
single-buffer policy; and the CHUNK pieces of the RX scheduler on a shared
write mover (docs/movers.md section 10).

The RX path (architecture.md section 9, RX payload path):

    stream -> RX port (admission, cut, packer) -> byte FIFO -> pieces -> write mover

- Admission is at a packet's first offered beat (``rxin.RxInput``): PLACE
  takes the oldest fetched SQ entry and one CQ slot.
- The port **cuts** a placed packet at its input, so every byte it takes
  (the RX offset included) goes to the buffer:
  - at the buffer budget (``rx_budget``): the beat that reaches it ends
    the packet in the FIFO (END on a beat with bytes); the rest is
    dropped up to its TLAST, ``TRUNCATED`` if it held bytes;
  - on STOP or a fault, the entry in progress (placing, or dropping its
    truncated tail): ``ABORTED``, and ``TRUNCATED`` because it held data
    (a placed packet's first beat always holds data or is an empty TLAST,
    which ends it); the input then resynchronises (abi.md section 12).
  An entry completes once its packet's TLAST was taken, or the cut: a
  truncated entry waits for its tail, whose bytes and error flag it
  reports.
  The FIFO thus holds whole packets, each ending in an END beat, and
  pieces never carry ``TRUNC``: the write mover's drop path is unused.
- Once a packet's first beat is taken, all of it is written, offset
  included, unless its entry is cancelled or has ``ERROR`` (abi.md
  section 9, RX offset). A packet that completed on the input before a
  STOP or a fault is placed and completes normally: it was not in
  progress on the input.

Conventions (abi.md leaves them to the implementation):

- ``ACTUAL_BYTES`` is the bytes the piece results consumed, the offset
  subtracted once (``rxin.rx_actual_bytes``): the bytes taken on a good
  entry, the bytes taken for the buffer on an ``ERROR`` entry.
- ``PACKET_BYTES`` is the bytes of the packet the input saw up to its
  TLAST or its cut, offset excluded, saturating; 0 for an entry that
  never took a beat.
- ``METADATA`` is 0 (no captured sidebands yet: open decision 16).
- A payload write error sets ``ERROR`` and ``CLASS`` (``AXI_WR_PAYLOAD``,
  or ``BOUNDS`` for an address window violation). Without ``NONHALT``,
  and always for ``BOUNDS``, the first one faults the queue at that
  entry: no more pieces are issued for it, the rest of its bytes leave
  the FIFO unwritten, and its pieces already issued still retire.
- STOP retires the fetched entries no packet was admitted to with
  ``ABORTED`` (stage 1 policy, open decision 17; the TX scheduler does
  the same with the fetched entries of a cut packet).
- After a fault, entries younger than the boundary are cancelled: their
  bytes leave the FIFO unwritten and no piece is issued for them.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from .abi import ABI, load_abi
from .queue import CqPublisher
from .rxin import rx_actual_bytes
from .seq import MASK32
from .txcpl import status_word


def rx_budget(length: int, rx_offset: int, max_packet: int, max_len: int) -> int:
    """Bytes the RX port may put in one buffer, the offset included:
    LENGTH, or the offset plus the packet limit (MAX_PACKET, 0 = MAX_LEN,
    never above MAX_LEN) if smaller (abi.md section 9: the limits count
    packet bytes only)."""
    if length <= rx_offset:
        raise ValueError("LENGTH <= RX_OFFSET is DESC_MALFORMED")
    limit = min(max_len, max_packet) if max_packet else max_len
    return min(length, rx_offset + limit)


@dataclass
class RxInputPacket:
    """The RX port's view of one placed packet: what it puts in the FIFO
    and what the entry reports about the stream."""

    budget: int                      # rx_budget, offset included
    rx_offset: int = 0
    placed: int = 0                  # bytes into the FIFO, offset included
    seen: int = 0                    # packet bytes seen, offset excluded (saturating)
    bad: bool = False                # a beat carried the error flag
    truncated: bool = False
    cut: bool = False                # cut by STOP or a fault
    ended: bool = False              # END is in the FIFO (pieces can finish)
    final: bool = False              # TLAST taken or cut (the entry can complete)

    def __post_init__(self) -> None:
        self.placed = self.rx_offset

    def beat(self, nbytes: int, *, err: bool = False, last: bool = False) -> int:
        """A stream beat taken for this packet (placed, or its tail dropped
        after a truncation); returns the bytes that go to the FIFO."""
        assert not self.final, "packet already over"
        self.seen = min(self.seen + nbytes, MASK32)
        self.bad = self.bad or err
        take = 0
        if not self.ended:
            take = min(nbytes, self.budget - self.placed)
            self.placed += take
            if take < nbytes:
                self.truncated = True
            if last or self.placed == self.budget:
                self.ended = True
        elif nbytes:
            self.truncated = True               # the tail held bytes
        self.final = last
        return take

    @property
    def tail(self) -> bool:
        """The input is dropping this packet's tail (up to TLAST)."""
        return self.ended and not self.final

    def cut_now(self) -> None:
        """STOP or a fault while the packet is on the input (placing, or
        dropping its tail): END now if not there yet; the entry completes
        with what the input saw so far."""
        if not self.final:
            self.cut = self.ended = self.final = True

    @property
    def empty(self) -> bool:
        return self.final and not self.cut and self.seen == 0 and not self.truncated


def next_piece(*, total: int | None, avail: int, planned: int, budget: int, chunk: int,
               issued_any: bool) -> int | None:
    """LEN of the next piece of a packet, or None (wait, or nothing left).

    ``total``: the packet's bytes in the FIFO, offset included, once its
    END is there (None before). ``avail``: its bytes in the FIFO not yet
    planned. ``planned``: bytes covered by pieces already issued.

    A piece ends at LEN (``chunk`` bytes, a multiple of the bus width, all
    in the FIFO and none of them END unless the packet is exactly that
    long) or at the packet's END (the last piece, whose LEN is what the
    buffer still allows, at most ``chunk``, so the window check covers
    only the buffer). An empty packet (no bytes, no offset) still gets one
    piece to consume its empty END beat."""
    if total is not None:
        rest = total - planned
        if rest > chunk:
            return chunk
        if rest > 0 or not issued_any:
            return min(chunk, budget - planned)
        return None
    return chunk if avail >= chunk else None


def plan_pieces(total: int, budget: int, chunk: int) -> list[int]:
    """Every piece LEN of a packet whose END is already in the FIFO."""
    out: list[int] = []
    planned = 0
    while True:
        n = next_piece(total=total, avail=total - planned, planned=planned, budget=budget,
                       chunk=chunk, issued_any=bool(out))
        if n is None:
            return out
        out.append(n)
        planned += n


def rx_entry(seq: int, *, cookie: int = 0, pkt: RxInputPacket | None = None,
             piece_bytes: list[int] | None = None, err: str | None = None,
             aborted: bool = False, rx_offset: int = 0, epoch: int = 0,
             abi: ABI | None = None) -> dict[str, int]:
    """The CQ entry (field dict of abi.pkt_cq) of a single-buffer RX entry.
    ``pkt`` is None for an entry that never took a beat (retired by STOP
    or a fault before its packet started); ``piece_bytes`` the BYTES of
    its piece results in order; ``err`` its payload error class;
    ``aborted`` set for an entry retired by STOP or FAULT (the faulting
    entry itself has ERROR only)."""
    abi = abi or load_abi()
    cls = abi.enums["errclass"]
    flags = {"SOF": 1, "EOF": 1}
    actual = packet = 0
    if pkt is not None:
        actual = rx_actual_bytes(piece_bytes or [0], rx_offset)
        packet = pkt.seen
        if pkt.bad or pkt.empty:
            flags["BAD_FRAME"] = 1
        if pkt.truncated or pkt.cut:
            flags["TRUNCATED"] = 1
        aborted = aborted or pkt.cut
    if err is not None:
        flags.update(ERROR=1, CLASS=cls[err])
    elif aborted:
        flags["ABORTED"] = 1
    return {
        "COOKIE": cookie,
        "SQ_SEQ": seq & MASK32,
        "ACTUAL_BYTES": actual,
        "PACKET_BYTES": packet,
        "METADATA": 0,
        "EPOCH": epoch,
        "STATUS": status_word(abi, **flags),
        "CQ_SEQ": seq & MASK32,
    }


@dataclass
class _Entry:
    seq: int
    cookie: int
    budget: int
    pkt: RxInputPacket | None = None
    planned: int = 0
    pieces: list[int] = field(default_factory=list)      # issued LENs
    results: list[int] = field(default_factory=list)     # BYTES
    err: str | None = None
    stopped: bool = False            # no more pieces (fault boundary, own error)
    unstarted: bool = False          # retired by STOP before any beat


@dataclass
class RxCompleter:
    """Per-queue RX completion against a CqPublisher whose credits hold
    one reserved slot per admitted entry. Every RX entry is its own
    publication group (axidmaz_cq_pub's cpl_last).

    Entries complete in admission (SQ) order once their input has ended
    (END in the FIFO, or never started), every piece they need is issued
    or no longer allowed, and every issued piece has its result."""

    pub: CqPublisher
    chunk: int
    rx_offset: int = 0
    nonhalt: bool = False
    epoch: int = 0
    abi: ABI = field(default_factory=load_abi)
    entries: list[_Entry] = field(default_factory=list)   # admitted, not completed
    written: dict[int, dict[str, int]] = field(default_factory=dict)
    fault_seq: int | None = None
    trace: list[tuple] = field(default_factory=list)

    @property
    def faulted(self) -> bool:
        return self.pub.end is not None

    def halts(self, err: str) -> bool:
        return not (self.nonhalt and err == "AXI_WR_PAYLOAD")

    def admit(self, seq: int, cookie: int, budget: int) -> RxInputPacket:
        """A packet's first beat takes the oldest fetched entry (its CQ slot
        already reserved). Feed its beats to the returned packet."""
        assert not self.faulted, "nothing is admitted after FAULT"
        e = _Entry(seq & MASK32, cookie, budget, RxInputPacket(budget, self.rx_offset))
        self.entries.append(e)
        return e.pkt

    def stop_unstarted(self, seq: int, cookie: int) -> None:
        """STOP (or a fault boundary after it): a fetched entry no packet
        was admitted to completes ABORTED, with no payload work."""
        e = _Entry(seq & MASK32, cookie, 0, unstarted=True)
        self.entries.append(e)
        self._retire()

    def _owed(self, e: _Entry) -> bool:
        return self.pub._owed_seq(e.seq) and not self.pub.ended

    def can_issue(self, e: _Entry) -> bool:
        return not e.stopped and e.pkt is not None and (not self.faulted or self._owed(e)) \
            and not (self.faulted and e.seq == self.fault_seq)

    def issue(self) -> tuple[_Entry, int] | None:
        """The next piece (entry, LEN) in SQ order, if one may go now."""
        for e in self.entries:
            if not self.can_issue(e):
                continue
            p = e.pkt
            total = p.placed if p.ended else None
            n = next_piece(total=total, avail=p.placed - e.planned, planned=e.planned,
                           budget=e.budget, chunk=self.chunk, issued_any=bool(e.pieces))
            if n is None:
                if p.ended:
                    continue                  # all issued; a younger entry may go
                return None                   # pieces go in SQ order
            e.pieces.append(n)
            e.planned += n
            return e, n
        return None

    def result(self, seq: int, nbytes: int, err: str | None = None) -> None:
        """A piece's result, in issue order."""
        e = next(e for e in self.entries if e.seq == seq & MASK32)
        assert len(e.results) < len(e.pieces)
        e.results.append(nbytes)
        if err is not None:
            e.err = e.err or err
            if self.halts(err):
                e.stopped = True
                self.fault(e.seq)
        self._retire()

    def fault(self, seq: int | None) -> None:
        """The first fault decides the boundary; an entry on the input is
        cut, cancelled entries stop issuing."""
        if self.pub.fault(seq) and seq is not None:
            self.fault_seq = seq & MASK32
        for e in self.entries:
            if e.pkt is not None:
                e.pkt.cut_now()
            if not self._owed(e) or e.seq == self.fault_seq:
                e.stopped = True
        self._retire()

    def stop(self) -> None:
        """STOP: the entry in progress on the input is cut."""
        for e in self.entries:
            if e.pkt is not None:
                e.pkt.cut_now()
        self._retire()

    def _done(self, e: _Entry) -> bool:
        if e.unstarted:
            return True
        if len(e.results) < len(e.pieces) or not e.pkt.final:
            return False
        if e.stopped:
            return True
        return next_piece(total=e.pkt.placed, avail=0, planned=e.planned, budget=e.budget,
                          chunk=self.chunk, issued_any=bool(e.pieces)) is None

    def _retire(self) -> None:
        while self.entries and self._done(self.entries[0]):
            e = self.entries.pop(0)
            ent = rx_entry(e.seq, cookie=e.cookie, pkt=e.pkt, piece_bytes=e.results, err=e.err,
                           aborted=e.unstarted, rx_offset=self.rx_offset, epoch=self.epoch,
                           abi=self.abi)
            if self._owed(e):
                self.written[e.seq] = ent
                self.trace.append(("payload_done", e.seq))
            self.pub.complete(e.seq, reserved=True)

    def step(self) -> list[dict[str, int]]:
        """Write what the CQ allows; return the entries written, in order."""
        first = self.pub.next_seq
        n = self.pub.step()
        out = [self.written.pop((first + i) & MASK32) for i in range(n)]
        for ent in out:
            self.trace.append(("cq_done", ent["CQ_SEQ"], ent["SQ_SEQ"]))
            self.trace.append(("group_end", ent["CQ_SEQ"]))
        return out
