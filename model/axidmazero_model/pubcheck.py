# axidmaZero - completion publication order checker (docs/abi.md, "Publication order")
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Check a trace of AXI writes and interrupts for ordering bugs.

Events, in time order:
  ("payload_done", sq_seq)          all payload accesses of an entry retired
  ("cq_issue", cq_seq, sq_seq)      a CQ entry write was issued (AW sent); optional
  ("cq_done", cq_seq, sq_seq)       a CQ entry write retired (BRESP received)
  ("status_issue", cq_producer)     a status-record write was issued; optional
  ("status_done", cq_producer)      a status-record write retired
  ("group_end", cq_seq)             CQ entry cq_seq ends a publication group
  ("arm", expected_consumer)        software wrote IRQ_ARM
  ("irq",)                          a completion (IRQ_STATUS.CQ) interrupt was raised

Rules:
- CQ entry n reports SQ entry n: sq_seq - sq_start == cq_seq - cq_start (mod 2^32).
  Each CQ entry is written once, so no SQ entry is retired twice.
- A CQ write is issued only after its payload retired; a status write is
  issued only after every CQ entry it covers retired. When issue events are
  absent the same rules are checked at retirement.
- The published producer never moves backwards.
- With ``groups``, a status write publishes whole groups only: its
  producer follows a ``group_end`` entry (abi.md section 9: one status
  update publishes all of a TX packet's entries).
- A completion interrupt is legal only while armed and only when the
  published producer differs from the armed consumer; it disarms.

State is bounded: entries are forgotten once a status write publishes them.
"""

from __future__ import annotations

from .seq import MASK32, diff


class PublicationError(AssertionError):
    pass


def check(trace: list[tuple], *, sq_start: int = 0, cq_start: int = 0, groups: bool = False) -> None:
    payload_done: set[int] = set()
    ends: set[int] = set()  # producer values at group ends
    cq_done: set[int] = set()
    published = cq_start   # producer value of the last completed status write
    armed = False
    expect = 0             # consumer value software armed with

    def covered(i: int, producer: int, what: str) -> None:
        if diff(producer, published) >= (1 << 31):
            raise PublicationError(f"event {i}: status producer moved backwards")
        for k in range(diff(producer, published)):
            s = (published + k) & MASK32
            if s not in cq_done:
                raise PublicationError(f"event {i}: producer {producer} {what} before CQ {s}")
        if groups and producer != published and producer not in ends:
            raise PublicationError(f"event {i}: producer {producer} {what} inside a publication group")

    def cq_event(i: int, cq_seq: int, sq_seq: int, what: str) -> None:
        if diff(sq_seq, sq_start) != diff(cq_seq, cq_start):
            raise PublicationError(f"event {i}: CQ {cq_seq} reports SQ {sq_seq}, expected "
                                   f"SQ {(sq_start + diff(cq_seq, cq_start)) & MASK32}")
        if diff(cq_seq, published) >= (1 << 31) or cq_seq in cq_done:
            raise PublicationError(f"event {i}: CQ {cq_seq} written twice")
        if sq_seq not in payload_done:
            raise PublicationError(f"event {i}: CQ {cq_seq} {what} before payload of SQ {sq_seq}")

    for i, ev in enumerate(trace):
        kind = ev[0]
        if kind == "payload_done":
            payload_done.add(ev[1])
        elif kind == "cq_issue":
            cq_event(i, ev[1], ev[2], "issued")
        elif kind == "cq_done":
            cq_event(i, ev[1], ev[2], "written")
            cq_done.add(ev[1])
        elif kind == "group_end":
            ends.add((ev[1] + 1) & MASK32)
        elif kind == "status_issue":
            covered(i, ev[1], "issued")
        elif kind == "status_done":
            covered(i, ev[1], "published")
            for k in range(diff(ev[1], published)):
                s = (published + k) & MASK32
                cq_done.discard(s)
                payload_done.discard((sq_start + diff(s, cq_start)) & MASK32)
            published = ev[1]
            ends = {e for e in ends if 0 < diff(e, published) < (1 << 31)}
        elif kind == "arm":
            armed, expect = True, ev[1]
        elif kind == "irq":
            if not armed:
                raise PublicationError(f"event {i}: interrupt while not armed")
            if diff(published, expect) == 0:
                raise PublicationError(f"event {i}: interrupt with nothing published beyond the armed consumer")
            armed = False
        else:
            raise ValueError(f"unknown event {ev!r}")
