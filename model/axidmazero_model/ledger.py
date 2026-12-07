# axidmaZero - buffer reclamation / cancellation ledger (docs/abi.md, "Buffer ownership")
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Who owns each submitted buffer, and when software may reuse it."""

from __future__ import annotations

from .seq import diff

COMPLETED = "COMPLETED"          # CQ entry published: software owns it again
UNFETCHED = "UNFETCHED"          # never fetched by hardware
IN_HARDWARE = "IN_HARDWARE"      # fetched, no published CQ entry


def classify(seq: int, sq_consumer: int, sq_producer: int, completed: set[int]) -> str:
    """Classify an SQ entry published at ``seq`` (seq before sq_producer)."""
    if seq in completed:
        return COMPLETED
    if diff(seq, sq_consumer) < diff(sq_producer, sq_consumer):
        return UNFETCHED
    return IN_HARDWARE


def reclaimable(seq: int, *, state: str, mem_quiescent: bool, sq_consumer: int,
                sq_producer: int, completed: set[int]) -> bool:
    """Software may reuse the buffer of entry ``seq``.

    Rule (a): its CQ entry is published. This is irrevocable and holds in
    every state, FAULT included.
    Rule (b): the queue is DISABLED after an accepted RESET (RESET needs
    MEM_QUIESCENT, and it cancels every entry without a published CQ entry).
    Nothing else: an unfetched entry is still owned by hardware in
    QUIESCENT (ENABLE resumes fetching it) and in FAULT.
    An epoch change alone never makes a buffer reclaimable.
    """
    if classify(seq, sq_consumer, sq_producer, completed) == COMPLETED:
        return True
    return state == "DISABLED"
