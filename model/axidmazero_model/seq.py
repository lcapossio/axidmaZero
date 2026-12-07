# axidmaZero - ring sequence arithmetic (docs/abi.md, "Rings and sequences")
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""32-bit modulo sequence rules shared by hardware, drivers and the model.

A producer is the sequence of the next slot to publish, a consumer the
sequence of the next slot to consume. Ring sizes are at most 2^16 entries,
so occupancy is always far below 2^31 and modulo differences are unambiguous.
"""

MASK32 = 0xFFFFFFFF


def diff(a: int, b: int) -> int:
    """(a - b) mod 2^32."""
    return (a - b) & MASK32


def ring_index(seq: int, log2_entries: int) -> int:
    """Slot of a sequence number in a ring of 2^log2_entries entries."""
    return seq & ((1 << log2_entries) - 1)


def occupancy(producer: int, consumer: int) -> int:
    return diff(producer, consumer)


def sq_producer_legal(new: int, producer: int, consumer: int, entries: int) -> bool:
    """A new SQ producer is legal if it does not move backwards and the ring
    does not overflow: occupancy(producer, consumer) + advance <= entries.
    Rewriting the current value is legal (a no-op)."""
    if new >> 32 or new < 0:
        return False
    occ = occupancy(producer, consumer)
    if occ > entries:
        raise ValueError("invariant broken: occupancy exceeds ring size")
    return occ + diff(new, producer) <= entries


def cq_consumer_legal(new: int, consumer: int, issued: int) -> bool:
    """A new CQ consumer may not pass the CQ producer of the latest status
    write issued: software may consume up to any producer it reads in the
    status record, which can be visible before the write's response (and
    the CQ_PRODUCER register) confirm it (abi.md section 5)."""
    if new >> 32 or new < 0:
        return False
    return diff(new, consumer) <= diff(issued, consumer)


def cq_arm_fires(armed: int, producer: int, issued: int) -> bool:
    """An armed CQ notification fires when the confirmed producer differs
    from the armed value, unless the armed value is ahead of it within the
    latest status write issued (software armed with a producer it read in
    memory before the confirmation; abi.md section 11)."""
    lead = diff(armed, producer)
    return lead != 0 and lead > diff(issued, producer)


def cq_free(producer: int, consumer: int, entries: int) -> int:
    """CQ credits available to hardware."""
    occ = occupancy(producer, consumer)
    if occ > entries:
        raise ValueError("invariant broken: CQ occupancy exceeds ring size")
    return entries - occ
