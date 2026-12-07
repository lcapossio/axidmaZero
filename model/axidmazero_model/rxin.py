# axidmaZero - PKT_RX input admission and starvation counters (docs/abi.md sections 7, 9, 12)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""What a PKT_RX queue does with each offered input beat, the RX offset
accounting, and the DROP_NORES / NORES_CYCLES counters.

The model works per packet and per cycle. It covers the single-buffer
policy; a SPILL continuation waiting for its next buffer is not modelled.
"""

from __future__ import annotations

from .queue import QueueFsm

MASK64 = (1 << 64) - 1

PLACE = "place"                  # a mover command takes the beat
DROP = "drop"                    # accepted and discarded
HOLD = "hold"                    # backpressure: the beat stays offered


class RxInput:
    """Admission of a PKT_RX queue's input stream.

    Call ``beat`` once for every core clock cycle with a beat offered
    (TVALID). A held beat is offered again on the next cycle.
    """

    def __init__(self, q: QueueFsm, *, drain: bool = True, counter_bits: int = 64):
        """counter_bits: COUNTER_INFO.COUNTER_BITS (0 = no CAPS0.COUNTERS:
        the counters do not exist and stay 0)."""
        if q.qtype != "PKT_RX":
            raise ValueError("RxInput models PKT_RX queues only")
        self.q = q
        self.drain = drain
        self._mask = counter_mask(counter_bits)
        self._packet: str | None = None    # PLACE, "nores", "idle", "trunc" or None between packets
        self.drop_nores = 0
        self.nores_cycles = 0
        self._resets = q.resets

    def _reset_counters(self) -> None:
        # an accepted queue RESET clears the counters (abi.md section 7),
        # not the admission or resynchronisation state
        if self.q.resets != self._resets:
            self._resets = self.q.resets
            self.drop_nores = self.nores_cycles = 0

    @property
    def mid_packet(self) -> bool:
        """The input is inside a packet (QueueFsm's mid_input)."""
        return self._packet is not None or self.q.resync

    def truncate(self) -> None:
        """The packet being placed overflowed its buffer: drop its tail."""
        if self._packet != PLACE:
            raise ValueError("only a packet being placed can be truncated")
        self._packet = "trunc"

    def beat(self, *, last: bool, sq_entry: bool = True, cq_credit: bool = True) -> str:
        """One cycle with a beat offered; ``last`` is TLAST. sq_entry and
        cq_credit: the queue has a fetched SQ entry and a CQ credit for a
        new packet (looked at only at a packet start)."""
        q = self.q
        self._reset_counters()
        running = q.state == "RUNNING"
        if self._packet is not None and q.state in ("STOPPING", "FAULT"):
            q.resync = True        # flush caught the packet: resync starts at once
            self._packet = None
        if q.resync or self._packet == "trunc":
            # A tail is never placed and never counts. A RUNNING queue always
            # takes it, or a source held mid-packet could never reach TLAST.
            if not (running or self.drain):
                return HOLD
            if last:
                q.input_boundary()
                self._packet = None
            return DROP
        if self._packet is None:
            if running and sq_entry and cq_credit:
                self._packet = PLACE
            elif self.drain:
                # whole packet dropped; only starvation of a RUNNING queue counts
                self._packet = "nores" if running else "idle"
                if running:
                    self.drop_nores = (self.drop_nores + 1) & self._mask
            else:
                if running:
                    self.nores_cycles = (self.nores_cycles + 1) & self._mask
                return HOLD
        action = PLACE if self._packet == PLACE else DROP
        if self._packet == "nores" and running:
            self.nores_cycles = (self.nores_cycles + 1) & self._mask
        if last:
            self._packet = None
        return action

    def counters(self) -> dict[str, int]:
        self._reset_counters()
        return {"DROP_NORES": self.drop_nores, "NORES_CYCLES": self.nores_cycles}


def counter_mask(counter_bits: int) -> int:
    """Implemented bits of a queue counter (abi.md COUNTER_INFO)."""
    if counter_bits != 0 and not 32 <= counter_bits <= 64:
        raise ValueError("COUNTER_BITS is 0 or 32..64")
    return (1 << counter_bits) - 1


class CounterSnapshot:
    """CNT_SNAPSHOT latches every counter of the queue at once; LO (+0) and
    HI (+4) then read the latched value, so a carry out of bit 31 between
    the two reads cannot tear it. A counter is 64 bits in the map with
    COUNTER_BITS implemented; the bits above read 0. Without
    CAPS0.COUNTERS (counter_bits = 0) the snapshot is ignored and every
    counter reads 0. An accepted queue RESET, GLOBAL_CTRL.RESET and the
    core reset clear the snapshot with the counters (abi.md section 7)."""

    def __init__(self, counter_bits: int = 64) -> None:
        self._mask = counter_mask(counter_bits)
        self._latched: dict[str, int] = {}

    def latch(self, counters: dict[str, int]) -> None:
        if self._mask:
            self._latched = {k: v & self._mask for k, v in counters.items()}

    def clear(self) -> None:
        self._latched = {}

    def read(self, name: str, *, hi: bool) -> int:
        v = self._latched.get(name, 0)
        return v >> 32 if hi else v & 0xFFFF_FFFF


def rx_actual_bytes(mover_bytes: list[int], rx_offset: int) -> int:
    """ACTUAL_BYTES of an RX packet, from the BYTES (bytes consumed) of its
    mover commands in order (docs/movers.md section 11). The offset sits in
    the first beat, so the first command consumed all of it or nothing: it
    is subtracted once if that command consumed anything. A command
    flushed by STOP or FAULT before the first beat consumed nothing,
    offset included. A WINDOW result consumes its source but writes nothing, so on
    an ERROR entry this is the bytes taken from the stream (abi.md
    section 9)."""
    if not mover_bytes:
        raise ValueError("a packet has at least one mover command")
    first = mover_bytes[0]
    if 0 < first < rx_offset:
        raise ValueError(f"first command consumed {first} bytes, part of a {rx_offset}-byte offset")
    if not first and any(mover_bytes):
        raise ValueError("commands after a flushed first command retire with BYTES = 0")
    return sum(mover_bytes) - (rx_offset if first else 0)
