# axidmaZero - descriptor validation rules (docs/abi.md, "Descriptor validation")
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Validation of SQ entries before any payload access.

Every function returns an error class name from the ABI (``"NONE"`` when the
entry is accepted). DESC_MALFORMED means the encoding is invalid on any
build; DESC_UNSUPPORTED means it is valid but this build cannot execute it;
BOUNDS means an address does not fit the implemented address width.
"""

from __future__ import annotations

from dataclasses import dataclass, field

from .abi import ABI, load_abi


@dataclass(frozen=True)
class Build:
    """Build parameters the validation depends on (all advertised in CSRs)."""

    caps: frozenset[str] = frozenset()
    max_len: int = 1 << 16
    p_addr_bits: int = 32
    mm_bytes: int = 8
    max_gather: int = 1
    formats: frozenset[str] = frozenset()
    max_line_bytes: int = 1 << 16     # FRAME_MAX_LINE_BYTES
    max_lines: int = 1 << 16          # FRAME_MAX_LINES

    def __post_init__(self) -> None:
        if not 0 <= self.max_lines <= 1 << 16:
            raise ValueError("FRAME_MAX_LINES is at most 65536: the mover line tag is 16 bits")


def _fits(addr: int, nbytes: int, bits: int) -> bool:
    """addr .. addr + nbytes - 1 is inside a bits-wide address space."""
    return nbytes > 0 and addr >= 0 and addr + nbytes <= (1 << bits)


def _ctrl(abi: ABI, word: int, name: str) -> int:
    return ABI.field_of(abi.pkt_sq_control, name).get(word)


@dataclass
class GatherState:
    """TX packet assembly state across SQ entries (SOP ... EOP)."""

    in_packet: bool = False
    segments: int = 0
    bytes: int = 0
    metadata: int = 0


def validate_pkt_sq(entry: dict[str, int], qtype: str, build: Build,
                    max_packet: int = 0, gather: GatherState | None = None,
                    abi: ABI | None = None, sq_entries: int = 1 << 16, rx_spill: bool = False,
                    cq_entries: int = 1 << 16, rx_offset: int = 0) -> str:
    """Validate one packet SQ entry. ``gather`` is updated for TX queues.

    A gathered packet may not have more segments than MAX_GATHER, than the
    SQ has entries, or than the CQ has entries: its CQ entries are published
    together by one status update, so all of its SQ slots and CQ slots are
    held until the packet completes. A segment without EOP that reaches the
    limit is rejected itself, so a rejected packet never needs more CQ
    entries (ABORTED segments plus the ERROR one) than the limit.

    Without DRE the movers cannot shift bytes (docs/movers.md section 10), so
    a TX segment without EOP and an RX buffer of a SPILL queue (``rx_spill``)
    must hold a whole number of memory words.

    ``rx_offset`` is Q_CFG.RX_OFFSET: an RX buffer must be longer than it.
    """
    abi = abi or load_abi()
    ctrl = entry["CONTROL"]
    if ctrl & abi.pkt_sq_control_reserved:
        return "DESC_MALFORMED"
    if _ctrl(abi, ctrl, "OPCODE") != abi.enums["opcode"]["PKT"]:
        return "DESC_MALFORMED"
    length = entry["LENGTH"]
    if length == 0:
        return "DESC_MALFORMED"
    sop, eop = _ctrl(abi, ctrl, "SOP"), _ctrl(abi, ctrl, "EOP")
    limit = min(build.max_len, max_packet) if max_packet else build.max_len

    if qtype == "PKT_TX":
        if entry["DST_ADDR"] != 0:
            return "DESC_MALFORMED"
        addr = entry["SRC_ADDR"]
    elif qtype == "PKT_RX":
        if entry["SRC_ADDR"] != 0 or entry["METADATA"] != 0 or sop or eop or length <= rx_offset:
            return "DESC_MALFORMED"
        addr = entry["DST_ADDR"]
    else:
        raise ValueError(f"not a packet queue: {qtype}")

    if not _fits(addr, length, build.p_addr_bits):
        return "BOUNDS"
    if "DRE" not in build.caps:
        if addr % build.mm_bytes:
            return "DESC_UNSUPPORTED"
        continued = (qtype == "PKT_TX" and not eop) or (qtype == "PKT_RX" and rx_spill)
        if continued and length % build.mm_bytes:
            return "DESC_UNSUPPORTED"
    # RX LENGTH is buffer capacity: a buffer larger than MAX_LEN is legal.
    if qtype == "PKT_TX":
        if length > build.max_len:
            return "DESC_UNSUPPORTED"
        g = gather if gather is not None else GatherState()
        if "TX_GATHER" not in build.caps and not (sop and eop):
            return "DESC_UNSUPPORTED"
        if g.in_packet == bool(sop):
            # SOP inside a packet (missing EOP) or continuation without SOP
            return "DESC_MALFORMED"
        if sop:
            g.in_packet, g.segments, g.bytes, g.metadata = True, 0, 0, entry["METADATA"]
        elif "TX_METADATA" in build.caps and entry["METADATA"] != g.metadata:
            return "DESC_MALFORMED"        # metadata is packet-constant (ignored without TX_METADATA)
        g.segments += 1
        g.bytes += length
        seg_limit = min(build.max_gather, sq_entries, cq_entries)
        if g.segments > seg_limit or (g.segments == seg_limit and not eop):
            return "DESC_UNSUPPORTED"
        if g.bytes > limit:
            return "DESC_UNSUPPORTED"
        if eop:
            g.in_packet = False
    return "NONE"


def tx_admitted(controls: list[int], abi: ABI | None = None) -> int:
    """Number of published TX entries (CONTROL words, in SQ order) that form
    complete packets: hardware streams a packet only once its EOP entry has
    been published and fetched. Entries after the last EOP wait."""
    abi = abi or load_abi()
    done = 0
    for i, ctrl in enumerate(controls):
        if _ctrl(abi, ctrl, "EOP"):
            done = i + 1
    return done


def frame_span(line_bytes: int, lines: int, stride: int) -> int:
    """Bytes from the first byte of line 0 to the last byte of the last line."""
    return (lines - 1) * stride + line_bytes


def validate_frame_sq(entry: dict[str, int], build: Build, abi: ABI | None = None) -> str:
    """Validate a frame SQ entry (geometry checks are overflow-safe)."""
    abi = abi or load_abi()
    ctrl = entry["CONTROL"]
    if ctrl & ~0x40F & 0xFFFFFFFF:
        return "DESC_MALFORMED"
    if ctrl & 0xF != abi.enums["opcode"]["FRAME"]:
        return "DESC_MALFORMED"
    if entry["FLAGS"] or entry["RSVD0"]:
        return "DESC_MALFORMED"
    fmt_word = entry["FORMAT"]
    if fmt_word >> 24:
        return "DESC_MALFORMED"
    code, planes = fmt_word & 0xFFFF, (fmt_word >> 16) & 0xFF
    fmt = abi.enums["format"]
    try:
        fmt_name = fmt.name_of(code)
    except KeyError:
        return "DESC_MALFORMED"
    if planes != fmt.extra[fmt_name]["planes"]:
        return "DESC_MALFORMED"
    for p in range(planes, abi.frame_planes):
        if any(entry[f"P{p}_{n}"] for n in ("BASE", "CAPACITY", "LINE_BYTES", "LINES", "STRIDE", "RSVD")):
            return "DESC_MALFORMED"
    if entry["EXT_PTR"] and "PAGE_LIST" not in build.caps:
        return "DESC_UNSUPPORTED"
    if fmt_name not in build.formats:
        return "DESC_UNSUPPORTED"
    unit = fmt.extra[fmt_name]["unit"]
    geo = []
    for p in range(planes):
        base = entry[f"P{p}_BASE"]
        cap = entry[f"P{p}_CAPACITY"]
        lb, lines, stride = entry[f"P{p}_LINE_BYTES"], entry[f"P{p}_LINES"], entry[f"P{p}_STRIDE"]
        if entry[f"P{p}_RSVD"] or lb == 0 or lines == 0 or stride < lb:
            return "DESC_MALFORMED"
        if lb % unit:
            return "DESC_MALFORMED"
        # 32-bit fields: span <= (m - 1) * m + m = m^2 with m = 2^32 - 1, so it fits 64 bits
        span = frame_span(lb, lines, stride)
        if span > cap:
            return "DESC_MALFORMED"
        geo.append((base, span, lb, lines, stride))
    if planes == 2:
        vsub = fmt.extra[fmt_name]["vsub"]
        (_, _, lb0, lines0, _), (_, _, lb1, lines1, _) = geo
        if lb1 != lb0 or lines0 % vsub or lines1 != lines0 // vsub:
            return "DESC_MALFORMED"
    for base, span, lb, lines, stride in geo:
        if lb > build.max_line_bytes or lines > build.max_lines:
            return "DESC_UNSUPPORTED"
        if not _fits(base, span, build.p_addr_bits):
            return "BOUNDS"
        if "DRE" not in build.caps and (base % build.mm_bytes or stride % build.mm_bytes):
            return "DESC_UNSUPPORTED"
    return "NONE"
