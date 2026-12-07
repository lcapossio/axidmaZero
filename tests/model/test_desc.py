# axidmaZero - descriptor validation tests (malformed entries and geometry)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import pytest

from axidmazero_model import load_abi
from axidmazero_model.desc import (Build, GatherState, frame_span, tx_admitted, validate_frame_sq,
                                   validate_pkt_sq)
from axidmazero_model.queue import CqCredits, CqPublisher

ABI = load_abi()
SOP, EOP, NOTIFY = 1 << 8, 1 << 9, 1 << 10
PKT = ABI.enums["opcode"]["PKT"]
STAGE1 = Build(caps=frozenset(), max_len=1518, p_addr_bits=32, mm_bytes=8, max_gather=1)
FULL = Build(caps=frozenset({"DRE", "TX_GATHER", "TX_METADATA"}), max_len=1 << 20, p_addr_bits=64, mm_bytes=8,
             max_gather=32)


def tx(addr=0x1000, length=64, ctrl=PKT | SOP | EOP, **kw):
    e = {"SRC_ADDR": addr, "DST_ADDR": 0, "LENGTH": length, "COOKIE": 7, "CONTROL": ctrl, "METADATA": 0}
    e.update(kw)
    return e


def rx(addr=0x2000, length=2048, ctrl=PKT, **kw):
    e = {"SRC_ADDR": 0, "DST_ADDR": addr, "LENGTH": length, "COOKIE": 9, "CONTROL": ctrl, "METADATA": 0}
    e.update(kw)
    return e


@pytest.mark.parametrize("entry,qtype,expect", [
    (tx(), "PKT_TX", "NONE"),
    (rx(), "PKT_RX", "NONE"),
    (tx(ctrl=PKT | SOP | EOP | NOTIFY), "PKT_TX", "NONE"),
    (tx(length=0), "PKT_TX", "DESC_MALFORMED"),
    (tx(ctrl=0), "PKT_TX", "DESC_MALFORMED"),                       # zeroed entry
    (tx(ctrl=PKT | SOP | EOP | (1 << 31)), "PKT_TX", "DESC_MALFORMED"),
    (tx(ctrl=PKT | SOP | EOP | (1 << 4)), "PKT_TX", "DESC_MALFORMED"),
    (tx(DST_ADDR=4), "PKT_TX", "DESC_MALFORMED"),
    (rx(SRC_ADDR=4), "PKT_RX", "DESC_MALFORMED"),
    (rx(METADATA=1), "PKT_RX", "DESC_MALFORMED"),
    (rx(ctrl=PKT | SOP), "PKT_RX", "DESC_MALFORMED"),
    (tx(addr=0x1004), "PKT_TX", "DESC_UNSUPPORTED"),                # unaligned, no DRE
    (tx(length=1519), "PKT_TX", "DESC_UNSUPPORTED"),                # above MAX_LEN
    (tx(ctrl=PKT | SOP), "PKT_TX", "DESC_UNSUPPORTED"),             # gather without cap
    (tx(addr=1 << 32), "PKT_TX", "BOUNDS"),
    (tx(addr=(1 << 32) - 64, length=64), "PKT_TX", "NONE"),         # ends exactly at the top
    (tx(addr=(1 << 32) - 56, length=64), "PKT_TX", "BOUNDS"),       # crosses the top
])
def test_pkt_sq_stage1(entry, qtype, expect):
    assert validate_pkt_sq(entry, qtype, STAGE1) == expect


def test_unaligned_accepted_with_dre():
    assert validate_pkt_sq(tx(addr=0x1003, length=61), "PKT_TX", FULL) == "NONE"


GATHER_NO_DRE = Build(caps=frozenset({"TX_GATHER", "RX_SPILL"}), max_len=9018, p_addr_bits=32, mm_bytes=8,
                      max_gather=32)


@pytest.mark.parametrize("ctrl,length,expect", [
    (PKT | SOP, 64, "NONE"),                     # continued segment, whole words
    (PKT | SOP, 60, "DESC_UNSUPPORTED"),         # continued segment, partial word
    (PKT | SOP | EOP, 60, "NONE"),               # EOP segment may end anywhere
])
def test_continued_tx_segment_whole_words_without_dre(ctrl, length, expect):
    assert validate_pkt_sq(tx(ctrl=ctrl, length=length), "PKT_TX", GATHER_NO_DRE, gather=GatherState()) == expect


def test_continued_tx_segment_any_length_with_dre():
    assert validate_pkt_sq(tx(ctrl=PKT | SOP, length=14), "PKT_TX", FULL, gather=GatherState()) == "NONE"


@pytest.mark.parametrize("spill,length,expect", [
    (False, 1500, "NONE"),                       # truncating queue: any capacity
    (True, 1504, "NONE"),
    (True, 1500, "DESC_UNSUPPORTED"),            # spill: the next buffer continues mid-word
])
def test_rx_spill_capacity_whole_words_without_dre(spill, length, expect):
    assert validate_pkt_sq(rx(length=length), "PKT_RX", GATHER_NO_DRE, rx_spill=spill) == expect


@pytest.mark.parametrize("length,expect", [(2, "DESC_MALFORMED"), (3, "NONE")])
def test_rx_buffer_must_exceed_rx_offset(length, expect):
    assert validate_pkt_sq(rx(length=length), "PKT_RX", FULL, rx_offset=2) == expect


def test_max_packet_limits_below_max_len():
    assert validate_pkt_sq(tx(length=1000), "PKT_TX", FULL, max_packet=999) == "DESC_UNSUPPORTED"


def test_gather_sequence_rules():
    g = GatherState()
    assert validate_pkt_sq(tx(ctrl=PKT | SOP), "PKT_TX", FULL, gather=g) == "NONE"
    assert validate_pkt_sq(tx(ctrl=PKT), "PKT_TX", FULL, gather=g) == "NONE"
    assert validate_pkt_sq(tx(ctrl=PKT | EOP), "PKT_TX", FULL, gather=g) == "NONE"
    assert not g.in_packet and g.segments == 3
    # continuation without SOP
    assert validate_pkt_sq(tx(ctrl=PKT | EOP), "PKT_TX", FULL, gather=GatherState()) == "DESC_MALFORMED"
    # SOP while a packet is open (missing EOP)
    g = GatherState()
    validate_pkt_sq(tx(ctrl=PKT | SOP), "PKT_TX", FULL, gather=g)
    assert validate_pkt_sq(tx(ctrl=PKT | SOP | EOP), "PKT_TX", FULL, gather=g) == "DESC_MALFORMED"


def test_gather_segment_limit():
    b = Build(caps=frozenset({"DRE", "TX_GATHER"}), max_len=1 << 20, p_addr_bits=64, max_gather=2)
    g = GatherState()
    assert validate_pkt_sq(tx(ctrl=PKT | SOP), "PKT_TX", b, gather=g) == "NONE"
    assert validate_pkt_sq(tx(ctrl=PKT | EOP), "PKT_TX", b, gather=g) == "NONE"      # 2 segments fit
    g = GatherState()
    assert validate_pkt_sq(tx(ctrl=PKT | SOP), "PKT_TX", b, gather=g) == "NONE"
    # the segment that reaches the limit without EOP is rejected itself
    assert validate_pkt_sq(tx(ctrl=PKT), "PKT_TX", b, gather=g) == "DESC_UNSUPPORTED"


def test_gather_metadata_is_packet_constant():
    g = GatherState()
    assert validate_pkt_sq(tx(ctrl=PKT | SOP, METADATA=0x0102), "PKT_TX", FULL, gather=g) == "NONE"
    assert validate_pkt_sq(tx(ctrl=PKT, METADATA=0x0102), "PKT_TX", FULL, gather=g) == "NONE"
    assert validate_pkt_sq(tx(ctrl=PKT | EOP, METADATA=0x0103), "PKT_TX", FULL, gather=g) == "DESC_MALFORMED"


def test_gather_metadata_ignored_without_tx_metadata():
    b = Build(caps=frozenset({"DRE", "TX_GATHER"}), max_len=1 << 20, p_addr_bits=64, mm_bytes=8, max_gather=32)
    g = GatherState()
    assert validate_pkt_sq(tx(ctrl=PKT | SOP, METADATA=0x0102), "PKT_TX", b, gather=g) == "NONE"
    assert validate_pkt_sq(tx(ctrl=PKT | EOP, METADATA=0x0103), "PKT_TX", b, gather=g) == "NONE"
    assert validate_pkt_sq(rx(METADATA=1), "PKT_RX", b) == "DESC_MALFORMED"     # RX: still must be 0


def test_gather_segments_limited_by_ring_size():
    # MAX_GATHER 32 but a 16-entry SQ: a packet holds all its SQ slots until it completes
    g = GatherState()
    assert validate_pkt_sq(tx(ctrl=PKT | SOP), "PKT_TX", FULL, gather=g, sq_entries=16) == "NONE"
    for _ in range(14):
        assert validate_pkt_sq(tx(ctrl=PKT), "PKT_TX", FULL, gather=g, sq_entries=16) == "NONE"
    assert validate_pkt_sq(tx(ctrl=PKT | EOP), "PKT_TX", FULL, gather=g, sq_entries=16) == "NONE"
    g = GatherState()
    validate_pkt_sq(tx(ctrl=PKT | SOP), "PKT_TX", FULL, gather=g, sq_entries=16)
    for _ in range(15):
        validate_pkt_sq(tx(ctrl=PKT), "PKT_TX", FULL, gather=g, sq_entries=16)
    assert validate_pkt_sq(tx(ctrl=PKT | EOP), "PKT_TX", FULL, gather=g, sq_entries=16) == "DESC_UNSUPPORTED"


def test_gather_segments_limited_by_cq_size():
    # 32-entry SQ, 16-entry CQ: all CQ entries of a packet are published by one status update
    kw = dict(gather=GatherState(), sq_entries=32, cq_entries=16)
    assert validate_pkt_sq(tx(ctrl=PKT | SOP), "PKT_TX", FULL, **kw) == "NONE"
    for _ in range(14):
        assert validate_pkt_sq(tx(ctrl=PKT), "PKT_TX", FULL, **kw) == "NONE"
    assert validate_pkt_sq(tx(ctrl=PKT | EOP), "PKT_TX", FULL, **kw) == "NONE"      # 16 segments fit


def test_gather_rejection_never_needs_more_cq_entries_than_the_limit():
    # the 16th segment without EOP is rejected itself: 15 ABORTED + 1 ERROR = 16 entries
    kw = dict(gather=GatherState(), sq_entries=32, cq_entries=16)
    results = [validate_pkt_sq(tx(ctrl=PKT | SOP), "PKT_TX", FULL, **kw)]
    results += [validate_pkt_sq(tx(ctrl=PKT), "PKT_TX", FULL, **kw) for _ in range(15)]
    assert results[:15] == ["NONE"] * 15 and results[15] == "DESC_UNSUPPORTED"
    pub = CqPublisher(CqCredits(16))                    # an empty 16-entry CQ
    pub.fault(15)
    for seq in range(16):
        pub.complete(seq)
    assert pub.step() == 16 and pub.owed == 1           # every entry fits; the status update follows


@pytest.mark.parametrize("ctrls,admitted", [
    ([PKT | SOP], 0),                                   # SOP-only chain waits for its EOP
    ([PKT | SOP, PKT, PKT], 0),
    ([PKT | SOP | EOP], 1),
    ([PKT | SOP, PKT, PKT | EOP, PKT | SOP], 3),         # doorbell may end inside a packet
    ([PKT | SOP | EOP, PKT | SOP | EOP, PKT | SOP], 2),
])
def test_tx_admission_at_eop(ctrls, admitted):
    assert tx_admitted(ctrls) == admitted


# --- frames -----------------------------------------------------------------

FRAME = ABI.enums["opcode"]["FRAME"]
FMT = ABI.enums["format"]
VID = Build(caps=frozenset({"DRE"}), p_addr_bits=64, mm_bytes=8,
            formats=frozenset({"NV12", "NV16", "YUYV", "XBGR8888", "GREY8"}))


def frame(fmt="NV12", planes=None, ext=0, **plane_over):
    planes = planes if planes is not None else FMT.extra[fmt]["planes"]
    e = {f.name: 0 for f in ABI.frame_sq.fields}
    e.update(CONTROL=FRAME, FORMAT=FMT[fmt] | (planes << 16), EXT_PTR=ext)
    geo = [(0x1000_0000, 1920, 1080, 2048), (0x2000_0000, 1920, 540, 2048)]
    for p in range(planes):
        base, lb, lines, stride = geo[p]
        e.update({f"P{p}_BASE": base, f"P{p}_LINE_BYTES": lb, f"P{p}_LINES": lines,
                  f"P{p}_STRIDE": stride, f"P{p}_CAPACITY": frame_span(lb, lines, stride)})
    e.update(plane_over)
    return e


@pytest.mark.parametrize("over,expect", [
    ({}, "NONE"),
    ({"CONTROL": FRAME | NOTIFY}, "NONE"),
    ({"CONTROL": FRAME | (1 << 20)}, "DESC_MALFORMED"),
    ({"CONTROL": 0}, "DESC_MALFORMED"),
    ({"FLAGS": 1}, "DESC_MALFORMED"),
    ({"RSVD0": 1}, "DESC_MALFORMED"),
    ({"FORMAT": 0x7777 | (1 << 16)}, "DESC_MALFORMED"),               # unknown format
    ({"FORMAT": FMT["NV12"] | (1 << 16)}, "DESC_MALFORMED"),         # wrong plane count
    ({"FORMAT": FMT["NV12"] | (2 << 16) | (1 << 24)}, "DESC_MALFORMED"),
    ({"P2_BASE": 0x100}, "DESC_MALFORMED"),                          # unused plane not zero
    ({"P0_LINES": 0}, "DESC_MALFORMED"),
    ({"P0_LINE_BYTES": 0}, "DESC_MALFORMED"),
    ({"P0_STRIDE": 1919}, "DESC_MALFORMED"),                         # stride < line bytes
    ({"P1_RSVD": 1}, "DESC_MALFORMED"),
    ({"P0_CAPACITY": frame_span(1920, 1080, 2048) - 1}, "DESC_MALFORMED"),
    ({"P0_BASE": (1 << 64) - 4096}, "BOUNDS"),
    ({"EXT_PTR": 0x8000}, "DESC_UNSUPPORTED"),                       # page lists not built
])
def test_frame_sq(over, expect):
    assert validate_frame_sq(frame(**over), VID) == expect


def test_unsupported_format_in_build():
    assert validate_frame_sq(frame("RGB888"), VID) == "DESC_UNSUPPORTED"


def test_span_cannot_overflow_64_bits():
    # 32-bit LINE_BYTES/LINES/STRIDE bound the span below 2^64 (exact value)
    m = 0xFFFFFFFF
    assert frame_span(m, m, m) == m * m < (1 << 64)


def grey(base, lb, lines, stride, cap):
    return frame("GREY8", P0_BASE=base, P0_LINE_BYTES=lb, P0_LINES=lines, P0_STRIDE=stride,
                 P0_CAPACITY=cap)


B32 = Build(caps=frozenset({"DRE"}), p_addr_bits=32, formats=frozenset({"GREY8"}))


@pytest.mark.parametrize("entry,expect", [
    (grey(0xFFFFFFF8, 8, 1, 8, 4096), "NONE"),            # accessed bytes fit; capacity may exceed
    (grey(0xFFFFFFF8, 16, 1, 16, 16), "BOUNDS"),          # accessed bytes cross the top
    (grey(0xFFFFF000, 16, 256, 16, 4096), "NONE"),        # span ends exactly at the top
    (grey(0xFFFFF000, 16, 257, 16, 4112), "BOUNDS"),
    (grey(0x1000, 16, 4, 32, 112), "NONE"),               # capacity == span (3*32 + 16)
    (grey(0x1000, 16, 4, 32, 111), "DESC_MALFORMED"),     # capacity == span - 1
])
def test_frame_bounds_use_span(entry, expect):
    assert validate_frame_sq(entry, B32) == expect


BIG = 1 << 24   # capacity large enough that only the geometry rule can reject


@pytest.mark.parametrize("fmt,over,expect", [
    ("NV12", {"P1_LINES": 541, "P1_CAPACITY": BIG}, "DESC_MALFORMED"),   # UV must be half of Y
    ("NV12", {"P1_LINE_BYTES": 1922, "P1_CAPACITY": BIG}, "DESC_MALFORMED"),
    ("NV12", {"P0_LINES": 1081, "P0_CAPACITY": BIG}, "DESC_MALFORMED"),  # odd luma lines
    ("NV12", {"P0_LINE_BYTES": 1921, "P1_LINE_BYTES": 1921, "P0_CAPACITY": BIG, "P1_CAPACITY": BIG},
     "DESC_MALFORMED"),                                              # odd width
    ("NV16", {"P1_LINES": 1080, "P1_CAPACITY": BIG}, "NONE"),
    ("NV16", {}, "DESC_MALFORMED"),                                  # helper gives 540 UV lines
    ("XBGR8888", {"P0_LINE_BYTES": 1922, "P0_CAPACITY": BIG}, "DESC_MALFORMED"),  # partial pixel
    ("YUYV", {"P0_LINE_BYTES": 1918}, "DESC_MALFORMED"),             # odd pixel count
    ("GREY8", {"P0_LINE_BYTES": 1919}, "NONE"),
])
def test_format_geometry(fmt, over, expect):
    assert validate_frame_sq(frame(fmt, **over), VID) == expect


def test_frame_limits_from_build():
    small = Build(caps=frozenset({"DRE"}), p_addr_bits=64, formats=frozenset({"NV12"}),
                  max_line_bytes=1024, max_lines=4096)
    assert validate_frame_sq(frame(), small) == "DESC_UNSUPPORTED"
    tall = Build(caps=frozenset({"DRE"}), p_addr_bits=64, formats=frozenset({"NV12"}),
                 max_line_bytes=4096, max_lines=1000)
    assert validate_frame_sq(frame(), tall) == "DESC_UNSUPPORTED"


def test_format_bits_unique_and_fit():
    bits = [FMT.extra[n]["bit"] for n in FMT.values]
    assert len(set(bits)) == len(bits) and max(bits) < 32


def test_single_line_span_is_line_bytes():
    assert frame_span(100, 1, 0x7FFFFFFF) == 100


def test_unaligned_stride_needs_dre():
    no_dre = Build(p_addr_bits=64, mm_bytes=8, formats=frozenset({"NV12"}))
    assert validate_frame_sq(frame(P0_STRIDE=1924, P0_CAPACITY=frame_span(1920, 1080, 1924)),
                             no_dre) == "DESC_UNSUPPORTED"
