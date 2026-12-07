# axidmaZero - ABI self-consistency tests
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import pytest

from axidmazero_model import load_abi

ABI = load_abi()
ACCESS = {"RO", "RW", "WO", "W1C", "RWS"}


def test_id_is_ascii_axdz():
    assert ABI.meta["id"].to_bytes(4, "big") == b"AXDZ"
    assert ABI.mreg("ID").offset == 0 and ABI.mreg("ID").reset == ABI.meta["id"]
    assert ABI.mreg("VERSION").offset == 4


@pytest.mark.parametrize("regs,limit", [(ABI.mgmt_regs, ABI.window["base"]),
                                        (ABI.queue_regs, ABI.counters["base"])])
def test_register_offsets(regs, limit):
    offsets = [r.offset for r in regs]
    assert len(offsets) == len(set(offsets)), "duplicate offset"
    names = [r.name for r in regs]
    assert len(names) == len(set(names)), "duplicate name"
    for r in regs:
        assert r.offset % 4 == 0 and r.offset < limit, r.name
        assert r.access in ACCESS, r.name
        if r.cmd:
            assert r.access in ("RW", "WO"), r.name


@pytest.mark.parametrize("reg", ABI.mgmt_regs + ABI.queue_regs, ids=lambda r: r.name)
def test_fields_fit_and_do_not_overlap(reg):
    used = 0
    for f in reg.fields:
        assert 0 <= f.lsb and f.lsb + f.width <= 32, f.name
        assert not used & f.mask, f"{reg.name}.{f.name} overlaps"
        used |= f.mask
    if isinstance(reg.reset, int) and reg.fields:
        assert reg.reset & ~used == 0, f"{reg.name} reset sets undefined bits"


def test_queue_block_layout():
    m = ABI.meta
    n_counters = len(ABI.counters["names"])
    assert ABI.counters["base"] + 8 * n_counters <= m["queue_stride"]
    assert m["queue_base"] + m["max_queues"] * m["queue_stride"] <= m["csr_window_bytes"]
    w = ABI.window
    assert w["base"] + 16 * w["stride"] <= m["queue_base"]


@pytest.mark.parametrize("layout", [ABI.pkt_sq, ABI.pkt_cq, ABI.status_record, ABI.frame_sq,
                                    ABI.frame_cq], ids=lambda l: l.name)
def test_memory_layouts(layout):
    used = bytearray(layout.nbytes)
    for f in layout.fields:
        assert f.bits in (32, 64), f.name
        assert f.offset % (f.bits // 8) == 0, f"{f.name} not naturally aligned"
        assert f.offset + f.bits // 8 <= layout.nbytes, f.name
        for b in range(f.offset, f.offset + f.bits // 8):
            assert not used[b], f"{layout.name}.{f.name} overlaps"
            used[b] = 1


def test_entry_sizes():
    assert ABI.pkt_sq.nbytes == 32 and ABI.pkt_cq.nbytes == 32
    assert ABI.frame_sq.nbytes == 128 and ABI.frame_cq.nbytes == 128
    assert ABI.status_record.nbytes == ABI.meta["status_record_bytes"] == 64
    assert ABI.meta["ring_align"] >= 64


def test_control_reserved_mask_is_complement_of_fields():
    used = 0
    for f in ABI.pkt_sq_control:
        used |= f.mask
    assert ABI.pkt_sq_control_reserved == (~used & 0xFFFFFFFF)


def test_enums_unique():
    for e in ABI.enums.values():
        assert len(set(e.values.values())) == len(e.values), e.name
    caps = list(ABI.caps.values())
    assert len(set(caps)) == len(caps) and max(caps) < 32


def test_fault_flags_match_class_ranges():
    ec = ABI.enums["errclass"]
    for name, value in ec.values.items():
        if value >= 0x10 and name != "CMD_ILLEGAL":
            assert ec.extra[name]["fault"], name
        if value < 0x10:
            assert not ec.extra[name]["fault"], name


def test_pack_unpack_roundtrip():
    vals = {f.name: (0xA5A5A5A5A5A5A5A5 if f.bits == 64 else 0x5A5A5A5A) for f in ABI.frame_sq.fields}
    assert ABI.frame_sq.unpack(ABI.frame_sq.pack(vals)) == vals
    with pytest.raises(ValueError):
        ABI.pkt_sq.pack({"LENGTH": 1 << 32})
