# axidmaZero - lite ABI self-consistency tests
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import copy

import pytest

from axidmazero_model import load_abi
from axidmazero_model.lite_abi import LiteABI, load_lite_abi

LITE = load_lite_abi()
FULL = load_abi()
ACCESS = {"RO", "RW", "WO", "W1C", "RWS"}


def test_discovery_matches_full_offsets():
    for name in ("ID", "VERSION", "CAPS0", "QUEUE_INFO", "BUS_INFO", "MAX_LEN", "CLK_HZ",
                 "GLOBAL_CTRL", "GLOBAL_STATUS", "IRQ_PENDING"):
        assert LITE.mreg(name).offset == FULL.mreg(name).offset, name
    assert LITE.meta["id"] == FULL.meta["id"]
    assert LITE.version_word() != FULL.version_word()
    assert LITE.caps0() == (1 << FULL.caps["TX_SAF"]) | (1 << LITE.caps["LITE"])
    assert LITE.caps["LITE"] not in FULL.caps.values()


def test_lite_mgmt_offsets_are_free_in_full():
    full = {r.offset: r.name for r in FULL.mgmt_regs}
    for r in LITE.mgmt_regs:
        assert full.get(r.offset, r.name) == r.name, r.name


def test_channel_aperture_clear_of_full_queues():
    m, fm = LITE.meta, FULL.meta
    full_end = fm["queue_base"] + fm["max_queues"] * fm["queue_stride"]
    assert m["chan_base"] >= full_end
    assert m["chan_base"] + m["num_chans"] * m["chan_stride"] <= m["csr_window_bytes"]


@pytest.mark.parametrize("tier", ["ring", "direct"])
def test_channel_registers_per_tier(tier):
    regs = [r for r in LITE.chan_regs if LITE.tier[r.name] in ("both", tier)]
    offsets = [r.offset for r in regs]
    assert len(offsets) == len(set(offsets))
    for r in regs:
        assert r.offset % 4 == 0 and r.offset < LITE.meta["chan_stride"], r.name
        assert r.access in ACCESS, r.name
        if r.cmd:
            assert r.access in ("RW", "WO"), r.name


@pytest.mark.parametrize("reg", LITE.mgmt_regs + LITE.chan_regs, ids=lambda r: r.name)
def test_fields_fit_and_do_not_overlap(reg):
    used = 0
    for f in reg.fields:
        assert 0 <= f.lsb and f.lsb + f.width <= 32, f.name
        assert not used & f.mask, f"{reg.name}.{f.name} overlaps"
        used |= f.mask


def test_sequence_fields_use_seq_bits():
    for name in ("PROD", "DONE", "IRQ_ARM", "ERROR_SEQ"):
        f = LITE.creg(name).field("SEQ")
        assert f.lsb == 0 and f.width == LITE.meta["seq_bits"], name
    assert LITE.meta["ring_log2_max"] < LITE.meta["seq_bits"] - 1


def test_descriptor_layout():
    lay = LITE.ring
    assert lay.nbytes == 16 and lay.rev == LITE.meta["desc_rev"]
    assert {f.name: f.offset for f in lay.fields} == {
        "BUFFER_ADDR": 0, "CONTROL": 4, "SW_COOKIE": 8, "RESULT": 12}
    used = 0
    for f in LITE.control:
        used |= f.mask
    assert used & LITE.control_reserved == 0 and (used | LITE.control_reserved) == 0xFFFFFFFF
    raw = lay.pack({"BUFFER_ADDR": 0x1000, "CONTROL": 60, "RESULT": 0xDEAD})
    assert lay.unpack(raw)["CONTROL"] == 60


def test_direct_result_matches_result_word():
    status = LITE.creg("STATUS")
    for name in ("BAD", "TRUNCATED", "ABORTED"):
        assert LITE.field_of(LITE.result, name).width == status.field(name).width == 1
    assert LITE.field_of(LITE.result, "BYTES").width == LITE.creg("RESULT_BYTES").field("BYTES").width
    assert LITE.field_of(LITE.result, "CLASS").width == status.field("RESULT_CLASS").width
    assert LITE.creg("LEN").fields == LITE.control


def test_errclass_codes_shared_with_full():
    fe = FULL.enums["errclass"]
    for n, v in LITE.enums["errclass"].values.items():
        assert LITE.enums["errclass"].extra[n]["fault"] == (v >= 0x10), n
        if v in fe.values.values():
            assert fe.extra[fe.name_of(v)]["fault"] == LITE.enums["errclass"].extra[n]["fault"], n


def test_state_and_command_numbers_shared():
    assert LITE.enums["qstate"].values == FULL.enums["qstate"].values
    assert LITE.enums["qcmd"].values == FULL.enums["qcmd"].values


def test_inconsistent_toml_is_rejected():
    raw = copy.deepcopy(LITE.raw)
    raw["enums"]["qcmd"]["values"][1]["value"] = 7
    with pytest.raises(ValueError, match="qcmd"):
        LiteABI(raw)
    raw = copy.deepcopy(LITE.raw)
    next(r for r in raw["chan"]["reg"] if r["name"] == "ADDR")["tier"] = "both"
    with pytest.raises(ValueError, match="share"):
        LiteABI(raw)
    raw = copy.deepcopy(LITE.raw)
    next(r for r in raw["mgmt"]["reg"] if r["name"] == "CAPS0")["reset"] = 0x2000
    with pytest.raises(ValueError, match="CAPS0"):
        LiteABI(raw)


@pytest.mark.parametrize("edit,match", [
    (lambda r: next(v for v in r["enums"]["errclass"]["values"] if v["name"] == "AXI_RD_PAYLOAD")
        .__setitem__("value", 0x7F), "AXI_RD_PAYLOAD"),
    (lambda r: next(v for v in r["enums"]["errclass"]["values"] if v["name"] == "BAD_FRAME")
        .__setitem__("fault", True), "BAD_FRAME"),
    (lambda r: next(x for x in r["mgmt"]["reg"] if x["name"] == "ID").__setitem__("offset", 0x5C), "ID"),
    (lambda r: next(x for x in r["mgmt"]["reg"] if x["name"] == "ID").__setitem__("reset", 0), "ID"),
    (lambda r: r["meta"].__setitem__("ring_log2_max", 15), "ring_log2_max"),
])
def test_shared_numbers_are_enforced(edit, match):
    raw = copy.deepcopy(LITE.raw)
    edit(raw)
    with pytest.raises(ValueError, match=match):
        LiteABI(raw)
