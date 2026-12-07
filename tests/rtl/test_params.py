# axidmaZero - build parameter checks: RTL elaboration vs the model's rules
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import subprocess
import sys
from dataclasses import replace
from pathlib import Path

import pytest

from axidmazero_model.build import PROFILES, BuildParams, build_errors

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "scripts"))
from toolenv import find, tool_env  # noqa: E402

VERILATOR = find("verilator")
if VERILATOR is None:
    pytest.skip("verilator not found in PATH: parameter checks skipped", allow_module_level=True)
if not (ROOT / "build" / "gen" / "axidmazero_abi.vh").exists():
    pytest.skip("build/gen/axidmazero_abi.vh missing: run python scripts/gen_abi.py", allow_module_level=True)

BASE = PROFILES["minimal"]

# (overrides of the minimal build, text of the RTL error)
BAD = [
    (dict(caps=frozenset({"DRE"}), num_queues=0), "NUM_QUEUES"),
    (dict(num_queues=17), "NUM_QUEUES"),
    (dict(num_vectors=0), "NUM_VECTORS"),
    (dict(num_vectors=17, caps=frozenset({"IRQ_ROUTING"})), "NUM_VECTORS"),
    (dict(num_windows=17, caps=frozenset({"ADDR_WINDOWS"})), "NUM_WINDOWS"),
    (dict(max_gather=0), "MAX_GATHER"),
    (dict(q_addr_bits=31), "address widths"),
    (dict(p_addr_bits=65), "address widths"),
    (dict(mm_bytes_log2=1), "MM_BYTES_LOG2"),
    (dict(mm_bytes_log2=7), "MM_BYTES_LOG2"),
    (dict(st_bytes_log2=7), "ST_BYTES_LOG2"),
    (dict(ring_log2_max=3), "RING_LOG2_MAX"),
    (dict(ring_log2_max=17), "RING_LOG2_MAX"),
    (dict(max_len=0), "MAX_LEN"),
    (dict(counter_bits=64), "CAPS0.COUNTERS"),
    (dict(caps=frozenset({"COUNTERS"})), "CAPS0.COUNTERS"),
    (dict(caps=frozenset({"COUNTERS"}), counter_bits=16), "COUNTER_BITS"),
    (dict(caps=frozenset({"COUNTERS"}), counter_bits=65), "COUNTER_BITS"),
    (dict(max_gather=4), "TX_GATHER"),
    (dict(caps=frozenset({"TX_GATHER"})), "TX_GATHER"),
    (dict(num_windows=2), "ADDR_WINDOWS"),
    (dict(caps=frozenset({"RX_OFFSET"}), st_bytes_log2=2), "RX_OFFSET"),
    (dict(has_frame=True, formats=1, frame_max_line_bytes=64, frame_max_lines=8), "HAS_FRAME"),
    (dict(caps=frozenset({"FRAME_WRITE"})), "HAS_FRAME"),
    (dict(caps=frozenset({"FRAME_WRITE"}), has_frame=True), "FORMATS"),
    (dict(caps=frozenset({"FRAME_WRITE"}), has_frame=True, formats=1, frame_max_line_bytes=64,
          frame_max_lines=65537), "FRAME_MAX_LINES"),
    (dict(caps=frozenset({"FRAME_WRITE"}), has_frame=True, formats=1 << 31, frame_max_line_bytes=64,
          frame_max_lines=8), "FORMATS sets undefined"),
    (dict(caps=frozenset({"FRAME_WRITE"}), has_frame=True, formats=1 | 1 << 31, frame_max_line_bytes=64,
          frame_max_lines=8), "FORMATS sets undefined"),
    (dict(caps=frozenset({"PAGE_LIST"})), "PAGE_LIST"),
    (dict(caps=frozenset({"FRAME_WRITE", "FRAME_REPEAT"}), has_frame=True, formats=1,
          frame_max_line_bytes=64, frame_max_lines=8), "FRAME_REPEAT"),
    (dict(ts_freq=1000), "TIMESTAMP"),
    (dict(clk_hz=0), "CLK_HZ"),
]


def lint(p: BuildParams, caps0: int | None = None) -> subprocess.CompletedProcess:
    params = p.csr_parameters()
    if caps0 is not None:
        params["CAPS0"] = caps0
    gen = ["-G%s=%d" % kv for kv in params.items()]
    cmd = [VERILATOR, "--lint-only", "-Wall", f"-I{ROOT / 'build' / 'gen'}", f"-I{ROOT / 'rtl'}", "--top-module",
           "axidmaz_mgmt_csr", *gen, str(ROOT / "rtl" / "axidmaz_mgmt_csr.v")]
    return subprocess.run(cmd, cwd=ROOT, env=tool_env(), capture_output=True, text=True)


@pytest.mark.parametrize("name", sorted(PROFILES))
def test_profiles_elaborate(name):
    assert not build_errors(PROFILES[name])
    res = lint(PROFILES[name])
    assert res.returncode == 0, res.stdout + res.stderr


@pytest.mark.parametrize("over,msg", BAD, ids=[m + str(i) for i, (_, m) in enumerate(BAD)])
def test_bad_build_rejected_by_rtl_and_model(over, msg):
    p = replace(BASE, **over)
    assert build_errors(p), "the model accepts it"
    res = lint(p)
    out = res.stdout + res.stderr
    assert res.returncode != 0 and "USERERROR" in out and msg in out, out


GOOD_EDGES = [
    dict(num_vectors=16, caps=frozenset({"IRQ_ROUTING"})),
    dict(num_windows=16, caps=frozenset({"ADDR_WINDOWS"})),
    dict(caps=frozenset({"FRAME_WRITE"}), has_frame=True, formats=1, frame_max_line_bytes=64,
         frame_max_lines=65536),
    dict(caps=frozenset({"COUNTERS"}), counter_bits=32),
    dict(caps=frozenset({"COUNTERS"}), counter_bits=64),
]


@pytest.mark.parametrize("over", GOOD_EDGES)
def test_boundary_builds_accepted(over):
    p = replace(BASE, **over)
    assert build_errors(p) == []
    res = lint(p)
    assert res.returncode == 0, res.stdout + res.stderr


def test_undefined_caps_bit_rejected():
    res = lint(BASE, caps0=1 << 31)
    assert res.returncode != 0 and "undefined bits" in res.stdout + res.stderr


# ----------------------------------------------------------------------
# read mover: every profile's mapping elaborates, each rule rejects its case
# ----------------------------------------------------------------------
def lint_top(top: str, params: dict[str, int]) -> subprocess.CompletedProcess:
    lib = [a for f in sorted((ROOT / "rtl").glob("*.v")) if f.stem != top for a in ("-v", str(f))]
    cmd = [VERILATOR, "--lint-only", "-Wall", f"-I{ROOT / 'build' / 'gen'}", f"-I{ROOT / 'rtl'}", "--top-module",
           top, *["-G%s=%d" % kv for kv in params.items()], str(ROOT / "rtl" / f"{top}.v"), *lib]
    return subprocess.run(cmd, cwd=ROOT, env=tool_env(), capture_output=True, text=True)


def lint_rd(params: dict[str, int]) -> subprocess.CompletedProcess:
    return lint_top("axidmaz_rd_mover", params)


@pytest.mark.parametrize("name", sorted(PROFILES))
def test_rd_mover_profiles_elaborate(name):
    res = lint_rd(PROFILES[name].rd_mover_parameters())
    assert res.returncode == 0, res.stdout + res.stderr


@pytest.mark.parametrize("n", [1, 64])
def test_rd_mover_mapping_at_outstanding_limits(n):
    # the model's mapping, not hand-picked values, at both RD_OUTSTANDING ends
    p = replace(PROFILES["performance"], rd_outstanding=n)
    assert build_errors(p) == []
    res = lint_rd(p.rd_mover_parameters())
    assert res.returncode == 0, res.stdout + res.stderr


RD_BAD = [
    (dict(DW_LOG2=1), "DW_LOG2"),
    (dict(DW_LOG2=7), "DW_LOG2"),
    (dict(ADDR_BITS=31), "ADDR_BITS"),
    (dict(ADDR_BITS=65), "ADDR_BITS"),
    (dict(MAX_BURST=0), "MAX_BURST"),
    (dict(MAX_BURST=257, BUF_LOG2=9), "MAX_BURST"),
    (dict(DW_LOG2=6, MAX_BURST=128, BUF_LOG2=7), "MAX_BURST"),       # 8 KiB burst
    (dict(RD_OUTSTANDING=0), "RD_OUTSTANDING"),
    (dict(RD_OUTSTANDING=65), "RD_OUTSTANDING"),
    (dict(MAX_BURST=16, BUF_LOG2=3), "read data buffer"),
    (dict(BUF_LOG2=13), "read data buffer"),
    (dict(MAX_BURST=1, BUF_LOG2=0), "read data buffer"),
    (dict(CMD_LOG2=0), "CMD_LOG2"),
    (dict(CMD_LOG2=12), "CMD_LOG2"),
    (dict(NUM_WINDOWS=17), "NUM_WINDOWS"),
    (dict(DRE=2), "DRE"),
    (dict(AXI_IDS=2), "AXI ID"),
]


@pytest.mark.parametrize("over,msg", RD_BAD, ids=[m.split()[-1] + str(i) for i, (_, m) in enumerate(RD_BAD)])
def test_rd_mover_bad_parameters_rejected(over, msg):
    res = lint_rd(BASE.rd_mover_parameters() | over)
    out = res.stdout + res.stderr
    assert res.returncode != 0 and "USERERROR" in out and msg in out, out


@pytest.mark.parametrize("over", [dict(DW_LOG2=2, ADDR_BITS=32, MAX_BURST=256, BUF_LOG2=8),
                                  dict(DW_LOG2=6, ADDR_BITS=64, MAX_BURST=64, BUF_LOG2=6),
                                  dict(MAX_BURST=1, BUF_LOG2=1, RD_OUTSTANDING=64, CMD_LOG2=7),
                                  dict(NUM_WINDOWS=16),
                                  dict(DRE=1, DW_LOG2=6, CMD_LOG2=6)])
def test_rd_mover_boundary_parameters_accepted(over):
    res = lint_rd(BASE.rd_mover_parameters() | over)
    assert res.returncode == 0, res.stdout + res.stderr


# ----------------------------------------------------------------------
# write mover: the same rules, on WR_OUTSTANDING and the W buffer
# ----------------------------------------------------------------------
def lint_wr(params: dict[str, int]) -> subprocess.CompletedProcess:
    return lint_top("axidmaz_wr_mover", params)


@pytest.mark.parametrize("name", sorted(PROFILES))
def test_wr_mover_profiles_elaborate(name):
    res = lint_wr(PROFILES[name].wr_mover_parameters())
    assert res.returncode == 0, res.stdout + res.stderr


@pytest.mark.parametrize("n", [1, 64])
def test_wr_mover_mapping_at_outstanding_limits(n):
    p = replace(PROFILES["performance"], wr_outstanding=n)
    assert build_errors(p) == []
    res = lint_wr(p.wr_mover_parameters())
    assert res.returncode == 0, res.stdout + res.stderr


WR_BAD = [(over, msg.replace("RD_OUTSTANDING", "WR_OUTSTANDING").replace("read data", "W data"))
          for over, msg in RD_BAD]
WR_BAD = [({k.replace("RD_", "WR_"): v for k, v in over.items()}, msg) for over, msg in WR_BAD]


@pytest.mark.parametrize("over,msg", WR_BAD, ids=[m.split()[-1] + str(i) for i, (_, m) in enumerate(WR_BAD)])
def test_wr_mover_bad_parameters_rejected(over, msg):
    res = lint_wr(BASE.wr_mover_parameters() | over)
    out = res.stdout + res.stderr
    assert res.returncode != 0 and "USERERROR" in out and msg in out, out


@pytest.mark.parametrize("over", [dict(DW_LOG2=2, ADDR_BITS=32, MAX_BURST=256, BUF_LOG2=8),
                                  dict(DW_LOG2=6, ADDR_BITS=64, MAX_BURST=64, BUF_LOG2=6),
                                  dict(MAX_BURST=1, BUF_LOG2=1, WR_OUTSTANDING=64, CMD_LOG2=7),
                                  dict(NUM_WINDOWS=16),
                                  dict(DRE=1, DW_LOG2=6)])
def test_wr_mover_boundary_parameters_accepted(over):
    res = lint_wr(BASE.wr_mover_parameters() | over)
    assert res.returncode == 0, res.stdout + res.stderr


# ----------------------------------------------------------------------
# packet input port: stream and bus widths, RX offset
# ----------------------------------------------------------------------
def lint_pkt_in(params: dict[str, int]) -> subprocess.CompletedProcess:
    return lint_top("axidmaz_pkt_in", params)


@pytest.mark.parametrize("name", sorted(PROFILES))
def test_pkt_in_profiles_elaborate(name):
    res = lint_pkt_in(PROFILES[name].pkt_in_parameters())
    assert res.returncode == 0, res.stdout + res.stderr


PKT_IN_BAD = [
    (dict(ST_LOG2=0, DW_LOG2=1), "DW_LOG2 must be 2..6"),
    (dict(ST_LOG2=0, DW_LOG2=7), "DW_LOG2 must be 2..6"),
    (dict(ST_LOG2=4, DW_LOG2=3), "stream not wider than the bus"),
    (dict(ST_LOG2=2, DW_LOG2=3, RX_OFFSET=1), "RX_OFFSET needs an 8- or 16-bit stream"),
]


@pytest.mark.parametrize("over,msg", PKT_IN_BAD, ids=[f"bad{i}" for i in range(len(PKT_IN_BAD))])
def test_pkt_in_bad_parameters_rejected(over, msg):
    res = lint_pkt_in({"RX_OFFSET": 0} | over)
    out = res.stdout + res.stderr
    assert res.returncode != 0 and "USERERROR" in out and msg in out, out


@pytest.mark.parametrize("over", [dict(ST_LOG2=0, DW_LOG2=2, RX_OFFSET=1), dict(ST_LOG2=1, DW_LOG2=6, RX_OFFSET=1),
                                  dict(ST_LOG2=6, DW_LOG2=6, RX_OFFSET=0), dict(ST_LOG2=2, DW_LOG2=2, RX_OFFSET=0)])
def test_pkt_in_boundary_parameters_accepted(over):
    res = lint_pkt_in(over)
    assert res.returncode == 0, res.stdout + res.stderr


# ----------------------------------------------------------------------
# packet output port: stream and bus widths
# ----------------------------------------------------------------------
def lint_pkt_out(params: dict[str, int]) -> subprocess.CompletedProcess:
    return lint_top("axidmaz_pkt_out", params)


@pytest.mark.parametrize("name", sorted(PROFILES))
def test_pkt_out_profiles_elaborate(name):
    res = lint_pkt_out(PROFILES[name].pkt_out_parameters())
    assert res.returncode == 0, res.stdout + res.stderr


@pytest.mark.parametrize("over,msg", PKT_IN_BAD[:3], ids=[f"bad{i}" for i in range(3)])
def test_pkt_out_bad_parameters_rejected(over, msg):
    res = lint_pkt_out(over)
    out = res.stdout + res.stderr
    assert res.returncode != 0 and "USERERROR" in out and msg in out, out


@pytest.mark.parametrize("over", [dict(ST_LOG2=0, DW_LOG2=2), dict(ST_LOG2=0, DW_LOG2=6), dict(ST_LOG2=6, DW_LOG2=6),
                                  dict(ST_LOG2=2, DW_LOG2=2)])
def test_pkt_out_boundary_parameters_accepted(over):
    res = lint_pkt_out(over)
    assert res.returncode == 0, res.stdout + res.stderr


# ----------------------------------------------------------------------
# queue register block: every queue type on every profile, each rule
# ----------------------------------------------------------------------
def lint_queue_csr(params: dict[str, int]) -> subprocess.CompletedProcess:
    return lint_top("axidmaz_queue_csr", params)


@pytest.mark.parametrize("name", sorted(PROFILES))
@pytest.mark.parametrize("qtype", ["PKT_TX", "PKT_RX", "FRAME_WR", "FRAME_RD"])
def test_queue_csr_profiles_elaborate(name, qtype):
    res = lint_queue_csr(PROFILES[name].queue_csr_parameters(qtype))
    assert res.returncode == 0, res.stdout + res.stderr


QUEUE_CSR_BAD = [
    (dict(QTYPE=4), "QTYPE must be a qtype"),
    (dict(RING_LOG2_MAX=3), "RING_LOG2_MAX must be 4..16"),
    (dict(RING_LOG2_MAX=17), "RING_LOG2_MAX must be 4..16"),
    (dict(Q_ADDR_BITS=31), "Q_ADDR_BITS must be 32..64"),
    (dict(Q_ADDR_BITS=65), "Q_ADDR_BITS must be 32..64"),
    (dict(MM_BYTES_LOG2=1), "MM_BYTES_LOG2 must be 2..6"),
    (dict(ST_BYTES_LOG2=7), "ST_BYTES_LOG2 must be 0..6"),
    (dict(CAPS0=1 << 31), "CAPS0 sets undefined bits"),
]


@pytest.mark.parametrize("over,msg", QUEUE_CSR_BAD, ids=[f"bad{i}" for i in range(len(QUEUE_CSR_BAD))])
def test_queue_csr_bad_parameters_rejected(over, msg):
    res = lint_queue_csr(PROFILES["minimal"].queue_csr_parameters("PKT_TX") | over)
    out = res.stdout + res.stderr
    assert res.returncode != 0 and "USERERROR" in out and msg in out, out


@pytest.mark.parametrize("over", [dict(RING_LOG2_MAX=4, Q_ADDR_BITS=32), dict(RING_LOG2_MAX=16, Q_ADDR_BITS=64),
                                  dict(MM_BYTES_LOG2=6, ST_BYTES_LOG2=6), dict(MM_BYTES_LOG2=2, ST_BYTES_LOG2=0)])
def test_queue_csr_boundary_parameters_accepted(over):
    res = lint_queue_csr(PROFILES["minimal"].queue_csr_parameters("PKT_RX") | over)
    assert res.returncode == 0, res.stdout + res.stderr


# ----------------------------------------------------------------------
# descriptor check: both packet queue types on every profile, each rule
# ----------------------------------------------------------------------
def lint_desc_check(params: dict[str, int]) -> subprocess.CompletedProcess:
    return lint_top("axidmaz_desc_check", params)


@pytest.mark.parametrize("name", sorted(PROFILES))
@pytest.mark.parametrize("qtype", ["PKT_TX", "PKT_RX"])
def test_desc_check_profiles_elaborate(name, qtype):
    res = lint_desc_check(PROFILES[name].desc_check_parameters(qtype))
    assert res.returncode == 0, res.stdout + res.stderr


DESC_CHECK_BAD = [
    (dict(QTYPE=2), "QTYPE must be PKT_TX or PKT_RX"),
    (dict(P_ADDR_BITS=31), "P_ADDR_BITS must be 32..64"),
    (dict(P_ADDR_BITS=65), "P_ADDR_BITS must be 32..64"),
    (dict(MM_BYTES_LOG2=1), "MM_BYTES_LOG2 must be 2..6"),
    (dict(MAX_LEN=0), "MAX_LEN must be 1..2^32-1"),
    (dict(MAX_GATHER=0), "MAX_GATHER must be 1..255"),
    (dict(MAX_GATHER=256), "MAX_GATHER must be 1..255"),
    (dict(RING_LOG2_MAX=17), "RING_LOG2_MAX must be 4..16"),
    (dict(DRE=2), "DRE must be 0 or 1"),
]


@pytest.mark.parametrize("over,msg", DESC_CHECK_BAD, ids=[f"bad{i}" for i in range(len(DESC_CHECK_BAD))])
def test_desc_check_bad_parameters_rejected(over, msg):
    res = lint_desc_check(PROFILES["minimal"].desc_check_parameters("PKT_TX") | over)
    out = res.stdout + res.stderr
    assert res.returncode != 0 and "USERERROR" in out and msg in out, out


@pytest.mark.parametrize("over", [dict(P_ADDR_BITS=32, MAX_GATHER=1), dict(P_ADDR_BITS=64, MAX_GATHER=255),
                                  dict(MM_BYTES_LOG2=6, MAX_LEN=0xFFFFFFFF, DRE=1),
                                  dict(MM_BYTES_LOG2=2, MAX_LEN=1, RING_LOG2_MAX=16)])
def test_desc_check_boundary_parameters_accepted(over):
    res = lint_desc_check(PROFILES["minimal"].desc_check_parameters("PKT_TX") | over)
    assert res.returncode == 0, res.stdout + res.stderr


# ----------------------------------------------------------------------
# SQ fetch: both packet queue types on every profile, each rule
# ----------------------------------------------------------------------
def lint_sq_fetch(params: dict[str, int]) -> subprocess.CompletedProcess:
    return lint_top("axidmaz_sq_fetch", params)


@pytest.mark.parametrize("name", sorted(PROFILES))
@pytest.mark.parametrize("qtype", ["PKT_TX", "PKT_RX"])
def test_sq_fetch_profiles_elaborate(name, qtype):
    res = lint_sq_fetch(PROFILES[name].sq_fetch_parameters(qtype))
    assert res.returncode == 0, res.stdout + res.stderr


SQ_FETCH_BAD = [
    (dict(MM_BYTES_LOG2=7), "MM_BYTES_LOG2 must be 2..6"),
    (dict(Q_ADDR_BITS=31), "Q_ADDR_BITS must be 32..64"),
    (dict(QUEUE=16), "QUEUE must be 0..15"),
    (dict(FETCH_LOG2=5), "FETCH_LOG2 must be 0..ENT_LOG2"),
    (dict(ENT_LOG2=9, FETCH_LOG2=3), "ENT_LOG2 must be 1..8"),
    (dict(MAX_GATHER=17), "2^ENT_LOG2 must hold MAX_GATHER entries"),
]


@pytest.mark.parametrize("over,msg", SQ_FETCH_BAD, ids=[f"bad{i}" for i in range(len(SQ_FETCH_BAD))])
def test_sq_fetch_bad_parameters_rejected(over, msg):
    res = lint_sq_fetch(PROFILES["minimal"].sq_fetch_parameters("PKT_TX") | over)
    out = res.stdout + res.stderr
    assert res.returncode != 0 and "USERERROR" in out and msg in out, out


@pytest.mark.parametrize("over", [dict(ENT_LOG2=1, FETCH_LOG2=0, MAX_GATHER=2), dict(ENT_LOG2=8, FETCH_LOG2=8, MAX_GATHER=255),
                                  dict(MM_BYTES_LOG2=6, Q_ADDR_BITS=64, P_ADDR_BITS=64, QUEUE=15),
                                  dict(MM_BYTES_LOG2=2, Q_ADDR_BITS=32, P_ADDR_BITS=32)])
def test_sq_fetch_boundary_parameters_accepted(over):
    res = lint_sq_fetch(PROFILES["minimal"].sq_fetch_parameters("PKT_TX") | over)
    assert res.returncode == 0, res.stdout + res.stderr


# ----------------------------------------------------------------------
# CQ publisher: every profile, each rule
# ----------------------------------------------------------------------
def lint_cq_pub(params: dict[str, int]) -> subprocess.CompletedProcess:
    return lint_top("axidmaz_cq_pub", params)


@pytest.mark.parametrize("name", sorted(PROFILES))
def test_cq_pub_profiles_elaborate(name):
    res = lint_cq_pub(PROFILES[name].cq_pub_parameters())
    assert res.returncode == 0, res.stdout + res.stderr


CQ_PUB_BAD = [
    (dict(MM_BYTES_LOG2=7), "MM_BYTES_LOG2 must be 2..6"),
    (dict(MM_BYTES_LOG2=1), "MM_BYTES_LOG2 must be 2..6"),
    (dict(Q_ADDR_BITS=31), "Q_ADDR_BITS must be 32..64"),
    (dict(QUEUE=16), "QUEUE must be 0..15"),
    (dict(CPL_LOG2=9, BATCH_LOG2=3), "CPL_LOG2 must be 1..8"),
    (dict(CPL_LOG2=0, BATCH_LOG2=0), "CPL_LOG2 must be 1..8"),
    (dict(CPL_LOG2=2, BATCH_LOG2=3), "BATCH_LOG2 must be 0..CPL_LOG2"),
    (dict(OUT_LOG2=0), "OUT_LOG2 must be 1..6"),
    (dict(OUT_LOG2=7), "OUT_LOG2 must be 1..6"),
]


@pytest.mark.parametrize("over,msg", CQ_PUB_BAD, ids=[f"bad{i}" for i in range(len(CQ_PUB_BAD))])
def test_cq_pub_bad_parameters_rejected(over, msg):
    res = lint_cq_pub(PROFILES["minimal"].cq_pub_parameters() | over)
    out = res.stdout + res.stderr
    assert res.returncode != 0 and "USERERROR" in out and msg in out, out


@pytest.mark.parametrize("over", [dict(CPL_LOG2=1, BATCH_LOG2=0, OUT_LOG2=1), dict(CPL_LOG2=8, BATCH_LOG2=8, OUT_LOG2=6),
                                  dict(MM_BYTES_LOG2=6, Q_ADDR_BITS=64, QUEUE=15),
                                  dict(MM_BYTES_LOG2=2, Q_ADDR_BITS=32)])
def test_cq_pub_boundary_parameters_accepted(over):
    res = lint_cq_pub(PROFILES["minimal"].cq_pub_parameters() | over)
    assert res.returncode == 0, res.stdout + res.stderr


# ----------------------------------------------------------------------
# Queue counters: every profile, each rule
# ----------------------------------------------------------------------
def lint_counters(params: dict[str, int]) -> subprocess.CompletedProcess:
    return lint_top("axidmaz_counters", params)


@pytest.mark.parametrize("name", sorted(PROFILES))
def test_counters_profiles_elaborate(name):
    res = lint_counters(PROFILES[name].counters_parameters())
    assert res.returncode == 0, res.stdout + res.stderr


COUNTERS_BAD = [
    (dict(COUNTER_BITS=31), "COUNTER_BITS must be 0 or 32..64"),
    (dict(COUNTER_BITS=65), "COUNTER_BITS must be 0 or 32..64"),
    (dict(COUNTER_BITS=16), "COUNTER_BITS must be 0 or 32..64"),
    (dict(BYTES_W=0), "BYTES_W must be 1..COUNTER_BITS"),
    (dict(COUNTER_BITS=32, BYTES_W=33), "BYTES_W must be 1..COUNTER_BITS"),
]


@pytest.mark.parametrize("over,msg", COUNTERS_BAD, ids=[f"bad{i}" for i in range(len(COUNTERS_BAD))])
def test_counters_bad_parameters_rejected(over, msg):
    res = lint_counters(PROFILES["ethernet"].counters_parameters() | over)
    out = res.stdout + res.stderr
    assert res.returncode != 0 and "USERERROR" in out and msg in out, out


@pytest.mark.parametrize("over", [dict(COUNTER_BITS=0), dict(COUNTER_BITS=32, BYTES_W=32),
                                  dict(COUNTER_BITS=64, BYTES_W=64), dict(COUNTER_BITS=64, BYTES_W=1)])
def test_counters_boundary_parameters_accepted(over):
    res = lint_counters(PROFILES["ethernet"].counters_parameters() | over)
    assert res.returncode == 0, res.stdout + res.stderr


# ----------------------------------------------------------------------
# Command arbiter: every profile, each rule
# ----------------------------------------------------------------------
def lint_cmd_arb(params: dict[str, int]) -> subprocess.CompletedProcess:
    return lint_top("axidmaz_cmd_arb", params)


@pytest.mark.parametrize("name", sorted(PROFILES))
@pytest.mark.parametrize("mover", ["rd", "wr"])
def test_cmd_arb_profiles_elaborate(name, mover):
    res = lint_cmd_arb(PROFILES[name].cmd_arb_parameters(mover))
    assert res.returncode == 0, res.stdout + res.stderr


CMD_ARB_BAD = [
    (dict(N=0, PRIO=0), "N must be 1..32 requesters"),
    (dict(N=33, PRIO=0), "N must be 1..32 requesters"),
    (dict(N=2, PRIO=4), "PRIO must have a bit per requester only"),
    (dict(N=1, PRIO=2), "PRIO must have a bit per requester only"),
    (dict(N=3, PRIO=0, CHAIN=8), "CHAIN must have a bit per requester only"),
    (dict(CMD_LOG2=0), "2**CMD_LOG2 outstanding commands must be 2..max_cmds"),
    (dict(CMD_LOG2=8), "2**CMD_LOG2 outstanding commands must be 2..max_cmds"),
]


@pytest.mark.parametrize("over,msg", CMD_ARB_BAD, ids=[f"bad{i}" for i in range(len(CMD_ARB_BAD))])
def test_cmd_arb_bad_parameters_rejected(over, msg):
    res = lint_cmd_arb(PROFILES["ethernet"].cmd_arb_parameters() | over)
    out = res.stdout + res.stderr
    assert res.returncode != 0 and "USERERROR" in out and msg in out, out


# (PRIO and CHAIN stay below 2^31: Verilator's -G misreads larger decimal values)
@pytest.mark.parametrize("over", [dict(N=1, PRIO=0), dict(N=1, PRIO=1), dict(N=32, PRIO=0x7FFFFFFF),
                                  dict(N=17, PRIO=0x1FFFF), dict(CMD_LOG2=1), dict(CMD_LOG2=7),
                                  dict(N=31, PRIO=0, CHAIN=0x7FFFFFFF)])
def test_cmd_arb_boundary_parameters_accepted(over):
    res = lint_cmd_arb(PROFILES["ethernet"].cmd_arb_parameters() | over)
    assert res.returncode == 0, res.stdout + res.stderr


def lint_tx_buf(params: dict[str, int]) -> subprocess.CompletedProcess:
    return lint_top("axidmaz_tx_buf", params)


@pytest.mark.parametrize("name", sorted(PROFILES))
def test_tx_buf_profiles_elaborate(name):
    res = lint_tx_buf(PROFILES[name].tx_buf_parameters())
    assert res.returncode == 0, res.stdout + res.stderr


TX_BUF_BAD = [
    (dict(DW_LOG2=1), "DW_LOG2 must be 2..6"),
    (dict(DW_LOG2=7), "DW_LOG2 must be 2..6"),
    (dict(BUF_LOG2=0, PKT_LOG2=0), "BUF_LOG2 must be 1..16"),
    (dict(BUF_LOG2=17), "BUF_LOG2 must be 1..16"),
    (dict(PKT_LOG2=0), "PKT_LOG2 must be 1..BUF_LOG2"),
    (dict(BUF_LOG2=2, PKT_LOG2=3), "PKT_LOG2 must be 1..BUF_LOG2"),
    (dict(SAF=2), "SAF must be 0 or 1"),
]


@pytest.mark.parametrize("over,msg", TX_BUF_BAD, ids=[f"bad{i}" for i in range(len(TX_BUF_BAD))])
def test_tx_buf_bad_parameters_rejected(over, msg):
    res = lint_tx_buf(PROFILES["ethernet"].tx_buf_parameters() | over)
    out = res.stdout + res.stderr
    assert res.returncode != 0 and "USERERROR" in out and msg in out, out


@pytest.mark.parametrize("over", [dict(DW_LOG2=2), dict(DW_LOG2=6), dict(BUF_LOG2=1, PKT_LOG2=1),
                                  dict(BUF_LOG2=16, PKT_LOG2=16), dict(SAF=0)])
def test_tx_buf_boundary_parameters_accepted(over):
    res = lint_tx_buf(PROFILES["ethernet"].tx_buf_parameters() | over)
    assert res.returncode == 0, res.stdout + res.stderr
