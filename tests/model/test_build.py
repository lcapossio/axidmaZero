# axidmaZero - build parameter rules and reference profiles
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

from dataclasses import replace

import pytest

from axidmazero_model import load_abi
from axidmazero_model.build import (ABI04_OPTIONAL, PROFILES, STAGE1, STAGE2_DRE, STAGE2_JUMBO, STAGE2_NONHALT,
                                   STAGE2_ROUTED, STAGE2_SPILL, STAGE2_SPLIT, STAGE2_WINDOWS, BuildParams, build_errors)

ABI = load_abi()


@pytest.mark.parametrize("name", sorted(PROFILES))
def test_profiles_are_legal(name):
    assert build_errors(PROFILES[name]) == []


def test_minimal_build_has_no_optional_feature():
    p = PROFILES["minimal"]
    assert p.caps0() == 0 and p.counter_ffs() == 0 and p.mm_bytes_log2 == 2


def test_reference_builds_keep_the_abi04_facilities():
    for name, p in [*PROFILES.items(), ("stage1", STAGE1), ("stage2_nonhalt", STAGE2_NONHALT),
                    ("stage2_jumbo", STAGE2_JUMBO), ("stage2_windows", STAGE2_WINDOWS),
                    ("stage2_split", STAGE2_SPLIT), ("stage2_routed", STAGE2_ROUTED),
                    ("stage2_dre", STAGE2_DRE), ("stage2_spill", STAGE2_SPILL)]:
        if name != "minimal":
            assert ABI04_OPTIONAL <= p.caps, name


def test_stage2_split_profile():
    assert build_errors(STAGE2_SPLIT) == []
    assert not (STAGE2_NONHALT.caps0() & 1 << ABI.caps["SPLIT_MASTER"])
    assert STAGE2_SPLIT.caps0() == STAGE2_NONHALT.caps0() | 1 << ABI.caps["SPLIT_MASTER"]


def test_stage2_routed_profile():
    assert build_errors(STAGE2_ROUTED) == []
    params = STAGE2_ROUTED.core_parameters()
    assert params["NUM_VECTORS"] == 2 and params["NUM_QUEUES"] == 2
    assert params["CAPS0"] == STAGE2_NONHALT.caps0() | 1 << ABI.caps["IRQ_ROUTING"]


def test_performance_build_is_bandwidth_first():
    p = PROFILES["performance"]
    assert p.mm_bytes_log2 >= 5 and p.max_burst << p.mm_bytes_log2 == 4096   # full 4 KiB bursts
    assert p.rd_outstanding >= 16 and p.wr_outstanding >= 16
    assert "RX_OFFSET" not in p.caps and "DRE" in p.caps     # NET_IP_ALIGN through DRE on a wide stream
    assert {"SPLIT_MASTER", "TX_GATHER", "RX_SPILL"} <= p.caps


def test_counter_cost_follows_width():
    n = len(ABI.counters["names"])
    assert PROFILES["ethernet"].counter_ffs() == 2 * n * 64           # live + snapshot copies
    assert PROFILES["video"].counter_ffs() == 2 * n * 32


def test_caps0_word():
    p = BuildParams(caps=frozenset({"DRE", "COUNTERS"}), counter_bits=48)
    assert p.caps0() == 1 | 1 << 16 and build_errors(p) == []


@pytest.mark.parametrize("over", [
    dict(mm_bytes_log2=5, max_burst=256),           # 8 KiB burst
    dict(max_burst=257),
    dict(rd_outstanding=0),
    dict(rd_outstanding=65),
    dict(wr_outstanding=65),
    dict(axi_ids=0),
    dict(caps=frozenset({"NOT_A_CAP"})),
    dict(clk_hz=1 << 32),                           # RTL [31:0] parameters would truncate
    dict(caps=frozenset({"TIMESTAMP", "FRAME_WRITE"}), has_frame=True, formats=1,
         frame_max_line_bytes=64, frame_max_lines=8, ts_freq=1 << 32),
    dict(caps=frozenset({"TIMESTAMP", "FRAME_WRITE"}), has_frame=True, formats=1,
         frame_max_line_bytes=64, frame_max_lines=8, ts_freq=-1),
    dict(caps=frozenset({"FRAME_WRITE"}), has_frame=True, formats=1,
         frame_max_line_bytes=1 << 32, frame_max_lines=8),
])
def test_implementation_limits(over):
    assert build_errors(replace(PROFILES["minimal"], **over))


@pytest.mark.parametrize("name", ["formats", "frame_max_line_bytes", "frame_max_lines", "clk_hz", "ts_freq"])
@pytest.mark.parametrize("value", [-1, 1 << 32])
def test_u32_parameters(name, value):
    # also on a packet build, where the frame parameters are not used
    for base in (PROFILES["minimal"], PROFILES["video"]):
        errs = build_errors(replace(base, **{name: value}))
        assert any("unsigned 32-bit" in e for e in errs), (name, value, errs)


@pytest.mark.parametrize("n", [1, 2, 31, 32, 63, 64])
def test_rd_mover_command_depth_within_max_cmds(n):
    # twice the bursts in flight, capped at the mover contract's max_cmds
    p = replace(PROFILES["minimal"], rd_outstanding=n)
    assert build_errors(p) == []
    cmds = 1 << p.rd_mover_parameters()["CMD_LOG2"]
    assert min(2 * n, 128) <= cmds <= 128


@pytest.mark.parametrize("n", [1, 2, 31, 32, 63, 64])
def test_wr_mover_command_depth_within_max_cmds(n):
    p = replace(PROFILES["minimal"], wr_outstanding=n)
    assert build_errors(p) == []
    q = p.wr_mover_parameters()
    assert min(2 * n, 128) <= 1 << q["CMD_LOG2"] <= 128
    assert q["WR_OUTSTANDING"] == n and 1 << q["BUF_LOG2"] >= 2 * p.max_burst



# expected CHAIN masks, independent of cmd_arb_parameters: the payload
# requester (after the queues) locks only on a DRE read mover
@pytest.mark.parametrize("name,rd_chain", [("minimal", 0), ("ethernet", 0), ("performance", 1 << 8),
                                           ("video", 1 << 4)])
def test_cmd_arb_chain_only_on_a_dre_read_mover(name, rd_chain):
    p = PROFILES[name]
    rd, wr = p.cmd_arb_parameters("rd"), p.cmd_arb_parameters("wr")
    assert rd["CHAIN"] == rd_chain and wr["CHAIN"] == 0
    assert rd["N"] == wr["N"] == p.num_queues + 1 and rd["PRIO"] == (1 << p.num_queues) - 1


def test_cmd_arb_chain_on_a_merged_dre_gather_build():
    p = replace(PROFILES["ethernet"], caps=PROFILES["ethernet"].caps | {"DRE"})
    assert build_errors(p) == [] and "SPLIT_MASTER" not in p.caps
    assert p.cmd_arb_parameters("rd")["CHAIN"] == 0b100 and p.cmd_arb_parameters("wr")["CHAIN"] == 0


@pytest.mark.parametrize("max_gather,depth", [(16, 16), (64, 64), (128, 64)])
def test_dre_read_credits_fit_a_partial_join(max_gather, depth):
    p = replace(STAGE2_DRE, mm_bytes_log2=6, max_gather=max_gather, cmd_log2=1)
    params = p.core_parameters()
    assert params["CAPS0"] & (1 << ABI.caps["DRE"])
    assert 1 << params["RD_CMD_LOG2"] == depth
    assert p.cmd_arb_parameters("rd")["CMD_LOG2"] == params["RD_CMD_LOG2"]


@pytest.mark.parametrize("name,buf_log2,saf", [("minimal", 9, 0), ("ethernet", 8, 1), ("performance", 10, 1),
                                               ("video", 10, 0)])
def test_tx_buf_holds_the_profile_packets(name, buf_log2, saf):
    p = PROFILES[name]
    t = p.tx_buf_parameters()
    assert t == {"DW_LOG2": p.mm_bytes_log2, "BUF_LOG2": buf_log2, "PKT_LOG2": p.tx_pkts_log2, "SAF": saf}
    beats = -(-p.max_len >> p.mm_bytes_log2)
    assert p.tx_buf_packets * beats <= 1 << buf_log2 < 2 * p.tx_buf_packets * beats


@pytest.mark.parametrize("field,value,msg", [
    ("ent_log2", 0, "ENT_LOG2"), ("fetch_log2", 5, "FETCH_LOG2"), ("cpl_log2", 9, "CPL_LOG2"),
    ("batch_log2", 5, "BATCH_LOG2"), ("out_log2", 0, "OUT_LOG2"), ("cmd_log2", 0, "CMD_LOG2"),
    ("tx_pkts_log2", 0, "TX_PKTS_LOG2"), ("rx_pkt_log2", 9, "RX_PKT_LOG2"), ("chunk", 6, "CHUNK"),
    ("rx_buf_bytes", 2, "RX_BUF_BYTES"), ("rx_buf_bytes", (1 << 19) + 8, "RX_BUF_BYTES")])
def test_depth_rules(field, value, msg):
    # internal depths: each out of range is refused (ethernet: ENT_LOG2 4, CPL_LOG2 4, 64-bit bus)
    errs = build_errors(replace(PROFILES["ethernet"], **{field: value}))
    assert any(msg in e for e in errs), (field, value, errs)


def test_rx_fifo_limit_is_the_rtl_limit():
    # 65536 beats (RBUF_LOG2 16, the rx_port maximum) is legal, one beat more is not
    eth = PROFILES["ethernet"]
    assert build_errors(replace(eth, rx_buf_bytes=1 << 19)) == []
    assert replace(eth, rx_buf_bytes=1 << 19).rxq_parameters()["RBUF_LOG2"] == 16


def test_depth_defaults_keep_the_reference_geometry():
    # the defaults are the depths before they were build parameters
    p = PROFILES["ethernet"]
    assert p.sq_fetch_parameters("PKT_TX")["ENT_LOG2"] == 4 and p.sq_fetch_parameters("PKT_TX")["FETCH_LOG2"] == 3
    assert {k: p.cq_pub_parameters()[k] for k in ("CPL_LOG2", "BATCH_LOG2", "OUT_LOG2")} ==         {"CPL_LOG2": 4, "BATCH_LOG2": 3, "OUT_LOG2": 2}
    assert p.rxq_parameters()["RPKT_LOG2"] == 3 and p.rxq_parameters()["CHUNK"] == 256


def test_tx_buf_rules():
    eth = PROFILES["ethernet"]
    assert "TX_BUF_PACKETS must be 1..4" in build_errors(replace(eth, tx_buf_packets=0))
    assert "TX_BUF_PACKETS must be 1..4" in build_errors(replace(eth, tx_buf_packets=5))
    assert build_errors(replace(eth, tx_buf_packets=4)) == []
    # 4 packets of 131,072 bytes on a 32-bit bus: 131,072 beats
    big = replace(PROFILES["minimal"], max_len=1 << 17, tx_buf_packets=4)
    assert any("65536 beats" in e for e in build_errors(big))
    assert replace(PROFILES["minimal"], tx_buf_packets=1).tx_buf_parameters()["BUF_LOG2"] == 9
    assert replace(eth, max_len=1).tx_buf_parameters() == {"DW_LOG2": 3, "BUF_LOG2": 1, "PKT_LOG2": 1, "SAF": 1}


def test_descriptor_model_refuses_lines_beyond_the_tag():
    from axidmazero_model.desc import Build
    Build(max_lines=1 << 16)
    with pytest.raises(ValueError):
        Build(max_lines=(1 << 16) + 1)


def test_every_width_combination_is_buildable():
    # Widths are free synthesis parameters.
    for mm in range(2, 7):
        for st in range(0, 7):
            for addr in (32, 40, 48, 64):
                p = BuildParams(mm_bytes_log2=mm, st_bytes_log2=st, q_addr_bits=addr, p_addr_bits=addr)
                assert build_errors(p) == [], (mm, st, addr)


@pytest.mark.parametrize("name", sorted(PROFILES))
def test_discovery_registers_decode_back(name):
    # the words a board test expects (fpga/arty_a7) carry the build parameters
    p = PROFILES[name]
    regs = p.discovery_regs(ABI)
    qi, bi, ci = ABI.mreg("QUEUE_INFO"), ABI.mreg("BUS_INFO"), ABI.mreg("COUNTER_INFO")
    assert qi.field("NUM_QUEUES").get(regs["QUEUE_INFO"]) == p.num_queues
    assert qi.field("MAX_GATHER").get(regs["QUEUE_INFO"]) == p.max_gather
    assert bi.field("MM_BYTES_LOG2").get(regs["BUS_INFO"]) == p.mm_bytes_log2
    assert ci.field("COUNTER_BITS").get(regs["COUNTER_INFO"]) == p.counter_bits
    assert regs["CAPS0"] == p.caps0(ABI) and regs["ID"] == ABI.meta["id"]
    assert set(regs) <= {r.name for r in ABI.mgmt_regs}


@pytest.mark.parametrize("name", sorted(PROFILES))
def test_mover_len_bits_bound_every_command(name):
    # the movers' LEN_BITS hold the largest command each frontend issues;
    # frame builds keep 32 (their commands are not bounded this way)
    p = PROFILES[name]
    rd, wr = p.rd_mover_parameters()["LEN_BITS"], p.wr_mover_parameters()["LEN_BITS"]
    if p.has_frame:
        assert rd == wr == 32
        return
    assert max(p.max_len, 32 << p.fetch_log2) < 1 << rd and 8 <= rd <= 32
    assert max(p.chunk, 64, 32 << p.batch_log2) < 1 << wr and 8 <= wr <= 32
    assert p.core_parameters()["RD_LEN_BITS"] == rd and p.core_parameters()["WR_LEN_BITS"] == wr
