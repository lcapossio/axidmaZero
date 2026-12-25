# axidmaZero - pytest entry point for the cocotb RTL tests (Icarus)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import dataclasses
import shutil
import sys
from pathlib import Path

import pytest

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
GEN = ROOT / "build" / "gen"
RTL = ROOT / "rtl"

if shutil.which("iverilog") is None:
    pytest.skip("iverilog not found in PATH: RTL tests skipped", allow_module_level=True)
if not (GEN / "axidmazero_abi.vh").exists():
    pytest.skip("build/gen/axidmazero_abi.vh missing: run python scripts/gen_abi.py",
                allow_module_level=True)

from cocotb_tools.runner import get_runner  # noqa: E402

from axidmazero_model.build import (  # noqa: E402
    ABI04_OPTIONAL, PROFILES, STAGE1, STAGE2_DRE, STAGE2_JUMBO, STAGE2_ROUTED, STAGE2_SG_32_TUNED, STAGE2_SPILL,
    STAGE2_SPLIT, STAGE2_WINDOWS,
)
from axidmazero_model.lite import LiteParams  # noqa: E402


def run_test(runner, top, module, build_dir):
    """Run a cocotb module on a built top. The simulator runs in build_dir
    (results and any waves stay out of the source tree); the runner passes
    sys.path on, so the cocotb module directory is made importable. Icarus
    prints a run-time $error (the RTL's protocol checks) and goes on, so the
    log is kept and any such message fails the test as well."""
    if str(HERE) not in sys.path:
        sys.path.insert(0, str(HERE))
    log = Path(build_dir) / "sim.log"
    text = ""
    try:
        runner.test(hdl_toplevel=top, test_module=module, test_dir=build_dir, build_dir=build_dir,
                    log_file=log)
    finally:
        if log.exists():
            text = log.read_text(encoding="utf-8", errors="replace")
            sys.stdout.write(text)
    errors = [ln for ln in text.splitlines() if ln.startswith("ERROR: ")]
    assert not errors, f"{len(errors)} RTL $error messages, the first: {errors[0]}"

# one variant per reference build: widths, counters and frame support vary
CSR_PARAMS = {name: p.csr_parameters() for name, p in PROFILES.items()}
CSR_PARAMS["minimal_all"] = dataclasses.replace(PROFILES["minimal"], caps=ABI04_OPTIONAL).csr_parameters()
CSR_PARAMS["no_watchdog"] = dataclasses.replace(PROFILES["minimal"], caps=ABI04_OPTIONAL - {"WATCHDOG"}).csr_parameters()
CSR_PARAMS["no_fault_detail"] = dataclasses.replace(PROFILES["ethernet"], caps=PROFILES["ethernet"].caps - {"FAULT_DETAIL"}).csr_parameters()
CSR_PARAMS["routed"] = dataclasses.replace(STAGE2_ROUTED, num_queues=10, num_vectors=3).csr_parameters()


@pytest.mark.parametrize("variant", sorted(CSR_PARAMS))
def test_mgmt_csr(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"mgmt_csr_{variant}"
    runner.build(sources=[ROOT / "rtl" / "axidmaz_mgmt_csr.v"], includes=[GEN, RTL],
                 hdl_toplevel="axidmaz_mgmt_csr", parameters=CSR_PARAMS[variant], build_dir=build_dir,
                 timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_mgmt_csr", "cocotb_mgmt_csr", build_dir)


def test_arty_core():
    """The board harness (four profiles behind a decoder), checked as on the board."""
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / "arty_core"
    runner.build(sources=[ROOT / "fpga" / "arty_a7" / "rtl" / "axidmaz_arty_core.v",
                          ROOT / "rtl" / "axidmaz_mgmt_csr.v"], includes=[GEN, RTL],
                 hdl_toplevel="axidmaz_arty_core", build_dir=build_dir, timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_arty_core", "cocotb_arty_core", build_dir)


# the read mover on each reference profile, plus corner builds
RD_PARAMS = {name: p.rd_mover_parameters() for name, p in PROFILES.items()}
RD_PARAMS["windows"] = RD_PARAMS["ethernet"] | {"NUM_WINDOWS": 2, "LEN_BITS": 32}
RD_PARAMS["len32"] = RD_PARAMS["ethernet"] | {"LEN_BITS": 32}         # long commands, 4 KiB crossings
RD_PARAMS["dw512"] = RD_PARAMS["ethernet"] | {"DW_LOG2": 6, "MAX_BURST": 64, "BUF_LOG2": 7, "ADDR_BITS": 48,
                                             "NUM_WINDOWS": 2}
RD_PARAMS["tight"] = RD_PARAMS["minimal"] | {"MAX_BURST": 4, "RD_OUTSTANDING": 2, "BUF_LOG2": 2, "CMD_LOG2": 1}
for width_log2 in range(2, 7):
    RD_PARAMS[f"dre{8 << width_log2}"] = RD_PARAMS["windows"] | {
        "DW_LOG2": width_log2, "DRE": 1, "ADDR_BITS": 48, "CMD_LOG2": max(4, width_log2),
    }


@pytest.mark.parametrize("variant", sorted(RD_PARAMS))
def test_rd_mover(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"rd_mover_{variant}"
    runner.build(sources=[RTL / "axidmaz_fifo.v", RTL / "axidmaz_rd_mover.v"], includes=[GEN, RTL],
                 hdl_toplevel="axidmaz_rd_mover", parameters=RD_PARAMS[variant], build_dir=build_dir,
                 timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_rd_mover", "cocotb_rd_mover", build_dir)


# the write mover on each reference profile, plus corner builds
WR_PARAMS = {name: p.wr_mover_parameters() for name, p in PROFILES.items()}
WR_PARAMS["windows"] = WR_PARAMS["ethernet"] | {"NUM_WINDOWS": 2, "LEN_BITS": 32}
WR_PARAMS["dw512"] = WR_PARAMS["ethernet"] | {"DW_LOG2": 6, "MAX_BURST": 64, "BUF_LOG2": 7, "ADDR_BITS": 48,
                                             "LEN_BITS": 32, "NUM_WINDOWS": 2}
WR_PARAMS["len32"] = WR_PARAMS["ethernet"] | {"LEN_BITS": 32}         # long commands, 4 KiB crossings
WR_PARAMS["tight"] = WR_PARAMS["minimal"] | {"MAX_BURST": 4, "WR_OUTSTANDING": 1, "BUF_LOG2": 2, "CMD_LOG2": 1}
for width_log2 in range(2, 7):
    WR_PARAMS[f"dre{8 << width_log2}"] = WR_PARAMS["windows"] | {
        "DW_LOG2": width_log2, "DRE": 1, "ADDR_BITS": 48,
    }


@pytest.mark.parametrize("variant", sorted(WR_PARAMS))
def test_wr_mover(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"wr_mover_{variant}"
    runner.build(sources=[RTL / "axidmaz_fifo.v", RTL / "axidmaz_wr_mover.v"], includes=[GEN, RTL],
                 hdl_toplevel="axidmaz_wr_mover", parameters=WR_PARAMS[variant], build_dir=build_dir,
                 timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_wr_mover", "cocotb_wr_mover", build_dir)


PKT_IN_PARAMS = {name: p.pkt_in_parameters() for name, p in PROFILES.items()}
PKT_IN_PARAMS["st16"] = {"ST_LOG2": 1, "DW_LOG2": 3, "RX_OFFSET": 1}
PKT_IN_PARAMS["same"] = {"ST_LOG2": 3, "DW_LOG2": 3, "RX_OFFSET": 0}
PKT_IN_PARAMS["dw512"] = {"ST_LOG2": 0, "DW_LOG2": 6, "RX_OFFSET": 1}
PKT_IN_PARAMS["dw512_st16"] = {"ST_LOG2": 1, "DW_LOG2": 6, "RX_OFFSET": 1}
PKT_IN_PARAMS["st512"] = {"ST_LOG2": 6, "DW_LOG2": 6, "RX_OFFSET": 0}


@pytest.mark.parametrize("variant", sorted(PKT_IN_PARAMS))
def test_pkt_in(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"pkt_in_{variant}"
    runner.build(sources=[RTL / "axidmaz_fifo.v", RTL / "axidmaz_pkt_in.v"], includes=[GEN, RTL],
                 hdl_toplevel="axidmaz_pkt_in", parameters=PKT_IN_PARAMS[variant], build_dir=build_dir,
                 timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_pkt_in", "cocotb_pkt_in", build_dir)


# the packet input port on the write mover: each profile's mover and port
PKT_WR_PARAMS = {name: p.wr_mover_parameters() | {k: v for k, v in p.pkt_in_parameters().items() if k != "DW_LOG2"}
                 for name, p in PROFILES.items()}
PKT_WR_PARAMS["tight"] = WR_PARAMS["tight"] | {"ST_LOG2": 1, "RX_OFFSET": 1}
PKT_WR_PARAMS["dre64"] = WR_PARAMS["dre64"] | {"ST_LOG2": 0, "RX_OFFSET": 1}


@pytest.mark.parametrize("variant", sorted(PKT_WR_PARAMS))
def test_pkt_wr(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"pkt_wr_{variant}"
    runner.build(sources=[RTL / "axidmaz_fifo.v", RTL / "axidmaz_wr_mover.v", RTL / "axidmaz_pkt_in.v",
                          HERE / "axidmaz_tb_pkt_wr.v"], includes=[GEN, RTL],
                 hdl_toplevel="axidmaz_tb_pkt_wr", parameters=PKT_WR_PARAMS[variant], build_dir=build_dir,
                 timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_tb_pkt_wr", "cocotb_pkt_wr", build_dir)


PKT_OUT_PARAMS = {name: p.pkt_out_parameters() for name, p in PROFILES.items()}
PKT_OUT_PARAMS["same"] = {"ST_LOG2": 3, "DW_LOG2": 3}
PKT_OUT_PARAMS["dw512"] = {"ST_LOG2": 0, "DW_LOG2": 6}
PKT_OUT_PARAMS["st512"] = {"ST_LOG2": 6, "DW_LOG2": 6}


@pytest.mark.parametrize("variant", sorted(PKT_OUT_PARAMS))
def test_pkt_out(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"pkt_out_{variant}"
    runner.build(sources=[RTL / "axidmaz_pkt_out.v"], includes=[GEN, RTL],
                 hdl_toplevel="axidmaz_pkt_out", parameters=PKT_OUT_PARAMS[variant], build_dir=build_dir,
                 timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_pkt_out", "cocotb_pkt_out", build_dir)


# a queue of each type on the build that has it: ring sizes, address widths
# and the Q_CFG capabilities vary
QUEUE_CSR_PARAMS = {
    "tx_minimal": PROFILES["minimal"].queue_csr_parameters("PKT_TX"),
    "rx_bare": dataclasses.replace(PROFILES["minimal"], caps=frozenset()).queue_csr_parameters("PKT_RX"),
    # one optional register absent at a time: each follows its own bit
    **{f"tx_no_{c.lower()}": dataclasses.replace(PROFILES["minimal"], caps=ABI04_OPTIONAL - {c}).queue_csr_parameters("PKT_TX")
       for c in ("EPOCH_ECHO", "MAX_PACKET_RW", "AXI_ATTR_RW")},
    "rx_ethernet": PROFILES["ethernet"].queue_csr_parameters("PKT_RX"),
    "rx_performance": PROFILES["performance"].queue_csr_parameters("PKT_RX"),
    "tx_performance": PROFILES["performance"].queue_csr_parameters("PKT_TX"),
    "wr_video": PROFILES["video"].queue_csr_parameters("FRAME_WR"),
    "rd_video": PROFILES["video"].queue_csr_parameters("FRAME_RD"),
    # RX offset on a 32-bit payload bus: offsets 4..7 are encodable but too large
    "rx_offset32": PROFILES["ethernet"].queue_csr_parameters("PKT_RX") | {"MM_BYTES_LOG2": 2},
    "rx_addr_shadow": STAGE2_SG_32_TUNED.queue_csr_parameters("PKT_RX") | {"COMPACT_ADDR": 1},
}


DESC_CHECK_PARAMS = {
    "tx_minimal": PROFILES["minimal"].desc_check_parameters("PKT_TX"),
    "tx_ethernet": PROFILES["ethernet"].desc_check_parameters("PKT_TX"),
    "tx_performance": PROFILES["performance"].desc_check_parameters("PKT_TX"),
    "rx_minimal": PROFILES["minimal"].desc_check_parameters("PKT_RX"),
    "rx_ethernet": PROFILES["ethernet"].desc_check_parameters("PKT_RX"),
    "rx_performance": PROFILES["performance"].desc_check_parameters("PKT_RX"),
    # a byte shifter built: any alignment, any segment length
    "tx_dre": PROFILES["ethernet"].desc_check_parameters("PKT_TX") | {"DRE": 1},
    # gather without TX_METADATA: segment metadata is not compared
    "tx_gather_nometa": PROFILES["ethernet"].desc_check_parameters("PKT_TX") | {"META": 0},
}


@pytest.mark.parametrize("variant", sorted(DESC_CHECK_PARAMS))
def test_desc_check(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"desc_check_{variant}"
    runner.build(sources=[RTL / "axidmaz_desc_check.v"], includes=[GEN, RTL],
                 hdl_toplevel="axidmaz_desc_check", parameters=DESC_CHECK_PARAMS[variant], build_dir=build_dir,
                 timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_desc_check", "cocotb_desc_check", build_dir)


SQ_FETCH_PARAMS = {
    "tx_minimal": PROFILES["minimal"].sq_fetch_parameters("PKT_TX"),
    "tx_ethernet": PROFILES["ethernet"].sq_fetch_parameters("PKT_TX", queue=3),
    "tx_performance": PROFILES["performance"].sq_fetch_parameters("PKT_TX", queue=15),
    "tx_video": PROFILES["video"].sq_fetch_parameters("PKT_TX", queue=1),
    "rx_minimal": PROFILES["minimal"].sq_fetch_parameters("PKT_RX"),
    "rx_ethernet": PROFILES["ethernet"].sq_fetch_parameters("PKT_RX", queue=1),
    "rx_performance": PROFILES["performance"].sq_fetch_parameters("PKT_RX", queue=7),
    # the smallest buffer: two entries, one per fetch
    "tight": PROFILES["minimal"].sq_fetch_parameters("PKT_TX") | {"ENT_LOG2": 1, "FETCH_LOG2": 0},
    # TX METADATA ignored: gather segments may differ, the buffer holds 0
    "tx_nometa": PROFILES["ethernet"].sq_fetch_parameters("PKT_TX", queue=2) | {"META": 0},
}


CQ_PUB_PARAMS = {
    "minimal": PROFILES["minimal"].cq_pub_parameters(),
    "ethernet": PROFILES["ethernet"].cq_pub_parameters(queue=3),
    "performance": PROFILES["performance"].cq_pub_parameters(queue=15),
    "video": PROFILES["video"].cq_pub_parameters(queue=1),
    # the smallest buffers: two completions, one entry per write, two writes outstanding
    "tight": PROFILES["minimal"].cq_pub_parameters() | {"CPL_LOG2": 1, "BATCH_LOG2": 0, "OUT_LOG2": 1},
    # every limit at its top on a 32-bit bus: 256 completions, writes of up
    # to 256 entries (8 KiB), 64 outstanding, 64-bit queue addresses
    "big": PROFILES["minimal"].cq_pub_parameters() | {"Q_ADDR_BITS": 64, "CPL_LOG2": 8, "BATCH_LOG2": 8,
                                                      "OUT_LOG2": 6},
    # a whole 64-entry batch per write on a 256-bit bus
    "wide": PROFILES["performance"].cq_pub_parameters() | {"CPL_LOG2": 6, "BATCH_LOG2": 6, "OUT_LOG2": 3},
    "dw512": dataclasses.replace(PROFILES["ethernet"], mm_bytes_log2=6).cq_pub_parameters(),
    "serial": STAGE2_SG_32_TUNED.cq_pub_parameters() | {"RING_LOG2_MAX": 10, "SERIAL_QUEUE": 1, "SEQ_CHECK_BITS": 13},
}


COUNTERS_PARAMS = {
    "minimal": PROFILES["minimal"].counters_parameters(),          # none built
    "ethernet": PROFILES["ethernet"].counters_parameters(),        # 64-bit
    "video": PROFILES["video"].counters_parameters(),              # 32-bit
    # an odd width, and byte amounts narrower than the counter
    "odd": PROFILES["ethernet"].counters_parameters() | {"COUNTER_BITS": 48, "BYTES_W": 14},
    # byte amounts as wide as the counter (above 32 bits)
    "wide": PROFILES["ethernet"].counters_parameters() | {"COUNTER_BITS": 64, "BYTES_W": 64},
}


CMD_ARB_PARAMS = {
    "minimal": PROFILES["minimal"].cmd_arb_parameters(),            # 2 queues + payload
    "ethernet": PROFILES["ethernet"].cmd_arb_parameters("wr"),
    "performance": PROFILES["performance"].cmd_arb_parameters(),    # 8 queues + payload
    "video": PROFILES["video"].cmd_arb_parameters(),
    # (CHAIN: whose JOIN chains keep the grant, several in some variants)
    "single": {"N": 1, "PRIO": 0, "CMD_LOG2": 4, "CHAIN": 1},
    "flat": {"N": 4, "PRIO": 0, "CMD_LOG2": 2, "CHAIN": 0b0101},     # one class
    "allhi": {"N": 3, "PRIO": 7, "CMD_LOG2": 3, "CHAIN": 0b110},
    # result addresses for FAULT_ADDR
    "addr32": {"N": 3, "PRIO": 0, "CMD_LOG2": 2, "CHAIN": 0, "ADDR_BITS": 32},
    "addr64": {"N": 2, "PRIO": 1, "CMD_LOG2": 3, "CHAIN": 0b10, "ADDR_BITS": 64},
    # several requesters in each class, two commands outstanding
    "tight": {"N": 5, "PRIO": 0b10110, "CMD_LOG2": 1, "CHAIN": 0b00011},
    # 16 queues + payload, max_cmds outstanding
    "wide": {"N": 17, "PRIO": 0xFFFF, "CMD_LOG2": 7, "CHAIN": 1 << 16},
    # 32 requesters, the classes alternating (PRIO bit 31 set), so both
    # masks span every index; and 32 in one class
    "max": {"N": 32, "PRIO": 0xAAAAAAAA, "CMD_LOG2": 5, "CHAIN": 0xFFFFFFFF},
    "max_flat": {"N": 32, "PRIO": 0, "CMD_LOG2": 5, "CHAIN": 0x80000001},
}


@pytest.mark.parametrize("variant", sorted(CMD_ARB_PARAMS))
def test_cmd_arb(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"cmd_arb_{variant}"
    runner.build(sources=[RTL / "axidmaz_cmd_arb.v"], includes=[GEN, RTL], hdl_toplevel="axidmaz_cmd_arb",
                 parameters=CMD_ARB_PARAMS[variant], build_dir=build_dir, timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_cmd_arb", "cocotb_cmd_arb", build_dir)


TX_BUF_PARAMS = {name: p.tx_buf_parameters() for name, p in PROFILES.items()}
TX_BUF_PARAMS |= {
    # 8 beats, 4 packets: the packet FIFO fills before the beats do
    "tiny": {"DW_LOG2": 2, "BUF_LOG2": 3, "PKT_LOG2": 2, "SAF": 0},
    "tiny_saf": {"DW_LOG2": 2, "BUF_LOG2": 3, "PKT_LOG2": 2, "SAF": 1},
    "two": {"DW_LOG2": 3, "BUF_LOG2": 1, "PKT_LOG2": 1, "SAF": 1},
    "wide": {"DW_LOG2": 6, "BUF_LOG2": 6, "PKT_LOG2": 3, "SAF": 1},
}


@pytest.mark.parametrize("variant", sorted(TX_BUF_PARAMS))
def test_tx_buf(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"tx_buf_{variant}"
    runner.build(sources=[RTL / "axidmaz_fifo.v", RTL / "axidmaz_tx_buf.v"], includes=[GEN, RTL],
                 hdl_toplevel="axidmaz_tx_buf", parameters=TX_BUF_PARAMS[variant], build_dir=build_dir,
                 timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_tx_buf", "cocotb_tx_buf", build_dir)


@pytest.mark.parametrize("variant", sorted(COUNTERS_PARAMS))
def test_counters(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"counters_{variant}"
    runner.build(sources=[RTL / "axidmaz_counters.v"], includes=[GEN, RTL], hdl_toplevel="axidmaz_counters",
                 parameters=COUNTERS_PARAMS[variant], build_dir=build_dir, timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_counters", "cocotb_counters", build_dir)


@pytest.mark.parametrize("variant", sorted(CQ_PUB_PARAMS))
def test_cq_pub(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"cq_pub_{variant}"
    runner.build(sources=[RTL / "axidmaz_fifo.v", RTL / "axidmaz_cq_pub.v"],
                 includes=[GEN, RTL], hdl_toplevel="axidmaz_cq_pub", parameters=CQ_PUB_PARAMS[variant],
                 build_dir=build_dir, timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_cq_pub", "cocotb_cq_pub", build_dir)


@pytest.mark.parametrize("variant", sorted(SQ_FETCH_PARAMS))
def test_sq_fetch(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"sq_fetch_{variant}"
    runner.build(sources=[RTL / "axidmaz_fifo.v", RTL / "axidmaz_desc_check.v", RTL / "axidmaz_sq_fetch.v"],
                 includes=[GEN, RTL], hdl_toplevel="axidmaz_sq_fetch", parameters=SQ_FETCH_PARAMS[variant],
                 build_dir=build_dir, timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_sq_fetch", "cocotb_sq_fetch", build_dir)


@pytest.mark.parametrize("variant", sorted(QUEUE_CSR_PARAMS))
def test_queue_csr(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"queue_csr_{variant}"
    runner.build(sources=[RTL / "axidmaz_queue_csr.v"], includes=[GEN, RTL],
                 hdl_toplevel="axidmaz_queue_csr", parameters=QUEUE_CSR_PARAMS[variant], build_dir=build_dir,
                 timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_queue_csr", "cocotb_queue_csr", build_dir)


TX_SCHED_PARAMS = {
    "minimal": PROFILES["minimal"].tx_sched_parameters(),
    "ethernet": PROFILES["ethernet"].tx_sched_parameters(queue=3),
    "performance": PROFILES["performance"].tx_sched_parameters(queue=15),
    "video": PROFILES["video"].tx_sched_parameters(queue=1),
    # small rings: the segment ring holds exactly one largest packet, two
    # packets in flight, a 16-beat buffer
    "tight": {"QUEUE": 2, "P_ADDR_BITS": 32, "DW_LOG2": 2, "BUF_LOG2": 4, "MAX_GATHER": 4, "SEG_LOG2": 2,
              "PKT_LOG2": 1},
    # no gather, 64-bit addresses on a 256-bit bus
    "single": {"QUEUE": 5, "P_ADDR_BITS": 64, "DW_LOG2": 5, "BUF_LOG2": 6, "MAX_GATHER": 1, "SEG_LOG2": 2,
               "PKT_LOG2": 2},
}


@pytest.mark.parametrize("variant", sorted(TX_SCHED_PARAMS))
def test_tx_sched(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"tx_sched_{variant}"
    runner.build(sources=[RTL / "axidmaz_tx_sched.v"], includes=[GEN, RTL], hdl_toplevel="axidmaz_tx_sched",
                 parameters=TX_SCHED_PARAMS[variant], build_dir=build_dir, timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_tx_sched", "cocotb_tx_sched", build_dir)


def _txq_params(p):
    rd, wr = p.rd_mover_parameters(), p.wr_mover_parameters()
    return {k: v for k, v in p.txq_parameters().items() if k != "QUEUE"} | {
        "MAX_BURST": rd["MAX_BURST"], "RD_OUTSTANDING": rd["RD_OUTSTANDING"], "RD_BUF_LOG2": rd["BUF_LOG2"],
        "RD_CMD_LOG2": rd["CMD_LOG2"], "RD_LEN_BITS": rd["LEN_BITS"], "WR_OUTSTANDING": wr["WR_OUTSTANDING"],
        "WR_BUF_LOG2": wr["BUF_LOG2"],
        "WR_CMD_LOG2": wr["CMD_LOG2"], "WR_LEN_BITS": wr["LEN_BITS"]}


TXQ_PARAMS = {name: _txq_params(p) for name, p in PROFILES.items() if name != "video"}
# gather without TX_METADATA: segments with differing METADATA are sent
TXQ_PARAMS["ethernet_nometa"] = _txq_params(dataclasses.replace(
    PROFILES["ethernet"], caps=PROFILES["ethernet"].caps - {"TX_METADATA"}))


@pytest.mark.parametrize("variant", sorted(TXQ_PARAMS))
def test_txq(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"txq_{variant}"
    srcs = ["fifo", "queue_csr", "desc_check", "sq_fetch", "tx_sched", "tx_buf", "pkt_out", "cq_pub",
            "txq", "cmd_arb", "rd_mover", "wr_mover", "watchdog", "counters"]
    runner.build(sources=[RTL / f"axidmaz_{s}.v" for s in srcs] + [HERE / "axidmaz_tb_txq.v"],
                 includes=[GEN, RTL], hdl_toplevel="axidmaz_tb_txq", parameters=TXQ_PARAMS[variant],
                 build_dir=build_dir, timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_tb_txq", "cocotb_txq", build_dir)


def _rxq_params(p, small=0):
    rd, wr = p.rd_mover_parameters(), p.wr_mover_parameters()
    q = {k: v for k, v in p.rxq_parameters().items() if k != "QUEUE"}
    if small:
        # pieces of `small` beats through a 16-beat FIFO of 2 packets: every boundary case
        q |= {"CHUNK": small << p.mm_bytes_log2, "RBUF_LOG2": 4, "RPKT_LOG2": 1}
    return q | {
        "MAX_BURST": rd["MAX_BURST"], "RD_OUTSTANDING": rd["RD_OUTSTANDING"], "RD_BUF_LOG2": rd["BUF_LOG2"],
        "RD_CMD_LOG2": rd["CMD_LOG2"], "RD_LEN_BITS": rd["LEN_BITS"], "WR_OUTSTANDING": wr["WR_OUTSTANDING"],
        "WR_BUF_LOG2": wr["BUF_LOG2"],
        "WR_CMD_LOG2": wr["CMD_LOG2"], "WR_LEN_BITS": wr["LEN_BITS"]}


RXQ_PARAMS = {name: _rxq_params(p) for name, p in PROFILES.items() if name != "video"} | {
    f"{name}_small": _rxq_params(PROFILES[name], small=2) for name in ("minimal", "ethernet")} | {
    "minimal_tiny": _rxq_params(PROFILES["minimal"], small=1),
    "stage2_dre_small": _rxq_params(STAGE2_DRE, small=2)}


@pytest.mark.parametrize("variant", sorted(RXQ_PARAMS))
def test_rxq(variant):
    run_rxq(variant, RXQ_PARAMS[variant], "cocotb_rxq")


@pytest.mark.parametrize("variant,profile", [
    ("spill", STAGE2_SPILL),
    ("spill_aligned", dataclasses.replace(STAGE2_SPILL, caps=STAGE2_SPILL.caps - {"DRE"})),
    ("spill_512", dataclasses.replace(STAGE2_SPILL, mm_bytes_log2=6)),
])
def test_rx_spill(variant, profile):
    run_rxq(variant, _rxq_params(profile, small=2), "cocotb_rx_spill")


def run_rxq(variant, parameters, test_module):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"rxq_{variant}"
    srcs = ["fifo", "queue_csr", "desc_check", "sq_fetch", "pkt_in", "rx_port", "rx_sched", "cq_pub",
            "rxq", "cmd_arb", "rd_mover", "wr_mover", "watchdog", "counters"]
    runner.build(sources=[RTL / f"axidmaz_{s}.v" for s in srcs] + [HERE / "axidmaz_tb_rxq.v"],
                 includes=[GEN, RTL], hdl_toplevel="axidmaz_tb_rxq", parameters=parameters,
                 build_dir=build_dir, timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_tb_rxq", test_module, build_dir)


# the two-queue core; a slow CLK_HZ keeps the watchdog's microseconds short
# (10 clocks; 3.3 on minimal, a fractional tick rate)
CORE_PARAMS = {name: dataclasses.replace(p, clk_hz=hz).core_parameters()
               for name, p, hz in (("stage1", STAGE1, 10_000_000), ("stage2_jumbo", STAGE2_JUMBO, 10_000_000),
                                   ("stage2_windows", STAGE2_WINDOWS, 10_000_000),
                                   ("stage2_split", STAGE2_SPLIT, 10_000_000),
                                   ("stage2_routed", STAGE2_ROUTED, 10_000_000),
                                   ("stage2_sg_32_tuned", STAGE2_SG_32_TUNED, 10_000_000),
                                   ("stage2_sg_32_st32", dataclasses.replace(STAGE2_SG_32_TUNED, st_bytes_log2=2),
                                    10_000_000),
                                   ("stage2_sg_32_dre", dataclasses.replace(STAGE2_SG_32_TUNED,
                                       caps=STAGE2_SG_32_TUNED.caps | {"DRE", "NONHALT"}), 10_000_000),
                                   ("stage2_dre", STAGE2_DRE, 10_000_000),
                                   ("stage2_spill", STAGE2_SPILL, 10_000_000),
                                   ("stage2_dre_512", dataclasses.replace(STAGE2_DRE, mm_bytes_log2=6,
                                                                          caps=STAGE2_DRE.caps | {"SPLIT_MASTER"}),
                                    10_000_000),
                                   ("stage2_split_512", dataclasses.replace(STAGE2_SPLIT, mm_bytes_log2=6,
                                                                          q_addr_bits=40), 10_000_000),
                                   ("dw512", dataclasses.replace(STAGE1, mm_bytes_log2=6), 10_000_000),
                                   ("minimal", PROFILES["minimal"], 3_300_000),
                                   ("minimal_all", dataclasses.replace(PROFILES["minimal"], caps=ABI04_OPTIONAL), 3_300_000),
                                   # one facility off: counters without the record, the record without the watchdog
                                   ("stage1_no_fault_detail", dataclasses.replace(STAGE1, caps=STAGE1.caps - {"FAULT_DETAIL"}),
                                    10_000_000),
                                   ("minimal_no_watchdog", dataclasses.replace(PROFILES["minimal"],
                                                                               caps=ABI04_OPTIONAL - {"WATCHDOG"}), 3_300_000))}


@pytest.mark.parametrize("variant", sorted(CORE_PARAMS))
def test_core(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"core_{variant}"
    srcs = ["fifo", "queue_csr", "desc_check", "sq_fetch", "tx_sched", "tx_buf", "pkt_out", "pkt_in", "rx_port",
            "rx_sched", "cq_pub", "txq", "rxq", "cmd_arb", "rd_mover", "wr_mover", "watchdog", "counters",
            "mgmt_csr", "q_mover", "sq_serial", "sq_store", "core"]
    runner.build(sources=[RTL / f"axidmaz_{s}.v" for s in srcs], includes=[GEN, RTL], hdl_toplevel="axidmaz_core",
                 parameters=CORE_PARAMS[variant], build_dir=build_dir, timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_core", "cocotb_core", build_dir)


@pytest.mark.parametrize("write", [0, 1], ids=["read", "write"])
def test_q_mover(write):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"q_mover_{write}"
    runner.build(sources=[RTL / "axidmaz_q_mover.v"], includes=[GEN, RTL], hdl_toplevel="axidmaz_q_mover",
                 parameters={"WRITE": write}, build_dir=build_dir, timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_q_mover", "cocotb_q_mover", build_dir)


def test_sq_store():
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / "sq_store"
    runner.build(sources=[RTL / "axidmaz_sq_store.v"], hdl_toplevel="axidmaz_sq_store",
                 parameters={"DEPTH_LOG2": 2}, build_dir=build_dir, timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_sq_store", "cocotb_sq_store", build_dir)


# the lite core on both tiers, and with 2 and 4 AXI bursts in flight; a slow
# CLK_HZ keeps AGE_US short (10 clocks)
LITE_PARAMS = {name: p.rtl_parameters() for name, p in (
    ("ring", LiteParams(clk_hz=10_000_000)),
    ("ring_small", LiteParams(ring_log2=4, stride_log2=4, tx_slots=1, max_len=600, rx_cap_max=1024, max_burst=4,
                              rx_fifo_words=4, rx_drop=1, clk_hz=10_000_000)),
    ("direct", LiteParams(descriptor_ring=0, clk_hz=10_000_000)),
    ("direct_drop", LiteParams(descriptor_ring=0, rx_drop=1, max_burst=32, rx_fifo_words=32, clk_hz=10_000_000)),
    ("ring_o2", LiteParams(ring_log2=4, max_burst=4, rx_drop=1, outstanding=2, clk_hz=10_000_000)),
    ("ring_o4", LiteParams(outstanding=4, max_burst=8, clk_hz=10_000_000)),
    ("ring_st32", LiteParams(ring_log2=6, stride_log2=4, rx_drop=1, outstanding=4, st_bytes_log2=2,
                            clk_hz=10_000_000)),
    ("ring_st32_b32", LiteParams(ring_log2=6, stride_log2=4, max_burst=32, rx_fifo_words=64,
                                outstanding=4, st_bytes_log2=2, clk_hz=10_000_000)),
    ("ring_st32_prefetch", LiteParams(ring_log2=6, stride_log2=4, max_burst=32, rx_fifo_words=64,
                                     outstanding=4, st_bytes_log2=2, packet_prefetch=1, clk_hz=10_000_000)),
    ("direct_st32", LiteParams(descriptor_ring=0, rx_drop=1, st_bytes_log2=2, clk_hz=10_000_000)),
    ("direct_o4", LiteParams(descriptor_ring=0, rx_drop=1, max_burst=4, rx_fifo_words=4, outstanding=4,
                             clk_hz=10_000_000)),
    # TX_USER: CONTROL.TLAST_TUSER drives TX TUSER on TLAST (ABI 0.8)
    ("ring_small_txu", LiteParams(ring_log2=4, stride_log2=4, tx_slots=1, max_len=600, rx_cap_max=1024, max_burst=4,
                                  rx_fifo_words=4, rx_drop=1, tx_user=1, clk_hz=10_000_000)),
    ("ring_o4_txu", LiteParams(outstanding=4, max_burst=8, tx_user=1, clk_hz=10_000_000)),
    ("ring_st32_prefetch_txu", LiteParams(ring_log2=6, stride_log2=4, max_burst=32, rx_fifo_words=64,
                                         outstanding=4, st_bytes_log2=2, packet_prefetch=1, tx_user=1,
                                         clk_hz=10_000_000)),
    ("direct_txu", LiteParams(descriptor_ring=0, tx_user=1, clk_hz=10_000_000)),
    ("direct_st32_txu", LiteParams(descriptor_ring=0, rx_drop=1, st_bytes_log2=2, tx_user=1, clk_hz=10_000_000)),
    # ADDR_BITS above 32: each channel's ADDR_HI window (ABI 0.9)
    ("ring_small_a40", LiteParams(ring_log2=4, stride_log2=4, tx_slots=1, max_len=600, rx_cap_max=1024, max_burst=4,
                                  rx_fifo_words=4, rx_drop=1, addr_bits=40, clk_hz=10_000_000)),
    ("ring_o4_a64", LiteParams(outstanding=4, max_burst=8, addr_bits=64, clk_hz=10_000_000)),
    ("direct_a64", LiteParams(descriptor_ring=0, addr_bits=64, clk_hz=10_000_000)),
    ("direct_o4_a40", LiteParams(descriptor_ring=0, rx_drop=1, max_burst=4, rx_fifo_words=4, outstanding=4,
                                 addr_bits=40, clk_hz=10_000_000)))}


@pytest.mark.parametrize("variant", sorted(LITE_PARAMS))
def test_lite_core(variant):
    runner = get_runner("icarus")
    build_dir = ROOT / "build" / "sim" / f"lite_core_{variant}"
    srcs = ["lite_chan", "lite_tx", "lite_rx", "lite_mem", "lite_core"]
    runner.build(sources=[RTL / f"axidmaz_{s}.v" for s in srcs], includes=[GEN, RTL],
                 hdl_toplevel="axidmaz_lite_core", parameters=LITE_PARAMS[variant], build_dir=build_dir,
                 timescale=("1ns", "1ps"), always=True)
    run_test(runner, "axidmaz_lite_core", "cocotb_lite_core", build_dir)
