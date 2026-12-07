#!/usr/bin/env python3
# axidmaZero - Arty A7-100T VexRiscv shell with axidmaZero + emacZero
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Build the Arty A7-100T VexRiscv + axidmaZero + emacZero bitstream.

    python fpga/arty_a7_vex/build.py              # block design, synthesis, implementation, bitstream
    python fpga/arty_a7_vex/build.py --bd-only    # block design only (quick check)
    python fpga/arty_a7_vex/build.py --jumbo      # stage 2 internal loopback benchmark

The core is the model's STAGE1 build at 32-bit addresses and 100 MHz; its
parameters go to axidmaz_arty_params.vh in the output directory. Output
goes to vivado/arty_a7_vex/. Vivado comes from PATH; the emacZero and fcapz
submodules must be checked out.
"""

from __future__ import annotations

import argparse
import dataclasses
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "model"))
from axidmazero_model.build import STAGE1, STAGE2_JUMBO  # noqa: E402
from axidmazero_model.lite import LiteParams  # noqa: E402

OUT = ROOT / "vivado" / "arty_a7_vex"
OUT_LITE = ROOT / "vivado" / "arty_a7_vex_lite"
OUT_JUMBO = ROOT / "vivado" / "arty_a7_vex_jumbo"
GEN = ROOT / "build" / "gen"
TCL = Path(__file__).resolve().parent / "scripts" / "build_vex.tcl"
CLK_HZ = 100_000_000


def core_params(jumbo: bool = False) -> dict[str, int]:
    profile = STAGE2_JUMBO if jumbo else STAGE1
    return dataclasses.replace(profile, q_addr_bits=32, p_addr_bits=32, clk_hz=CLK_HZ).core_parameters()


def lite_params() -> dict[str, int]:
    # ring tier, 256-entry rings; RX drops a frame with no buffer posted
    # rather than stall the MAC
    return LiteParams(rx_drop=1, clk_hz=CLK_HZ).rtl_parameters()


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--jobs", type=int, default=min(8, max(1, (os.cpu_count() or 2) // 2)))
    ap.add_argument("--bd-only", action="store_true", help="stop after the block design")
    profile = ap.add_mutually_exclusive_group()
    profile.add_argument("--lite", action="store_true", help="the lite core (ring tier)")
    profile.add_argument("--jumbo", action="store_true", help="stage 2 jumbo core with internal AXI4-Stream loopback")
    args = ap.parse_args()

    vivado = shutil.which("vivado")
    if vivado is None:
        print("build: vivado not found in PATH", file=sys.stderr)
        return 1
    for sub, probe in (("emacZero", "rtl/eth_mac_sys.f"), ("fcapz", "rtl/fcapz_ejtagaxi_xilinx7.v")):
        if not (ROOT / sub / probe).exists():
            print(f"build: {sub} submodule missing; run git submodule update --init {sub}", file=sys.stderr)
            return 1
    py = sys.executable
    for script in ("gen_abi.py", "lint.py"):
        if subprocess.run([py, str(ROOT / "scripts" / script)], cwd=ROOT).returncode:
            return 1

    out = OUT_LITE if args.lite else OUT_JUMBO if args.jumbo else OUT
    out.mkdir(parents=True, exist_ok=True)
    if args.lite:
        p, vh = lite_params(), "axidmaz_arty_lite_params.vh"
    else:
        p, vh = core_params(args.jumbo), "axidmaz_arty_params.vh"
        assert p["MM_BYTES_LOG2"] == 3 and p["ST_BYTES_LOG2"] == 0, \
            "axidmaz_arty_eth assumes 64-bit memory, 8-bit streams"
    (out / vh).write_text(",\n".join(f"    .{k}({v})" for k, v in p.items()) + "\n", encoding="utf-8", newline="\n")
    log = out / "build.log"
    cmd = [vivado, "-mode", "batch", "-nojournal", "-nolog", "-notrace", "-source", str(TCL), "-tclargs",
           out.as_posix(), GEN.as_posix(), str(args.jobs), "0" if args.bd_only else "1", str(int(args.lite)),
           str(int(args.jumbo))]
    print("build:", " ".join(cmd), flush=True)
    with log.open("w", encoding="utf-8") as f:
        rc = subprocess.run(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT).returncode
    for line in log.read_text(encoding="utf-8", errors="replace").splitlines():
        if line.startswith(("AXDZ_RESULT", "AXDZ_ERROR")):
            print("build:", line)
    if rc:
        print(f"build: failed, see {log}", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
