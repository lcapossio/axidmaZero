#!/usr/bin/env python3
# axidmaZero - RTL lint (Verilator --lint-only -Wall)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Lint every module in rtl/, and the vendor-neutral board harness cores,
with Verilator. Warnings are errors.

Needs the generated ABI header: run python scripts/gen_abi.py first.
"""

import subprocess
import sys

from toolenv import ROOT, find, tool_env

RTL = ROOT / "rtl"
GEN = ROOT / "build" / "gen"
HEADERS = ("axidmazero_abi.vh", "axidmazero_mover.vh", "axidmazero_profiles.vh")
# board harness cores (the board tops instantiate vendor primitives and are
# checked by the vendor flow)
HARNESS = [ROOT / "fpga" / "arty_a7" / "rtl" / "axidmaz_arty_core.v",
           ROOT / "fpga" / "arty_a7" / "rtl" / "axidmaz_arty_lite_core.v",
           ROOT / "fpga" / "zcu106" / "rtl" / "axidmaz_lite_bd.v"]
# extra parameter sets linted beyond each module's defaults
VARIANTS = [("axidmaz_lite_core", ["-GADDR_BITS=40"]),
            ("axidmaz_lite_core", ["-GADDR_BITS=64", "-GDESCRIPTOR_RING=0"]),
            ("axidmaz_lite_core", ["-GADDR_BITS=64", "-GOUTSTANDING=2", "-GST_BYTES_LOG2=2"])]
# emacZero (the submodule) is linted by its own project: its modules are
# libraries here and their warnings are not ours
EMAC = ROOT / "emacZero"
EMAC_VLT = '`verilator_config\nlint_off -file "*emacZero*"\n'

# Both generated headers, included in two modules of one compilation unit:
# catches an include guard (the second module would lose the constants) and
# name clashes between the headers.
HDR_CHECK = """\
/* verilator lint_off DECLFILENAME */
module hdr_check_a (output wire [31:0] o);
`include "axidmazero_abi.vh"
`include "axidmazero_mover.vh"
    assign o = AXDZ_ID ^ AXDZ_MV_CMD_WIDTH;
endmodule
/* verilator lint_on DECLFILENAME */

module hdr_check (output wire [31:0] o);
`include "axidmazero_abi.vh"
`include "axidmazero_mover.vh"
    wire [31:0] a;
    hdr_check_a u_a (.o(a));
    assign o = a ^ AXDZ_VERSION_WORD ^ AXDZ_MV_RESULT_WIDTH;
endmodule
"""


def main() -> int:
    verilator = find("verilator")
    if verilator is None:
        print("lint: verilator not found in PATH", file=sys.stderr)
        return 1
    for h in HEADERS:
        if not (GEN / h).exists():
            print(f"lint: build/gen/{h} missing; run python scripts/gen_abi.py", file=sys.stderr)
            return 1
    hdr = ROOT / "build" / "lint" / "hdr_check.v"
    hdr.parent.mkdir(parents=True, exist_ok=True)
    hdr.write_text(HDR_CHECK, encoding="utf-8", newline="\n")
    rtl = sorted(RTL.rglob("*.v")) + sorted(RTL.rglob("*.sv"))
    flist = EMAC / "rtl" / "eth_mac_sys.f"
    if not flist.exists():
        print("lint: emacZero submodule missing (git submodule update --init emacZero)", file=sys.stderr)
        return 1
    emac = [EMAC / ln.strip() for ln in flist.read_text().splitlines() if ln.strip() and not ln.startswith("#")]
    vlt = ROOT / "build" / "lint" / "emaczero.vlt"
    vlt.write_text(EMAC_VLT, encoding="utf-8", newline="\n")
    env = tool_env()
    failed = []
    runs = [(src, []) for src in [hdr] + rtl + HARNESS]
    runs += [(RTL / f"{top}.v", params) for top, params in VARIANTS]
    for src, params in runs:
        # the other modules as libraries: only the ones a top instantiates are elaborated
        lib = [a for f in rtl if f != src for a in ("-v", str(f))] if src != hdr else []
        if src == HARNESS[1]:
            lib += [str(vlt), f"-I{EMAC / 'rtl'}", *[a for f in emac for a in ("-v", str(f))]]
        cmd = [verilator, "--lint-only", "-Wall", f"-I{GEN}", f"-I{RTL}", "--top-module", src.stem, *params,
               str(src), *lib]
        res = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True)
        rel = src.relative_to(ROOT).as_posix() + (f" {' '.join(params)}" if params else "")
        if res.returncode:
            failed.append(rel)
            print(f"lint: FAIL {rel}\n{res.stdout}{res.stderr}")
        else:
            print(f"lint: ok   {rel}")
    if failed:
        print(f"lint: {len(failed)} file(s) failed", file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
