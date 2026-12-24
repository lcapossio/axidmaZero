#!/usr/bin/env python3
# axidmaZero - Arty A7-100T hardware test build
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Generate, lint and build the Arty harness bitstream, and run the
out-of-context resource/Fmax runs of each RTL block per profile.

    python fpga/arty_a7/build.py                     # bitstream + OOC runs
    python fpga/arty_a7/build.py --only bit          # bitstream only
    python fpga/arty_a7/build.py --only bit-lite     # lite core test bitstream (--tier ring|direct,
                                                     # --clk-mhz 100|125|135; --vhdl: the VHDL core)
    python fpga/arty_a7/build.py --fcapz <dir>       # fcapz checkout (default: the fcapz submodule)
    python fpga/arty_a7/build.py --only ooc --top axidmaz_lite_core --sweep 5.0,5.5,6.0
                                                     # OOC at several periods, Fmax per period and best

The lite bitstream (fpga/arty_a7/rtl/axidmaz_arty_lite_top.v, emacZero on
the board's PHY, run by hw_test_lite.py) is built only when asked for.
Output goes to vivado/arty_a7/ (the lite one to vivado/arty_a7/lite_<tier>[_o<N>][_<MHz>][_vhdl]/). Vivado and Verilator come from PATH.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import os
import shutil
import subprocess
import sys
from dataclasses import replace
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "model"))
from axidmazero_model.build import (ABI04_OPTIONAL, PROFILES, STAGE1, STAGE2_DRE, STAGE2_JUMBO,  # noqa: E402
                                   STAGE2_NONHALT, STAGE2_ROUTED, STAGE2_SG_32, STAGE2_SG_32_COMPACT,
                                   STAGE2_SG_32_TUNED, STAGE2_SPILL, STAGE2_SPLIT, STAGE2_WINDOWS)
from axidmazero_model.lite import LiteParams  # noqa: E402

OUT = ROOT / "vivado" / "arty_a7"
# block top -> (the BuildParams method that maps a profile to its parameters,
# or a function of the profile, OOC clock period in ns: somewhat tighter
# than the block's Fmax); the queue block is run as a PKT_RX queue, the
# type with the most CONFIGURE checks, the descriptor check and the SQ
# fetch as PKT_TX, the type with gather; a mapping of None skips a
# profile that does not build the block
OOC_BLOCKS = {"axidmaz_mgmt_csr": ("csr_parameters", 2.0), "axidmaz_rd_mover": ("rd_mover_parameters", 4.0),
              "axidmaz_wr_mover": ("wr_mover_parameters", 4.0), "axidmaz_pkt_in": ("pkt_in_parameters", 4.0),
              "axidmaz_pkt_out": ("pkt_out_parameters", 4.0),
              "axidmaz_queue_csr": (lambda p: p.queue_csr_parameters("PKT_RX"), 4.0),
              "axidmaz_desc_check": (lambda p: p.desc_check_parameters("PKT_TX"), 4.0),
              "axidmaz_sq_fetch": (lambda p: p.sq_fetch_parameters("PKT_TX"), 4.0),
              "axidmaz_cq_pub": (lambda p: p.cq_pub_parameters(), 4.0),
              "axidmaz_counters": (lambda p: p.counters_parameters() if p.counter_bits else None, 4.0),
              "axidmaz_cmd_arb": (lambda p: p.cmd_arb_parameters(), 4.0),
              "axidmaz_tx_buf": ("tx_buf_parameters", 4.0),
              "axidmaz_tx_sched": (lambda p: p.tx_sched_parameters(), 4.0),
              "axidmaz_core": ("core_parameters", 8.0),
              "axidmaz_lite_core": ("rtl_parameters", 8.0)}
# the whole core: the stage-1 build and the minimal profile (the core does
# not build the other profiles' optional features); its runs time the
# paths between the blocks, which the per-block runs give a full cycle at
# their ports
# "minimal_all": minimal with the facilities ABI 0.5 made optional (the
# ABI 0.4 minimal core); the lite core: its default ring and direct builds,
# the ring tier with the one-burst RX FIFO, and with 2 and 4 AXI bursts in
# flight; both tiers with the TX TUSER output (TX_USER)
OOC_PROFILES = {"axidmaz_core": {"stage1": STAGE1, "minimal": PROFILES["minimal"],
                                 "stage2_nonhalt": STAGE2_NONHALT, "stage2_jumbo": STAGE2_JUMBO,
                                 "stage2_windows": STAGE2_WINDOWS, "stage2_split": STAGE2_SPLIT,
                                 "stage2_routed": STAGE2_ROUTED,
                                 "stage2_dre": STAGE2_DRE,
                                 "stage2_spill": STAGE2_SPILL,
                                 "stage2_sg_32": STAGE2_SG_32,
                                 "stage2_sg_32_compact": STAGE2_SG_32_COMPACT,
                                 "stage2_sg_32_tuned": STAGE2_SG_32_TUNED,
                                 "stage2_512": replace(STAGE1, mm_bytes_log2=6),
                                 "minimal_all": replace(PROFILES["minimal"], caps=ABI04_OPTIONAL)},
                "axidmaz_lite_core": {"lite_ring": LiteParams(), "lite_direct": LiteParams(descriptor_ring=0),
                                      "lite_ring_fifo16": LiteParams(rx_fifo_words=16),
                                      "lite_ring_o2": LiteParams(outstanding=2),
                                      "lite_ring_o4": LiteParams(outstanding=4),
                                      "lite_ring32_o4": LiteParams(ring_log2=5, outstanding=4),
                                      "lite_ring_txu": LiteParams(tx_user=1),
                                      "lite_direct_txu": LiteParams(descriptor_ring=0, tx_user=1),
                                      "lite_ring_a40": LiteParams(addr_bits=40),
                                      "lite_ring_a64": LiteParams(addr_bits=64),
                                      "lite_direct_a40": LiteParams(descriptor_ring=0, addr_bits=40),
                                      "lite_direct_a64": LiteParams(descriptor_ring=0, addr_bits=64)}}
GEN = ROOT / "build" / "gen"
SCRIPTS = Path(__file__).resolve().parent / "scripts"


def lite_subdir(tier: str, mhz: int, outstanding: int = 1, vhdl: bool = False) -> str:
    """Output folder of a lite bitstream (hw_test_lite.py uses the same)."""
    return (f"lite_{tier}" + ("" if outstanding == 1 else f"_o{outstanding}")
            + ("" if mhz == 100 else f"_{mhz}") + ("_vhdl" if vhdl else ""))


def run(cmd: list[str], log: Path | None = None) -> int:
    print("build:", " ".join(str(c) for c in cmd), flush=True)
    if log is None:
        return subprocess.run(cmd, cwd=ROOT).returncode
    log.parent.mkdir(parents=True, exist_ok=True)
    with log.open("w", encoding="utf-8") as f:
        return subprocess.run(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT).returncode


def results(log: Path, tag: str) -> list[str]:
    text = log.read_text(encoding="utf-8", errors="replace")
    return [line.strip() for line in text.splitlines() if line.startswith(tag)]


def utilization(rpt: Path) -> dict[str, str]:
    """LUT (logic), LUTRAM, FF and BRAM tiles from a report_utilization file."""
    rows = {"lut": "LUT as Logic", "lutram": "LUT as Memory", "ff": "Slice Registers", "bram": "Block RAM Tile"}
    out = dict.fromkeys(rows, "?")
    for line in rpt.read_text(encoding="utf-8", errors="replace").splitlines():
        cells = [c.strip() for c in line.split("|")]
        for key, name in rows.items():
            if len(cells) > 2 and cells[1] == name and out[key] == "?":
                out[key] = cells[2]
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--fcapz", type=Path, default=ROOT / "fcapz", help="fcapz (fpgacapZero) checkout")
    ap.add_argument("--jobs", type=int, default=max(1, (os.cpu_count() or 2) // 2))
    ap.add_argument("--only", choices=("bit", "ooc", "bit-lite"), help="run one Vivado step")
    ap.add_argument("--tier", choices=("ring", "direct"), default="ring", help="lite bitstream tier")
    ap.add_argument("--clk-mhz", type=int, choices=(100, 125, 135), default=100, help="lite bitstream system clock")
    ap.add_argument("--outstanding", type=int, choices=(1, 2, 4), default=1, help="lite bitstream AXI bursts in flight")
    ap.add_argument("--vhdl", action="store_true", help="lite bitstream: build the VHDL translation of the lite core (rtl/vhdl/)")
    ap.add_argument("--period", type=float, help="OOC clock period in ns for every block (default: per block)")
    ap.add_argument("--phys-opt", action="store_true", help="use aggressive physical optimization and Explore routing in OOC runs")
    ap.add_argument("--top", choices=sorted(OOC_BLOCKS), action="append", help="OOC runs of this block only")
    ap.add_argument("--profile", action="append", help="OOC runs of this profile only")
    ap.add_argument("--sweep", help="OOC: comma-separated periods in ns; every run at each, two Vivado at a time. "
                                    "Fmax = 1000 / (period - WNS) per period; the spread shows how much the "
                                    "result depends on the constraint")
    args = ap.parse_args()
    if args.vhdl and args.only != "bit-lite":
        ap.error("--vhdl applies only to --only bit-lite")

    vivado = shutil.which("vivado")
    if vivado is None:
        print("build: vivado not found in PATH", file=sys.stderr)
        return 1
    fcapz = args.fcapz.resolve()
    if args.only in (None, "bit", "bit-lite") and not (fcapz / "rtl" / "fcapz_ejtagaxi_xilinx7.v").exists():
        print(f"build: no fcapz checkout at {fcapz}; run git submodule update --init fcapz", file=sys.stderr)
        return 1

    py = sys.executable
    if run([py, str(ROOT / "scripts" / "gen_abi.py")]) or run([py, str(ROOT / "scripts" / "lint.py")]):
        return 1

    base = [vivado, "-mode", "batch", "-nojournal", "-nolog", "-notrace"]   # stdout is the log
    if args.only == "bit-lite":
        if not (ROOT / "emacZero" / "rtl" / "eth_mac_sys.f").exists():
            print("build: emacZero submodule missing; run git submodule update --init emacZero", file=sys.stderr)
            return 1
        out = OUT / lite_subdir(args.tier, args.clk_mhz, args.outstanding, args.vhdl)
        log = out / "build.log"
        rc = run(base + ["-source", str(SCRIPTS / "build_arty_lite.tcl"), "-tclargs", fcapz.as_posix(),
                         GEN.as_posix(), out.as_posix(), str(args.jobs), "1" if args.tier == "ring" else "0",
                         str(args.clk_mhz), str(args.outstanding), "vhdl" if args.vhdl else "verilog"], log)
        for line in results(log, "AXDZ_RESULT"):
            print("build:", line)
        if rc:
            print(f"build: lite bitstream build failed, see {log}", file=sys.stderr)
            return 1
        u = utilization(out / "utilization_route.rpt")
        print(f"build: lite {args.tier} OUTSTANDING {args.outstanding}{' VHDL' if args.vhdl else ''} harness at {args.clk_mhz} MHz  LUT {u['lut']}  LUTRAM {u['lutram']}  FF {u['ff']}  BRAM {u['bram']}")
        return 0

    if args.only in (None, "bit"):
        log = OUT / "build.log"
        rc = run(base + ["-source", str(SCRIPTS / "build_arty.tcl"), "-tclargs",
                         fcapz.as_posix(), GEN.as_posix(), OUT.as_posix(), str(args.jobs)], log)
        for line in results(log, "AXDZ_RESULT"):
            print("build:", line)
        if rc:
            print(f"build: bitstream build failed, see {log}", file=sys.stderr)
            return 1

    if args.only in (None, "ooc"):
        periods = [float(p) for p in args.sweep.split(",")] if args.sweep else [None]
        body = []
        for top, (method, period) in OOC_BLOCKS.items():
            if args.top and top not in args.top:
                continue
            profiles = OOC_PROFILES.get(top, PROFILES)
            for name in sorted(profiles):
                if args.profile and name not in args.profile:
                    continue
                prof = profiles[name]
                mapping = method(prof) if callable(method) else getattr(prof, method)()
                if mapping is None:
                    continue
                gens = " ".join(f"{k}={v}" for k, v in mapping.items())
                for sp in periods:
                    tag = name if sp is None else f"{name}_p{sp:.2f}".replace(".", "p")
                    body.append(f"    {{{top} {tag} {sp or args.period or period} {{{gens}}}}}")
        if not body:
            print("build: no OOC run matches --top/--profile", file=sys.stderr)
            return 1
        # a sweep runs as two Vivado processes, each with half the jobs
        nproc = 2 if args.sweep and len(body) > 1 else 1
        jobs = max(1, args.jobs // nproc)

        def vivado_ooc(i: int) -> tuple[int, Path]:
            suffix = "" if nproc == 1 else f"_{i}"
            runs = OUT / f"ooc_runs{suffix}.tcl"
            runs.parent.mkdir(parents=True, exist_ok=True)
            runs.write_text("set RUNS {\n" + "\n".join(body[i::nproc]) + "\n}\n", encoding="utf-8", newline="\n")
            log = OUT / f"ooc{suffix}.log"
            return run(base + ["-source", str(SCRIPTS / "ooc.tcl"), "-tclargs",
                               runs.as_posix(), GEN.as_posix(), (OUT / "ooc").as_posix(), str(jobs),
                               "1" if args.phys_opt else "0"], log), log

        with concurrent.futures.ThreadPoolExecutor(nproc) as ex:
            done = list(ex.map(vivado_ooc, range(nproc)))
        best: dict[tuple[str, str], list[float]] = {}
        for _, log in done:
            for line in results(log, "AXDZ_OOC"):
                m = dict(kv.split("=", 1) for kv in line.split()[1:])
                m |= utilization(Path(m["util"]))
                fmax = 1000.0 / (float(m["period"]) - float(m["wns"]))
                print(f"build: OOC {m['top']:<18} {m['profile']:<18} LUT {m['lut']:>5}  LUTRAM {m['lutram']:>4}  "
                      f"FF {m['ff']:>5}  BRAM {m['bram']:>4}  period {float(m['period']):4.2f}  "
                      f"WNS {float(m['wns']):6.3f}  Fmax {fmax:6.1f} MHz")
                prof = m["profile"].rsplit("_p", 1)[0] if args.sweep else m["profile"]
                best.setdefault((m["top"], prof), []).append(fmax)
        if args.sweep:
            for (top, prof), f in sorted(best.items()):
                print(f"build: OOC sweep {top:<18} {prof:<18} best {max(f):6.1f} MHz  "
                      f"spread {max(f) - min(f):4.1f} MHz over {len(f)} periods")
        for rc, log in done:
            if rc:
                print(f"build: OOC runs failed, see {log}", file=sys.stderr)
                return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
