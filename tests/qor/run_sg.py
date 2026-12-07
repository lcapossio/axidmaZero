#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
"""Run the common scatter-gather throughput and correctness benchmark in XSim."""

import argparse
from dataclasses import replace
import os
from pathlib import Path
import shutil
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "model"))
from axidmazero_model.build import STAGE2_SG_32, STAGE2_SG_32_COMPACT, STAGE2_SG_32_TUNED  # noqa: E402
from axidmazero_model.lite import LiteParams  # noqa: E402

PROFILES = {
    "stage2_sg_32": STAGE2_SG_32,
    "stage2_sg_32_compact": STAGE2_SG_32_COMPACT,
    "stage2_sg_32_tuned": STAGE2_SG_32_TUNED,
}


def run(command, cwd, log):
    with log.open("w", encoding="utf-8") as output:
        result = subprocess.run(command, cwd=cwd, stdout=output, stderr=subprocess.STDOUT)
    if result.returncode:
        raise SystemExit(f"{command[0]} failed, see {log}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("target", choices=("amd", "mcdma", "lite", *PROFILES))
    parser.add_argument("--segments", type=int, choices=(1, 4), help="defaults to 1 for Lite, 4 for other cores")
    parser.add_argument("--latency", type=int, choices=(0, 32, 64))
    parser.add_argument("--bytes", type=int, choices=(60, 1514))
    parser.add_argument("--mode", type=int, choices=(0, 1, 2), help="0 = TX, 1 = RX, 2 = both")
    parser.add_argument("--rd-outstanding", type=int, choices=(1, 2, 4))
    parser.add_argument("--wr-outstanding", type=int, choices=(1, 2, 4))
    parser.add_argument("--tx-buf-packets", type=int, choices=(1, 2))
    args = parser.parse_args()
    overrides = args.rd_outstanding or args.wr_outstanding or args.tx_buf_packets
    if args.target not in PROFILES and overrides:
        parser.error("these parameter overrides apply to axidmaZero profiles")
    if args.target == "lite" and args.segments == 4:
        parser.error("Lite supports one buffer per packet")
    vivado = shutil.which("vivado")
    xsim = shutil.which("xsim")
    if not vivado or not xsim:
        raise SystemExit("Vivado and XSim must be on PATH")

    profile = PROFILES.get(args.target)
    tag = args.target
    if overrides:
        profile = replace(profile, rd_outstanding=args.rd_outstanding or profile.rd_outstanding,
                          wr_outstanding=args.wr_outstanding or profile.wr_outstanding,
                          tx_buf_packets=args.tx_buf_packets or profile.tx_buf_packets)
        tag += f"_r{profile.rd_outstanding}w{profile.wr_outstanding}tx{profile.tx_buf_packets}"
    filters = (("LAT", args.latency), ("BYTES", args.bytes), ("MODE", args.mode))
    for key, value in filters:
        if value is not None:
            tag += f"_{key.lower()}{value}"
    if args.segments is not None:
        tag += f"_seg{args.segments}"
    out = ROOT / "build" / "sg_qor" / f"sim_{tag}"
    out.mkdir(parents=True, exist_ok=True)
    if args.target == "lite" or profile is not None:
        params = (LiteParams(ring_log2=5, outstanding=4).rtl_parameters()
                  if args.target == "lite" else profile.core_parameters())
        (out / "sg_params.vh").write_text(",\n".join(f"        .{k}({v})" for k, v in params.items()) + "\n",
                                           encoding="ascii")
    run([sys.executable, str(ROOT / "scripts" / "gen_abi.py")], ROOT, out / "gen.log")
    run([vivado, "-mode", "batch", "-nojournal", "-nolog", "-notrace", "-source", "tests/qor/sg_sim.tcl",
         "-tclargs", out.as_posix(), args.target, out.as_posix()], ROOT, out / "setup.log")
    sim = out / "sg_sim.sim" / "sim_1" / "behav" / "xsim"
    ext = ".bat" if os.name == "nt" else ".sh"
    for step in ("compile", "elaborate"):
        run([str(sim / (step + ext))], sim, out / (step + ".log"))
    command = [xsim, "sg_bench_behav", "-runall"]
    if args.segments is not None or args.target == "lite":
        command.extend(["-testplusarg", f"SEGMENTS_{args.segments or 1}"])
    for key, value in filters:
        if value is not None:
            command.extend(["-testplusarg", f"{key}_{value}"])
    log = out / "run.log"
    run(command, sim, log)
    lines = log.read_text(encoding="utf-8", errors="replace").splitlines()
    errors = ("Fatal:", "Error:", "ERROR:")
    results = [line for line in lines if line.startswith("SG_RESULT ")]
    expected = ((3 if args.latency is None else 1)
                * (2 if args.bytes is None else 1)
                * (3 if args.mode is None else 1))
    for line in lines:
        if line.startswith(("SG_RESULT ", *errors)):
            print(line)
    if "SG_PASS" not in lines or len(results) != expected or any(line.startswith(errors) for line in lines):
        raise SystemExit(f"benchmark did not pass, see {log}")
    print(f"SG_PASS {tag}")


if __name__ == "__main__":
    main()
