#!/usr/bin/env python3
# axidmaZero - DE25-Nano (Agilex 5) lite core hardware test build
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Build the lite core test bitstream for the DE25-Nano with Quartus Pro.

    python fpga/de25_nano/build.py                       # ring tier, OUTSTANDING 1
    python fpga/de25_nano/build.py --tier direct
    python fpga/de25_nano/build.py --outstanding 4
    python fpga/de25_nano/build.py --fcapz <dir>         # fcapz checkout (default: the fcapz submodule)
    python fpga/de25_nano/build.py --ooc --sweep 2.5,3.0,3.5
                                                         # the lite core alone, out of context on Agilex 5:
                                                         # the profiles of fpga/arty_a7/build.py's OOC runs

Output goes to quartus/de25_nano/lite_<tier>[_o<N>]/ (axidmaz_de25_lite.sof), the
out-of-context runs to quartus/de25_nano/ooc/<profile>_p<period>/.
quartus_sh comes from PATH, else from $QUARTUS_ROOTDIR. Program and test
with python fpga/arty_a7/hw_test_lite.py --board de25.
"""

from __future__ import annotations

import argparse
import concurrent.futures
import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
GEN = ROOT / "build" / "gen"
sys.path.insert(0, str(ROOT / "model"))
from axidmazero_model.lite import LiteParams  # noqa: E402

# the lite core profiles of fpga/arty_a7/build.py's out-of-context runs
OOC_PROFILES = {"lite_ring": LiteParams(), "lite_direct": LiteParams(descriptor_ring=0),
                "lite_ring_fifo16": LiteParams(rx_fifo_words=16),
                "lite_ring_o2": LiteParams(outstanding=2), "lite_ring_o4": LiteParams(outstanding=4)}


def quartus_tool(name: str) -> str | None:
    found = shutil.which(name)
    if found:
        return found
    qroot = os.environ.get("QUARTUS_ROOTDIR")
    if qroot:
        for sub in ("bin64", "bin"):
            for ext in ("", ".exe"):
                p = Path(qroot) / sub / (name + ext)
                if p.exists():
                    return str(p)
    return None


def slack(outdir: Path) -> dict[str, float]:
    """Worst setup and hold slack from the timing analyser's summary."""
    res: dict[str, float] = {}
    for f in outdir.glob("*.sta.summary"):
        kind = None
        for line in f.read_text(errors="replace").splitlines():
            m = re.match(r"Type\s*:\s*(.*)", line)
            if m:
                t = m.group(1)
                kind = "setup" if "Setup" in t else "hold" if "Hold" in t else None
            m = re.match(r"Slack\s*:\s*(-?[\d.]+)", line)
            if m and kind:
                v = float(m.group(1))
                res[kind] = min(res.get(kind, v), v)
    return res


def ooc_util(outdir: Path, top: str) -> dict[str, str]:
    """The top row of the fitter's utilization by entity: ALMs, ALUTs, registers, M20Ks."""
    rpt = outdir / f"{top}.fit.place.rpt"
    if not rpt.exists():
        return {}
    lines = rpt.read_text(errors="replace").splitlines()
    for i, line in enumerate(lines):
        if line.startswith("; Fitter Resource Utilization by Entity"):
            hdr = [c.strip() for c in lines[i + 2].split(";")]
            row = [c.strip() for c in lines[i + 4].split(";")]
            col = {h: row[k] for k, h in enumerate(hdr) if k < len(row)}
            pick = lambda key: next((v.split()[0] for h, v in col.items() if h.startswith(key)), "?")
            return {"alm": pick("ALMs needed"), "alut": pick("Combinational ALUTs"),
                    "ff": pick("Dedicated Logic Registers"), "m20k": pick("M20Ks")}
    return {}


def run_ooc(qsh: str, periods: list[float], profiles: list[str], workers: int) -> int:
    top = "axidmaz_lite_core"
    jobs = [(name, per) for name in profiles for per in periods]

    def one(job: tuple[str, float]):
        name, per = job
        outdir = ROOT / "quartus" / "de25_nano" / "ooc" / f"{name}_p{per:.2f}".replace(".", "p", 1)
        shutil.rmtree(outdir, ignore_errors=True)   # a directory still held open keeps its shell
        outdir.mkdir(parents=True, exist_ok=True)
        gens = [f"{k}={v}" for k, v in OOC_PROFILES[name].rtl_parameters().items()]
        with open(outdir / "build.log", "w") as f:
            rc = subprocess.run([qsh, "-t", str(HERE / "scripts" / "ooc_de25.tcl"), GEN.as_posix(),
                                 outdir.as_posix(), top, str(per), *gens], cwd=ROOT, stdout=f,
                                stderr=subprocess.STDOUT).returncode
        return name, per, rc, slack(outdir), ooc_util(outdir, top)

    best: dict[str, list[float]] = {}
    bad = 0
    with concurrent.futures.ThreadPoolExecutor(workers) as ex:
        for name, per, rc, s, u in ex.map(one, jobs):
            if rc or "setup" not in s:
                print(f"build: OOC {name} period {per:.2f} failed (rc {rc})", flush=True)
                bad += 1
                continue
            fmax = 1000.0 / (per - s["setup"])
            best.setdefault(name, []).append(fmax)
            print(f"build: OOC {top} {name:<17} ALM {u.get('alm')}  ALUT {u.get('alut')}  FF {u.get('ff')}  "
                  f"M20K {u.get('m20k')}  period {per:.2f}  WNS {s['setup']:6.3f}  Fmax {fmax:6.1f} MHz", flush=True)
    for name, f in best.items():
        print(f"build: OOC sweep {top} {name:<17} best {max(f):6.1f} MHz  spread {max(f) - min(f):4.1f} MHz "
              f"over {len(f)} periods")
    return 1 if bad else 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--tier", choices=("ring", "direct"), default="ring")
    ap.add_argument("--outstanding", type=int, choices=(1, 2, 4), default=1)
    ap.add_argument("--fcapz", type=Path, default=ROOT / "fcapz", help="fcapz (fpgacapZero) checkout")
    ap.add_argument("--ooc", action="store_true", help="out-of-context runs of the lite core instead")
    ap.add_argument("--sweep", default="3.0", help="--ooc: comma-separated clock periods in ns")
    ap.add_argument("--profile", action="append", choices=sorted(OOC_PROFILES), help="--ooc: this profile only")
    ap.add_argument("--workers", type=int, default=2, help="--ooc: Quartus runs at a time")
    args = ap.parse_args()

    fcapz = args.fcapz.resolve()
    if not (fcapz / "rtl" / "fcapz_ejtagaxi_intel.v").exists():
        print(f"build: no fcapz RTL under {fcapz}; run git submodule update --init fcapz", file=sys.stderr)
        return 1
    qsh = quartus_tool("quartus_sh")
    if qsh is None:
        print("build: quartus_sh not found (PATH or QUARTUS_ROOTDIR)", file=sys.stderr)
        return 1
    if subprocess.run([sys.executable, str(ROOT / "scripts" / "gen_abi.py")], cwd=ROOT).returncode:
        return 1
    if args.ooc:
        return run_ooc(qsh, [float(p) for p in args.sweep.split(",")], args.profile or sorted(OOC_PROFILES),
                       args.workers)

    sub = f"lite_{args.tier}" + ("" if args.outstanding == 1 else f"_o{args.outstanding}")
    outdir = ROOT / "quartus" / "de25_nano" / sub
    outdir.mkdir(parents=True, exist_ok=True)
    log = outdir / "build.log"
    cmd = [qsh, "-t", str(HERE / "scripts" / "build_de25_lite.tcl"), fcapz.as_posix(), GEN.as_posix(),
           outdir.as_posix(), "1" if args.tier == "ring" else "0", str(args.outstanding)]
    print("build:", " ".join(cmd), flush=True)
    with open(log, "w") as f:
        rc = subprocess.run(cmd, cwd=ROOT, stdout=f, stderr=subprocess.STDOUT).returncode
    s = slack(outdir)
    sof = outdir / "axidmaz_de25_lite.sof"
    print(f"build: DE25-Nano lite {args.tier} OUTSTANDING {args.outstanding} at 50 MHz  "
          f"setup slack {s.get('setup', float('nan')):.3f} ns  hold slack {s.get('hold', float('nan')):.3f} ns")
    if rc or not sof.exists():
        print(f"build: Quartus failed (rc {rc}), see {log}", file=sys.stderr)
        return 1
    if s.get("setup", 0.0) < 0 or s.get("hold", 0.0) < 0:
        print("build: timing failed", file=sys.stderr)
        return 1
    print(f"build: {sof}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
