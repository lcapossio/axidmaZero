#!/usr/bin/env python3
# axidmaZero - C driver co-simulation build and run
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Build and run the C driver co-simulation (tests/cosim).

Verilates axidmaz_core with the stage-1 build parameters (40-bit
addresses, so DMA memory sits above 4 GiB), compiles the Verilated model,
the Verilator runtime and the harness with the C++ compiler and the
bare-metal driver with the C compiler, links and runs them. Verilator's
generated makefile is not used (it needs make, python3 and a POSIX shell
on Windows), so the build is the same on every host.

The standalone full-core variants include "core" and "core_512" (64- and
512-bit memory buses), "core_jumbo" (9018-byte frames, four AXI bursts
in flight per direction), "core_dre" (unaligned TX and RX payloads),
and "core_spill" (unaligned payloads with multi-buffer RX).
The MAC variant is "emac"
(tests/cosim/cosim_emac_top.v: the streams go through emacZero's MAC, from
the emacZero submodule, in MII loopback). Three more run the lite core
(axidmaz_lite_core, docs/abi_lite.md) with the lite driver and
tests/cosim/cosim_lite.cpp: "lite" (ring tier), "lite_direct" (direct
tier, with RX_DROP) and "lite_emac" (ring tier behind emacZero's MAC,
tests/cosim/cosim_lite_emac_top.v), and two build ADDR_BITS above 32 with
DMA memory above 4 GiB, in the channels' ADDR_HI window: "lite_a40" (ring
tier, 40 bits) and "lite_direct_a64" (direct tier, 64 bits). Three more run
the Arty lite hardware
test (fpga/arty_a7/host/hwtest_lite.c) against the Verilated harness core
(fpga/arty_a7/rtl/axidmaz_arty_lite_core.v) before any bitstream:
"lite_arty" (ring tier), "lite_arty_o4" (ring, four bursts in flight, the
latency test's overlap checks) and "lite_arty_direct" (direct tier);
"lite_arty_o2" (two in flight) runs on request.

    python scripts/run_cosim.py               # every variant, seed 1
    python scripts/run_cosim.py --seed 7 --variant emac

Lockstep check of a lite RTL change (lite, lite_direct, lite_oN): --gold
<git ref> runs that revision of the lite core beside the working tree's,
on the same inputs (tests/cosim/cosim_lite_lockstep.v), and stops at the
first clock their outputs differ; --scramble adds random gaps between the
CSR channels' handshakes (cycle counts then change); --x-unique starts
every register without a reset from random values (Verilator
--x-initial unique, seeded by --seed), so a register that lost its reset
but is read before being written shows up as a mismatch.

    python scripts/run_cosim.py --variant lite --gold main --scramble --x-unique --seed 3
"""

from __future__ import annotations

import argparse
import dataclasses
import os
import re
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

from toolenv import ROOT, find, tool_env

sys.path.insert(0, str(ROOT / "model"))
from axidmazero_model.build import PROFILES, STAGE1, STAGE2_DRE, STAGE2_JUMBO, STAGE2_SPILL, BuildParams  # noqa: E402
from axidmazero_model.lite import LiteParams  # noqa: E402

RTL = ROOT / "rtl"
EMAC = ROOT / "emacZero"
GEN = ROOT / "build" / "gen"
COSIM = ROOT / "tests" / "cosim"
SW = ROOT / "sw" / "baremetal"
OUT = ROOT / "build" / "cosim"
CLK_HZ = 100_000_000
SOURCES = ["fifo", "queue_csr", "desc_check", "sq_fetch", "tx_sched", "tx_buf", "pkt_out", "pkt_in", "rx_port",
           "rx_sched", "cq_pub", "txq", "rxq", "cmd_arb", "rd_mover", "wr_mover", "watchdog", "counters",
           "mgmt_csr", "q_mover", "sq_serial", "sq_store", "core"]
LITE_SOURCES = ["lite_chan", "lite_tx", "lite_rx", "lite_mem", "lite_core"]
CORE_VARIANTS = {"core": STAGE1, "core_512": dataclasses.replace(STAGE1, mm_bytes_log2=6),
                 "core_jumbo": STAGE2_JUMBO, "core_dre": STAGE2_DRE, "core_spill": STAGE2_SPILL}
VARIANTS = [*CORE_VARIANTS, "emac", "lite", "lite_o4", "lite_direct", "lite_a40", "lite_direct_a64", "lite_emac",
            "lite_arty", "lite_arty_o4", "lite_arty_direct"]
# the minimal build (32-bit bus and addresses, CAPS0 0): throughput only, not in the regression;
# lite_o2: the ring tier with two bursts in flight (lite_o4, four, is in the regression); lite_arty_o2: the Arty harness with two
EXTRA = ["core_minimal", "lite_o2", "lite_arty_o2"]
ARTY = ROOT / "fpga" / "arty_a7"
JOBS = int(os.environ.get("COSIM_JOBS", "8"))   # compile jobs
PLATFORM = '-DAXDZ_PLATFORM_HEADER="cosim_platform.h"'


def params(profile: BuildParams = STAGE1) -> dict[str, int]:
    return dataclasses.replace(profile, q_addr_bits=40, p_addr_bits=40, clk_hz=CLK_HZ).core_parameters()


# lite_aN: ADDR_BITS N, with DMA memory in a window above 4 GiB (bits N-1:32)
LITE_WIDE = {"lite_a40": (40, 0xA5_8000_0000), "lite_direct_a64": (64, 0xFEDC_BA98_8000_0000)}


def lite_params(variant: str) -> dict[str, int]:
    """A 32-entry ring wraps often; the direct builds carry the RX drop facility;
    lite_oN has N AXI bursts in flight."""
    addr_bits = LITE_WIDE.get(variant, (32, 0))[0]
    if variant.startswith("lite_direct"):
        return LiteParams(descriptor_ring=0, rx_drop=1, clk_hz=CLK_HZ, addr_bits=addr_bits).rtl_parameters()
    return LiteParams(ring_log2=5, clk_hz=CLK_HZ, outstanding=lite_outstanding(variant),
                      addr_bits=addr_bits).rtl_parameters()


def lite_outstanding(variant: str) -> int:
    """lite_oN and lite_arty_oN: N bursts in flight."""
    tail = variant.rsplit("_", 1)[-1]
    return int(tail[1:]) if variant.startswith("lite") and tail[:1] == "o" and tail[1:].isdigit() else 1


def run(cmd: list[str], env) -> None:
    res = subprocess.run(cmd, cwd=ROOT, env=env, capture_output=True, text=True)
    if res.returncode:
        sys.stderr.write(res.stdout + res.stderr)
        raise SystemExit(f"failed: {' '.join(cmd[:3])} ...")


def emac_sources() -> list[Path]:
    flist = EMAC / "rtl" / "eth_mac_sys.f"
    if not flist.exists():
        raise SystemExit("cosim: emacZero submodule missing (git submodule update --init emacZero)")
    lines = [ln.strip() for ln in flist.read_text().splitlines()]
    return [EMAC / ln for ln in lines if ln and not ln.startswith("#")]


def gold_sources(ref: str, obj: Path, env) -> list[str]:
    """The lite core of git revision ref, its modules renamed gold_*, written under obj."""
    gold = obj / "gold"
    gold.mkdir(parents=True, exist_ok=True)
    out = []
    for s in LITE_SOURCES:
        res = subprocess.run(["git", "show", f"{ref}:rtl/axidmaz_{s}.v"], cwd=ROOT, env=env, capture_output=True,
                             text=True)
        if res.returncode:
            raise SystemExit(f"cosim: cannot read rtl/axidmaz_{s}.v at {ref}: {res.stderr.strip()}")
        text = re.sub(r"\baxidmaz_lite_(chan|tx|rx|mem|core)\b", r"gold_axidmaz_lite_\1", res.stdout)
        f = gold / f"gold_axidmaz_{s}.v"
        f.write_text(text, encoding="utf-8", newline="\n")
        out.append(str(f))
    return out


def build(variant: str, verilator: str, cc: str, cxx: str, inc: Path, env, gold: str | None = None,
          scramble: bool = False, x_unique: bool = False) -> Path:
    """Verilate and compile one variant; returns the executable."""
    obj = OUT / ("obj" if variant == "core" else f"obj_{variant}")
    if gold:
        obj = OUT / f"obj_{variant}_lockstep{'_s' if scramble else ''}{'_x' if x_unique else ''}"
    obj.mkdir(parents=True, exist_ok=True)
    lite = variant.startswith("lite")
    core_src = [str(RTL / f"axidmaz_{s}.v") for s in (LITE_SOURCES if lite else SOURCES)]
    vflags = ["--cc", "-O3", "--x-assign", "fast", "--x-initial", "unique" if x_unique else "fast", "-Wno-fatal", "-Wno-lint", "-Wno-style",
              f"-I{GEN}", f"-I{RTL}", "--Mdir", str(obj)]
    defs = [f"-DCOSIM_CLK_HZ={CLK_HZ}u", f"-DCOSIM_LITE_OUTSTANDING={lite_outstanding(variant)}u"]
    harness = COSIM / ("cosim_lite.cpp" if lite else "cosim.cpp")
    drivers = [SW / "src" / "axidmazero.c"] + ([SW / "src" / "axidmazero_lite.c"] if lite else [])
    platform, cinc = PLATFORM, [f"-I{COSIM}"]
    if variant.startswith("lite_arty"):
        # the board test and its harness core; the PHY reset is cut short
        top = "axidmaz_arty_lite_core"
        harness = COSIM / "cosim_arty_lite.cpp"
        drivers = [SW / "src" / "axidmazero_lite.c", ARTY / "host" / "hwtest_lite.c"]
        platform, cinc = '-DAXDZ_PLATFORM_HEADER="hwtest_platform.h"', [f"-I{ARTY / 'host'}"]
        vflags += [f"-I{EMAC / 'rtl'}", f"-GDESCRIPTOR_RING={0 if variant.endswith('direct') else 1}",
                   "-GPHY_RST_CYCLES=200", f"-GCLK_HZ={CLK_HZ}", f"-GOUTSTANDING={lite_outstanding(variant)}"]
        srcs = core_src + [str(s) for s in emac_sources()] + [str(ARTY / "rtl" / "axidmaz_arty_lite_core.v")]
    elif variant in ("lite", "lite_direct", *LITE_WIDE) or variant.startswith("lite_o"):
        top = "axidmaz_lite_core"
        vflags += [f"-G{k}={v}" for k, v in lite_params(variant).items()]
        srcs = core_src
        if variant in LITE_WIDE:
            bits, base = LITE_WIDE[variant]
            defs += [f"-DCOSIM_ADDR_BITS={bits}u", f"-DCOSIM_DMA_BASE={base:#x}ull"]
        if gold:
            # the harness sees the lockstep wrapper as Vaxidmaz_lite_core
            top = "axidmaz_lite_lockstep"
            vflags += ["--prefix", "Vaxidmaz_lite_core", f"-GSCRAMBLE={int(scramble)}"]
            srcs = core_src + gold_sources(gold, obj, env) + [str(COSIM / "cosim_lite_lockstep.v")]
    elif variant == "lite_emac":
        top = "axidmaz_cosim_lite_emac"
        p = lite_params(variant)
        (obj / "cosim_lite_params.vh").write_text(",\n".join(f"    .{k}({v})" for k, v in p.items()) + "\n")
        vflags += [f"-I{obj}", f"-I{EMAC / 'rtl'}", f"-GCLK_HZ={CLK_HZ}"]
        srcs = core_src + [str(s) for s in emac_sources()] + [str(COSIM / "cosim_lite_emac_top.v")]
        defs.append("-DCOSIM_EMAC")
    elif variant in CORE_VARIANTS:
        top = "axidmaz_core"
        p = params(CORE_VARIANTS[variant])
        defs.extend(f"-DCOSIM_{key}={p[key]}u" for key in ("MAX_LEN", "CAPS0", "RD_OUTSTANDING", "WR_OUTSTANDING"))
        defs.append(f"-DCOSIM_BEAT_LOG2={p['MM_BYTES_LOG2']}")
        vflags += [f"-G{k}={v}" for k, v in p.items()]
        srcs = core_src
    elif variant == "core_minimal":
        top = "axidmaz_core"
        p = dataclasses.replace(PROFILES["minimal"], clk_hz=CLK_HZ)
        vflags += [f"-G{k}={v}" for k, v in p.core_parameters().items()]
        defs += [f"-DCOSIM_BEAT_LOG2={p.mm_bytes_log2}", "-DCOSIM_DMA_BASE=0x20000000ull", "-DCOSIM_THROUGHPUT_ONLY"]
        srcs = core_src
    else:
        # the wrapper's core instance takes its parameters from an include
        top = "axidmaz_cosim_emac"
        p = params()
        (obj / "cosim_core_params.vh").write_text(",\n".join(f"    .{k}({v})" for k, v in p.items()) + "\n")
        vflags += [f"-I{obj}", f"-I{EMAC / 'rtl'}", f"-GCLK_HZ={CLK_HZ}",
                   f"-GADDR_BITS={max(p['Q_ADDR_BITS'], p['P_ADDR_BITS'])}"]
        srcs = core_src + [str(s) for s in emac_sources()] + [str(COSIM / "cosim_emac_top.v")]
        defs.append("-DCOSIM_EMAC")
    print(f"cosim[{variant}]: verilating {top}", flush=True)
    run([verilator, *vflags, "--top-module", top, *srcs], env)
    cxxflags = ["-O2", "-std=c++17", "-pthread", "-w", f"-I{obj}", f"-I{inc}", f"-I{inc / 'vltstd'}",
                f"-I{GEN}", f"-I{SW / 'include'}", *cinc, *defs, platform]
    cflags = ["-O2", "-std=c99", "-Wall", "-Wextra", "-Wpedantic", "-Werror", f"-I{GEN}",
              f"-I{SW / 'include'}", *cinc, platform]
    vtop = "axidmaz_lite_core" if gold else top
    units = [(cxx, cxxflags, p) for p in sorted(obj.glob(f"V{vtop}*.cpp"))]
    units += [(cxx, cxxflags, inc / "verilated.cpp"), (cxx, cxxflags, inc / "verilated_threads.cpp"),
              (cxx, cxxflags + ["-Wall", "-Wextra"], harness)]
    units += [(cc, cflags, d) for d in drivers]
    objs = [obj / (u[2].name + ".o") for u in units]
    print(f"cosim[{variant}]: compiling {len(units)} units", flush=True)
    with ThreadPoolExecutor(JOBS) as ex:
        list(ex.map(lambda uo: run([uo[0][0], *uo[0][1], "-c", str(uo[0][2]), "-o", str(uo[1])], env),
                    zip(units, objs)))
    name = ("cosim" if variant == "core" else f"cosim_{variant}") + (f"_lockstep{'_s' if scramble else ''}{'_x' if x_unique else ''}" if gold else "")
    exe = OUT / (name + (".exe" if sys.platform == "win32" else ""))
    run([cxx, "-pthread", *[str(o) for o in objs], "-o", str(exe)], env)
    return exe


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--variant", choices=VARIANTS + EXTRA + ["all"], default="all")
    ap.add_argument("--latency", type=int, default=0, help="clocks of memory latency per burst in throughput and recovery tests")
    ap.add_argument("--gold", help="lite variants: lockstep check against the lite core of this git revision")
    ap.add_argument("--scramble", action="store_true", help="with --gold: random gaps in the CSR handshakes")
    ap.add_argument("--x-unique", action="store_true", help="registers without a reset start random (seeded)")
    args = ap.parse_args()
    lockable = ("lite", "lite_direct")
    if args.gold and args.variant not in lockable and not args.variant.startswith("lite_o"):
        print("cosim: --gold needs --variant lite, lite_direct or lite_oN", file=sys.stderr)
        return 1
    env = tool_env()
    verilator, cc, cxx = find("verilator"), find("cc"), find("cxx")
    if not (verilator and cc and cxx):
        print("cosim: needs verilator and a C and C++ compiler in PATH", file=sys.stderr)
        return 1
    # always: headers left by another checkout may lack this one's constants
    # (gen_abi rewrites only the files that change)
    run([sys.executable, str(ROOT / "scripts" / "gen_abi.py"), "--headers-only"], env)
    # the runtime sources wherever this Verilator keeps them (installed or source tree)
    vroot = subprocess.run([verilator, "--getenv", "VERILATOR_ROOT"], env=env, capture_output=True,
                           text=True).stdout.strip()
    inc = Path(vroot) / "include"
    if not (inc / "verilated.cpp").exists():
        print(f"cosim: no Verilator runtime under {inc}", file=sys.stderr)
        return 1
    for v in VARIANTS if args.variant == "all" else [args.variant]:
        exe = build(v, verilator, cc, cxx, inc, env, args.gold, args.scramble, args.x_unique)
        print(f"cosim[{v}]: running seed {args.seed}", flush=True)
        # the Arty harness test takes a test mask, not a latency, second (its
        # latency test sets the harness memory itself): every test
        extra = [] if v.startswith("lite_arty") else [str(args.latency)]
        if args.x_unique:
            extra += ["+verilator+rand+reset+2", f"+verilator+seed+{args.seed}"]
        rc = subprocess.run([str(exe), str(args.seed)] + extra, cwd=OUT, env=env).returncode
        if rc:
            return rc
    return 0


if __name__ == "__main__":
    sys.exit(main())
