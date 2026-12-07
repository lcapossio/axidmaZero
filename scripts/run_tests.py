#!/usr/bin/env python3
# axidmaZero - full regression
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Run the regression from a clean checkout.

Steps: tool check -> generated-docs check -> generate -> lint -> model tests
-> RTL tests -> C header compile check -> C/C++ link check -> C driver
co-simulation (Verilator, scripts/run_cosim.py: full and lite cores, with and
without emacZero)
-> RISC-V firmware build (scripts/build_fw.py, when a RISC-V GCC is in PATH).

    python scripts/run_tests.py              # everything
    python scripts/run_tests.py --no-rtl     # model + generator only (no simulators needed)
    python scripts/run_tests.py --shard 1/4  # the second quarter of the RTL tests only (CI)
"""

from __future__ import annotations

import argparse
import os
import subprocess
import sys
import time

from toolenv import ROOT, find, has_package, tool_env

PY = sys.executable
SCRIPTS = ROOT / "scripts"
CCHECK = ROOT / "build" / "ccheck"

C_TU = """\
#include "axidmazero.h"
int main(void)
{
    axdz_queue_t q = {0};
    q.sq_log2 = 4u;
    q.sq_producer = 0xFFFFFFFEu;
    q.sq_released = 0xFFFFFFF0u;
    return (axdz_sq_space(&q) == 2u && axdz_ring_slot(0xFFFFFFFFu, 4u) == 15u
            && sizeof(axdz_frame_sq_t) == 128u) ? 0 : 1;
}
"""

# The lite driver header next to the full one (one program may carry both)
C_TU_LITE = """\
#include "axidmazero.h"
#include "axidmazero_lite.h"
int main(void)
{
    return (axdz_lite_seq_diff(2u, 0xFFFEu) == 4u && sizeof(axdz_lite_desc_t) == 16u
            && AXDZ_LITE_CHAN_OFFSET(AXDZ_LITE_CHAN_RX) == 0x8040u) ? 0 : 1;
}
"""

# The C driver calls the platform delay hook; a C++ port (the simulation
# harness) implements it. Linking the two checks that the hook has C linkage.
C_CALLER = """\
#include "axidmazero.h"
int main(void) { AXDZ_DELAY_US(1u); return 0; }
"""
CXX_PORT = """\
#include "axidmazero.h"
void axdz_platform_delay_us(uint32_t us) { (void)us; }
"""


def step(name: str, cmd: list[str], env=None) -> bool:
    print(f"\n=== {name}: {' '.join(str(c) for c in cmd)}", flush=True)
    t0 = time.monotonic()
    res = subprocess.run(cmd, cwd=ROOT, env=env)
    print(f"=== {name}: {'PASS' if res.returncode == 0 else 'FAIL'} ({time.monotonic() - t0:.1f} s)", flush=True)
    return res.returncode == 0


def c_check(cc: str) -> bool:
    """Compile the generated header and the bare-metal API headers as strict C99."""
    CCHECK.mkdir(parents=True, exist_ok=True)
    src = CCHECK / "hdr_check.c"
    src.write_text(C_TU, encoding="utf-8", newline="\n")
    exe = CCHECK / ("hdr_check.exe" if sys.platform == "win32" else "hdr_check")
    base = [cc, "-std=c99", "-Wall", "-Wextra", "-Wpedantic", "-Werror",
            f"-I{ROOT / 'build' / 'gen'}", f"-I{ROOT / 'sw' / 'baremetal' / 'include'}"]
    ok = step("c-header", base + ["-DAXDZ_COHERENT", "-DAXDZ_DELAY_US(x)=((void)(x))", str(src), "-o", str(exe)])
    ok = ok and step("c-header-run", [str(exe)])
    # the driver itself, strict C99 with the default (memory-mapped) platform hooks
    ok = ok and step("c-driver", base + ["-DAXDZ_COHERENT", "-c", str(ROOT / "sw" / "baremetal" / "src" / "axidmazero.c"),
                                         "-o", str(CCHECK / "axidmazero.o")])
    lsrc = CCHECK / "hdr_check_lite.c"
    lsrc.write_text(C_TU_LITE, encoding="utf-8", newline="\n")
    lexe = CCHECK / ("hdr_check_lite.exe" if sys.platform == "win32" else "hdr_check_lite")
    ok = ok and step("c-header-lite", base + ["-DAXDZ_COHERENT", "-DAXDZ_DELAY_US(x)=((void)(x))", str(lsrc),
                                              "-o", str(lexe)])
    ok = ok and step("c-header-lite-run", [str(lexe)])
    ok = ok and step("c-driver-lite", base + ["-DAXDZ_COHERENT", "-c",
                                              str(ROOT / "sw" / "baremetal" / "src" / "axidmazero_lite.c"),
                                              "-o", str(CCHECK / "axidmazero_lite.o")])
    # the Arty lite board test, with its host-bus platform hooks
    host = ROOT / "fpga" / "arty_a7" / "host"
    ok = ok and step("c-hwtest-lite", base + [f"-I{host}", '-DAXDZ_PLATFORM_HEADER="hwtest_platform.h"', "-c",
                                              str(host / "hwtest_lite.c"), "-o", str(CCHECK / "hwtest_lite.o")])
    # Negative check: without a cache policy the platform header must refuse to compile.
    print("\n=== c-header-policy: expecting a compile error without AXDZ_COHERENT/cache hooks", flush=True)
    res = subprocess.run(base + ["-fsyntax-only", str(src)], cwd=ROOT, capture_output=True, text=True)
    policy_ok = res.returncode != 0 and "AXDZ_COHERENT" in res.stderr
    print(f"=== c-header-policy: {'PASS' if policy_ok else 'FAIL'}", flush=True)
    return ok and policy_ok


def link_check(cc: str, cxx: str) -> bool:
    """Link a C caller with a C++ implementation of the platform delay hook."""
    CCHECK.mkdir(parents=True, exist_ok=True)
    (CCHECK / "caller.c").write_text(C_CALLER, encoding="utf-8", newline="\n")
    (CCHECK / "port.cpp").write_text(CXX_PORT, encoding="utf-8", newline="\n")
    inc = [f"-I{ROOT / 'build' / 'gen'}", f"-I{ROOT / 'sw' / 'baremetal' / 'include'}", "-DAXDZ_COHERENT"]
    warn = ["-Wall", "-Wextra", "-Wpedantic", "-Werror"]
    exe = CCHECK / ("link_check.exe" if sys.platform == "win32" else "link_check")
    return (step("c-cxx-caller", [cc, "-std=c99", *warn, *inc, "-c", str(CCHECK / "caller.c"),
                                  "-o", str(CCHECK / "caller.o")])
            and step("c-cxx-port", [cxx, "-std=c++11", *warn, *inc, "-c", str(CCHECK / "port.cpp"),
                                    "-o", str(CCHECK / "port.o")])
            and step("c-cxx-link", [cxx, str(CCHECK / "caller.o"), str(CCHECK / "port.o"),
                                    "-o", str(exe)]))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--no-rtl", action="store_true", help="skip lint and RTL simulation")
    ap.add_argument("--jobs", "-j", type=int, default=min(8, os.cpu_count() or 1),
                    help="parallel RTL tests with pytest-xdist (default: CPUs, at most 8; 1 = serial)")
    ap.add_argument("--shard", metavar="K/N",
                    help="only the K-th of N slices of the RTL tests (0-based, round robin); "
                         "the steps other than tools, generate and RTL run on shard 0 only")
    args = ap.parse_args()
    if args.shard:
        try:
            k, n = (int(x) for x in args.shard.split("/"))
        except ValueError:
            ap.error("--shard takes K/N")
        if not 0 <= k < n:
            ap.error("--shard K/N needs 0 <= K < N")
    rest = not args.shard or k == 0     # this run also does the non-RTL steps
    shard = ["--shard", args.shard] if args.shard else []
    env = tool_env()
    results: dict[str, bool] = {}

    tools_ok = step("tools", [PY, str(SCRIPTS / "check_tools.py")], env)
    if not args.no_rtl:
        if not tools_ok:
            print("\nrequired tools missing (see above); add them to PATH or use --no-rtl", file=sys.stderr)
            return 1
        results["tools"] = tools_ok
    results["docs-check"] = step("docs-check", [PY, str(SCRIPTS / "gen_abi.py"), "--check"])
    results["generate"] = step("generate", [PY, str(SCRIPTS / "gen_abi.py")])
    if not args.no_rtl and rest:
        results["lint"] = step("lint", [PY, str(SCRIPTS / "lint.py")], env)
    if rest:
        results["model"] = step("model", [PY, "-m", "pytest", "-q", "tests/model"], env)
    if not args.no_rtl:
        # each test builds in its own build/sim/<test> directory, so they run in
        # parallel; a few simulations take minutes and sit next to each other,
        # so idle workers steal queued tests rather than keep an upfront split
        par = ["-n", str(args.jobs), "--dist", "worksteal"] if args.jobs > 1 and has_package("xdist") else []
        results["rtl"] = step("rtl", [PY, "-m", "pytest", "-q", "-rs", *par, *shard, "tests/rtl"], env)
    if not rest:
        print(f"\n=== other steps: on shard 0/{n}")
        return summary(results)
    cc = find("cc")
    if cc:
        results["c"] = c_check(cc)
    else:
        print("\n=== c-header: SKIPPED (no C compiler in PATH: gcc, clang or cc)")
    cxx = find("cxx")
    if cc and cxx:
        results["c-cxx"] = link_check(cc, cxx)
    else:
        print("\n=== c-cxx: SKIPPED (needs a C and a C++ compiler in PATH)")
    if not args.no_rtl:
        if cc and cxx:
            results["cosim"] = step("cosim", [PY, str(SCRIPTS / "run_cosim.py")], env)
        else:
            print("\n=== cosim: SKIPPED (needs a C and a C++ compiler in PATH)")
    if find("rvcc"):
        results["firmware"] = step("firmware", [PY, str(SCRIPTS / "build_fw.py")], env)
    else:
        print("\n=== firmware: SKIPPED (no RISC-V GCC in PATH)")
    return summary(results)


def summary(results: dict[str, bool]) -> int:
    print("\n=== summary")
    for k, v in results.items():
        print(f"  {k:<11} {'PASS' if v else 'FAIL'}")
    return 0 if all(results.values()) else 1


if __name__ == "__main__":
    sys.exit(main())
