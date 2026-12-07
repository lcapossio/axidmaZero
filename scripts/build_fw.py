#!/usr/bin/env python3
# axidmaZero - bare-metal firmware build (Arty A7 VexRiscv self-test)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Build the Arty A7 VexRiscv self-test (sw/baremetal/examples/arty_vex).

Compiles the bare-metal driver with the VexRiscv platform header
(sw/baremetal/ports/vexriscv) and the self-test for rv32imac, strict C99
with warnings as errors, and links an ELF and a raw binary for DDR at
0x9000_0000. The RISC-V GCC comes from PATH (riscv64-unknown-elf-gcc,
e.g. the one in the AMD tools, or a Zephyr SDK / GNU toolchain).

    python scripts/build_fw.py        # -> build/fw/arty_vex.elf, arty_vex.bin
    python scripts/build_fw.py --jumbo  # -> build/fw/jumbo/arty_vex.elf, arty_vex.bin
"""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

from toolenv import ROOT, find

SW = ROOT / "sw" / "baremetal"
EX = SW / "examples" / "arty_vex"
GEN = ROOT / "build" / "gen"
OUT = ROOT / "build" / "fw"
ARCH = ["-march=rv32imac_zicsr_zifencei", "-mabi=ilp32"]


def run(cmd: list[str]) -> None:
    res = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
    if res.returncode:
        sys.stderr.write(res.stdout + res.stderr)
        raise SystemExit(f"fw: failed: {' '.join(cmd[:4])} ...")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--jumbo", action="store_true", help="build the internal AXI4-Stream loopback benchmark")
    args = parser.parse_args()
    out = OUT / "jumbo" if args.jumbo else OUT
    entry = EX / ("jumbo.c" if args.jumbo else "main.c")
    cc = find("rvcc")
    if cc is None:
        print("fw: no RISC-V GCC in PATH (riscv64-unknown-elf-gcc or similar)", file=sys.stderr)
        return 1
    if not (GEN / "axidmazero_abi.h").exists():
        run([sys.executable, str(ROOT / "scripts" / "gen_abi.py")])
    out.mkdir(parents=True, exist_ok=True)
    cflags = [*ARCH, "-O2", "-std=c99", "-Wall", "-Wextra", "-Wpedantic", "-Werror", "-ffreestanding",
              "-ffunction-sections", "-fdata-sections", "-g", f"-I{GEN}", f"-I{SW / 'include'}",
              f"-I{SW / 'ports' / 'vexriscv'}", "-DAXDZ_PLATFORM_HEADER=<axdz_vex_platform.h>"]
    objs = []
    for src in (EX / "start.S", entry, SW / "src" / "axidmazero.c"):
        obj = out / (src.name + ".o")
        flags = [*ARCH, "-g"] if src.suffix == ".S" else cflags
        run([cc, *flags, "-c", str(src), "-o", str(obj)])
        objs.append(str(obj))
    elf = out / "arty_vex.elf"
    run([cc, *ARCH, "-nostartfiles", "-Wl,--gc-sections", "-Wl,--build-id=none", f"-T{EX / 'link.ld'}", *objs, "-lc", "-lgcc",
         "-o", str(elf), f"-Wl,-Map,{out / 'arty_vex.map'}"])
    objcopy = str(Path(cc).with_name(Path(cc).name.replace("gcc", "objcopy")))
    run([objcopy, "-O", "binary", str(elf), str(out / "arty_vex.bin")])
    size = str(Path(cc).with_name(Path(cc).name.replace("gcc", "size")))
    print(subprocess.run([size, str(elf)], capture_output=True, text=True).stdout, end="")
    print(f"fw: {elf}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
