#!/usr/bin/env python3
# axidmaZero - stage the ZCU106 Linux boot files (run on Linux / WSL)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Build the lite dmaengine provider, the emacZero netdev driver and the
ZCU106 device tree against a configured kernel tree, and stage them with an
existing set of boot images for fpga/zcu106/zcu106_linux.py boot.

  python3 sw/linux/zcu106/stage.py --kdir <linux tree> --cross <prefix> \\
      --emaczero <emacZero checkout> --base <dir with Image u-boot.elf
      bl31.elf boot.scr> --out <stage dir>

The kernel needs CONFIG_PHYLINK, CONFIG_FIXED_PHY, CONFIG_GPIO_XILINX and
CONFIG_PAGE_POOL (emacZero's sw/linux/README.md). The modules are copied to
<out>/modules and pushed to the board over the console (zcu106_linux.py
push), so the Image's initramfs does not need them.
"""
from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
DTS = ROOT / "sw" / "linux" / "dts" / "zcu106-axidmazero-lite.dts"
PROVIDER = ROOT / "sw" / "linux" / "axidmazero_lite"
BASE_FILES = ("Image", "u-boot.elf", "bl31.elf", "boot.scr")


def run(cmd: list[str], cwd: Path | None = None) -> None:
    print("+", " ".join(cmd), flush=True)
    subprocess.run(cmd, cwd=cwd, check=True)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--kdir", type=Path, required=True, help="configured and built kernel tree")
    ap.add_argument("--cross", required=True, help="CROSS_COMPILE prefix, e.g. .../aarch64-linux-")
    ap.add_argument("--emaczero", type=Path, required=True, help="emacZero checkout (sw/linux/emaczero)")
    ap.add_argument("--base", type=Path, required=True, help="dir with " + ", ".join(BASE_FILES))
    ap.add_argument("--out", type=Path, required=True)
    a = ap.parse_args()

    k = a.kdir.resolve()
    out = a.out.resolve()
    mods = out / "modules"
    mods.mkdir(parents=True, exist_ok=True)
    make = ["make", f"KDIR={k}", "ARCH=arm64", f"CROSS_COMPILE={a.cross}", "W=1"]

    run(make, cwd=PROVIDER)
    shutil.copy2(PROVIDER / "axidmazero-lite.ko", mods)

    # the emacZero driver is built from a copy, so its checkout stays clean
    with tempfile.TemporaryDirectory() as tmp:
        src = Path(tmp) / "emaczero"
        shutil.copytree(a.emaczero.resolve() / "sw" / "linux" / "emaczero", src)
        run(make, cwd=src)
        shutil.copy2(src / "emaczero.ko", mods)

        pre = Path(tmp) / "pre.dts"
        run([f"{a.cross}cpp", "-nostdinc", "-I", str(k / "include"), "-I", str(k / "arch/arm64/boot/dts"),
             "-I", str(k / "scripts/dtc/include-prefixes"), "-undef", "-D__DTS__",
             "-x", "assembler-with-cpp", str(DTS), "-o", str(pre)])
        run([str(k / "scripts/dtc/dtc"), "-I", "dts", "-O", "dtb", "-@", "-W", "no-unit_address_vs_reg",
             "-o", str(out / "system.dtb"), str(pre)])

    for f in BASE_FILES:
        p = a.base / f
        if not p.is_file():
            print(f"stage: missing {p}", file=sys.stderr)
            return 1
        shutil.copy2(p, out / f)
    print(f"stage: {out}: " + " ".join(sorted(p.name for p in out.iterdir())))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
