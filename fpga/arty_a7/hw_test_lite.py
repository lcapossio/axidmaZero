#!/usr/bin/env python3
# axidmaZero - Arty A7-100T lite core hardware test
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Program the lite harness bitstream and run the lite C driver's board test
(host/hwtest_lite.c) on it through the fcapz JTAG-to-AXI bridge.

    python fpga/arty_a7/hw_test_lite.py                    # ring tier, all tests
    python fpga/arty_a7/hw_test_lite.py --tier direct      # the direct-tier bitstream
    python fpga/arty_a7/hw_test_lite.py --clk-mhz 125      # the 125 (or 135) MHz build
    python fpga/arty_a7/hw_test_lite.py --tests 0x37f      # all but the MAC/PHY test
    python fpga/arty_a7/hw_test_lite.py --no-program       # test the loaded design
    python fpga/arty_a7/hw_test_lite.py --board de25       # the DE25-Nano build (no MAC test)

The test and the driver are compiled into a shared library with the C
compiler from PATH (or --cc) and called through ctypes; the bus operations
they need come back here and go to the bridge (single words, and bursts
of at most 16 beats that stay inside 4 KiB). The same test runs against
the Verilated harness in tests/cosim (scripts/run_cosim.py --variant
lite_arty). Needs hw_server (Vivado) on --port with the board attached;
the MAC test needs nothing on the RJ45 (the PHY loops back internally).
Bitstreams: python fpga/arty_a7/build.py --only bit-lite --tier <tier> [--clk-mhz 125|135].

--board de25 runs the same harness on the DE25-Nano (Agilex 5) through
the USB-Blaster III: programmed with quartus_pgm, the bridge reached
through quartus_stp (both from PATH, else $QUARTUS_ROOTDIR); bitstreams
from python fpga/de25_nano/build.py. Its PHY belongs to the HPS, so the
MAC test is left out of the default mask.
"""

from __future__ import annotations

import argparse
import ctypes
import os
import shutil
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
HOST = HERE / "host"
OUT = ROOT / "build" / "hwtest_lite"
TESTS = {"probe": 0x1, "loopback": 0x2, "inject": 0x4, "truncate": 0x8, "fault": 0x10, "irq": 0x20,
         "throughput": 0x40, "mac": 0x80, "latency": 0x100, "tlast_tuser": 0x200}

U32 = ctypes.c_uint32
RD32 = ctypes.CFUNCTYPE(U32, U32)
WR32 = ctypes.CFUNCTYPE(None, U32, U32)
RDBLK = ctypes.CFUNCTYPE(None, U32, ctypes.POINTER(U32), U32)
WRBLK = ctypes.CFUNCTYPE(None, U32, ctypes.POINTER(U32), U32)
DELAY = ctypes.CFUNCTYPE(None, U32)
LOG = ctypes.CFUNCTYPE(None, ctypes.c_char_p)


class Ops(ctypes.Structure):
    """axdz_hw_ops_t (host/hwtest_lite.h)"""
    _fields_ = [("rd32", RD32), ("wr32", WR32), ("rd_block", RDBLK), ("wr_block", WRBLK),
                ("delay_us", DELAY), ("log", LOG), ("abort", ctypes.POINTER(ctypes.c_int32)),
                ("slow_bus", ctypes.c_int32)]


def build_lib(cc: str, board: str) -> Path:
    """The board test and the lite driver as a shared library."""
    if subprocess.run([sys.executable, str(ROOT / "scripts" / "gen_abi.py")], cwd=ROOT).returncode:
        raise SystemExit("hw_test_lite: gen_abi.py failed")
    OUT.mkdir(parents=True, exist_ok=True)
    # one per board, so both boards can run at once (a loaded DLL cannot be rewritten)
    lib = OUT / (f"hwtest_lite_{board}.dll" if sys.platform == "win32" else f"libhwtest_lite_{board}.so")
    cmd = [cc, "-std=c99", "-O2", "-Wall", "-Wextra", "-Werror", "-shared", "-fPIC",
           f"-I{ROOT / 'build' / 'gen'}", f"-I{ROOT / 'sw' / 'baremetal' / 'include'}", f"-I{HOST}",
           '-DAXDZ_PLATFORM_HEADER="hwtest_platform.h"',
           str(HOST / "hwtest_lite.c"), str(ROOT / "sw" / "baremetal" / "src" / "axidmazero_lite.c"),
           "-o", str(lib)]
    print("hw_test_lite:", " ".join(cmd), flush=True)
    if subprocess.run(cmd, cwd=ROOT).returncode:
        raise SystemExit("hw_test_lite: compiling the test failed")
    return lib


def chunks(addr: int, words: int):
    """(address, beats): at most 16 beats, never across a 64-byte line (so never across 4 KiB)."""
    while words:
        n = min(words, 16 - ((addr >> 2) & 15))
        yield addr, n
        addr += 4 * n
        words -= n


def quartus_tool(name: str) -> str | None:
    """A Quartus tool from PATH, else from $QUARTUS_ROOTDIR."""
    found = shutil.which(name)
    if found:
        return found
    qroot = os.environ.get("QUARTUS_ROOTDIR")
    for sub in ("bin64", "bin") if qroot else ():
        for ext in ("", ".exe"):
            p = Path(qroot) / sub / (name + ext)
            if p.exists():
                return str(p)
    return None


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--fcapz", type=Path, default=ROOT / "fcapz", help="fcapz (fpgacapZero) checkout")
    ap.add_argument("--board", choices=("arty", "de25"), default="arty", help="Arty A7 (default) or DE25-Nano")
    ap.add_argument("--cable", help="de25: quartus_pgm / quartus_stp hardware name (default: the only one)")
    ap.add_argument("--tier", choices=("ring", "direct"), default="ring", help="which bitstream (default ring)")
    ap.add_argument("--clk-mhz", type=int, choices=(100, 125, 135), default=100, help="which clock build (default 100)")
    ap.add_argument("--outstanding", type=int, choices=(1, 2, 4), default=1, help="which OUTSTANDING build (default 1)")
    ap.add_argument("--vhdl", action="store_true", help="arty: the build of the VHDL lite core (build.py --vhdl)")
    ap.add_argument("--bit", type=Path, help="bitstream (default: the --tier/--clk-mhz build under vivado/arty_a7)")
    ap.add_argument("--port", type=int, default=3121, help="hw_server port")
    ap.add_argument("--no-program", action="store_true", help="the board already runs the lite harness")
    ap.add_argument("--tests", type=lambda s: int(s, 0), default=None,
                    help="test mask (default all; de25: all but mac): " +
                         ", ".join(f"{k} {v:#x}" for k, v in TESTS.items()))
    ap.add_argument("--seed", type=int, default=1)
    ap.add_argument("--loops", type=int, default=1, help="repeat the run (soak), the seed advancing")
    ap.add_argument("--cc", default=shutil.which("gcc") or shutil.which("clang") or "cc", help="C compiler")
    args = ap.parse_args()
    de25 = args.board == "de25"
    if de25 and args.vhdl:
        ap.error("--vhdl: only the Arty build has the VHDL core")
    if args.tests is None:
        args.tests = 0x3FF & ~(TESTS["mac"] if de25 else 0)

    fhost = args.fcapz.resolve() / "host"
    if not (fhost / "fcapz").is_dir():
        print(f"hw_test_lite: no fcapz host package under {fhost}; run git submodule update --init fcapz",
              file=sys.stderr)
        return 1
    sub = f"lite_{args.tier}" + ("" if args.outstanding == 1 else f"_o{args.outstanding}") +         ("" if args.clk_mhz == 100 else f"_{args.clk_mhz}")
    if de25:
        sub = f"lite_{args.tier}" + ("" if args.outstanding == 1 else f"_o{args.outstanding}")
        bit = args.bit or ROOT / "quartus" / "de25_nano" / sub / "axidmaz_de25_lite.sof"
    else:
        sub += "_vhdl" if args.vhdl else ""
        bit = args.bit or ROOT / "vivado" / "arty_a7" / sub / "axidmaz_arty_lite_top.bit"
    bitfile = None if args.no_program else str(bit.resolve())
    if de25 and bitfile and not Path(bitfile).exists():
        print(f"hw_test_lite: {bitfile} missing; run python fpga/de25_nano/build.py --tier {args.tier} "
              f"--outstanding {args.outstanding}", file=sys.stderr)
        return 1
    if bitfile and not Path(bitfile).exists():
        print(f"hw_test_lite: {bitfile} missing; run python fpga/arty_a7/build.py --only bit-lite "
              f"--tier {args.tier} --clk-mhz {args.clk_mhz} --outstanding {args.outstanding}"
              + (" --vhdl" if args.vhdl else ""), file=sys.stderr)
        return 1

    lib = ctypes.CDLL(str(build_lib(args.cc, args.board)))
    lib.axdz_hwtest_lite_run.restype = U32
    lib.axdz_hwtest_lite_run.argtypes = [ctypes.POINTER(Ops), U32, U32]

    sys.path.insert(0, str(fhost))
    from fcapz import EjtagAxiController

    if de25:
        from fcapz.transport import QuartusStpTransport
        pgm, stp = quartus_tool("quartus_pgm"), quartus_tool("quartus_stp")
        if not (pgm and stp):
            print("hw_test_lite: quartus_pgm / quartus_stp not found (PATH or QUARTUS_ROOTDIR)", file=sys.stderr)
            return 1
        if bitfile:
            cmd = [pgm, "-m", "JTAG"] + (["-c", args.cable] if args.cable else []) + ["-o", f"p;{bitfile}@1"]
            if subprocess.run(cmd).returncode:
                print("hw_test_lite: quartus_pgm failed", file=sys.stderr)
                return 1
        transport = QuartusStpTransport(hardware_name=args.cable, quartus_stp_path=stp)
    else:
        from fcapz import XilinxHwServerTransport
        transport = XilinxHwServerTransport(port=args.port, fpga_name="xc7a100t", bitfile=bitfile)
    bridge = EjtagAxiController(transport, chain=4)
    print(f"hw_test_lite: bridge connected {bridge.connect()}", flush=True)

    # A bus error or Ctrl-C sets the flag; the test stops at its next check.
    # Exceptions cannot cross the C frames (ctypes would print and drop
    # them), so the callbacks catch every one: the transport raises more
    # than AXIError (RuntimeError, TimeoutError, ConnectionError).
    abort = ctypes.c_int32(0)
    stats = {"ops": 0, "words": 0}

    def fail(what: str) -> None:
        if not abort.value:
            print(f"hw_test_lite: bus error: {what}", file=sys.stderr, flush=True)
        abort.value = 1

    def rd32(addr: int) -> int:
        stats["ops"] += 1
        try:
            return bridge.axi_read(addr)
        except Exception as e:  # noqa: BLE001
            fail(f"read {addr:#x}: {e}")
            return 0

    def wr32(addr: int, val: int) -> None:
        stats["ops"] += 1
        try:
            resp = bridge.axi_write(addr, val)
        except Exception as e:  # noqa: BLE001
            fail(f"write {addr:#x}: {e}")
            return
        if resp:
            fail(f"write {addr:#x}: resp {resp}")

    def rd_block(addr: int, buf, words: int) -> None:
        k = 0
        for a, n in chunks(addr, words):
            stats["ops"] += 1
            stats["words"] += n
            try:
                data = bridge.burst_read(a, n) if n > 1 else [bridge.axi_read(a)]
            except Exception as e:  # noqa: BLE001
                fail(f"burst read {a:#x}: {e}")
                return
            for i, v in enumerate(data):
                buf[k + i] = v
            k += n

    def wr_block(addr: int, buf, words: int) -> None:
        k = 0
        for a, n in chunks(addr, words):
            stats["ops"] += 1
            stats["words"] += n
            try:
                if n > 1:
                    bridge.burst_write(a, [buf[k + i] for i in range(n)])
                elif bridge.axi_write(a, buf[k]):
                    fail(f"write {a:#x}")
                    return
            except Exception as e:  # noqa: BLE001
                fail(f"burst write {a:#x}: {e}")
                return
            k += n

    def delay_us(us: int) -> None:
        time.sleep(us / 1e6)

    def log(line: bytes) -> None:
        print(line.decode(errors="replace"), flush=True)

    cbs = (RD32(rd32), WR32(wr32), RDBLK(rd_block), WRBLK(wr_block), DELAY(delay_us), LOG(log))
    ops = Ops(*cbs, ctypes.pointer(abort), 1)   # JTAG round trips are slow

    def on_sigint(_sig, _frame):
        print("hw_test_lite: interrupted, stopping at the next check", file=sys.stderr, flush=True)
        abort.value = 1

    old = signal.signal(signal.SIGINT, on_sigint)
    rc = 0
    try:
        for loop in range(args.loops):
            t0 = time.monotonic()
            res = lib.axdz_hwtest_lite_run(ctypes.byref(ops), args.tests, args.seed + loop)
            dt = time.monotonic() - t0
            print(f"hw_test_lite: loop {loop + 1}/{args.loops} seed {args.seed + loop}: "
                  f"{'ALL PASS' if res == 0 and not abort.value else f'FAIL (test {res:#x})'} in {dt:.1f} s, "
                  f"{stats['ops']} bus operations, {stats['words']} block words", flush=True)
            if res or abort.value:
                rc = 1
                break
    finally:
        signal.signal(signal.SIGINT, old)
        bridge.close()
    return rc


if __name__ == "__main__":
    sys.exit(main())
