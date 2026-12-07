#!/usr/bin/env python3
# axidmaZero - Arty A7-100T hardware register test
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Program the harness bitstream and run the register checks
(harness_checks.py) on the board through the fcapz JTAG-to-AXI bridge.

    python fpga/arty_a7/hw_test.py                   # program and test
    python fpga/arty_a7/hw_test.py --no-program      # test the loaded design
    python fpga/arty_a7/hw_test.py --fcapz <dir>     # fcapz checkout (default: the fcapz submodule)

Needs hw_server (Vivado) running on --port with the board attached. The
fcapz host package is taken from the same checkout as the bridge RTL.
AW/W ordering is not covered: the bridge fixes it (simulation covers it).
"""

from __future__ import annotations

import argparse
import asyncio
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
import harness_checks as hc  # noqa: E402

BIT = ROOT / "vivado" / "arty_a7" / "axidmaz_arty_top.bit"


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--fcapz", type=Path, default=ROOT / "fcapz", help="fcapz (fpgacapZero) checkout")
    ap.add_argument("--bit", type=Path, default=BIT)
    ap.add_argument("--port", type=int, default=3121, help="hw_server port")
    ap.add_argument("--no-program", action="store_true", help="the board already runs the harness")
    ap.add_argument("--loops", type=int, default=1, help="repeat the checks (soak)")
    args = ap.parse_args()

    host = args.fcapz.resolve() / "host"
    if not (host / "fcapz").is_dir():
        print(f"hw_test: no fcapz host package under {host}; run git submodule update --init fcapz", file=sys.stderr)
        return 1
    sys.path.insert(0, str(host))
    from fcapz import EjtagAxiController, XilinxHwServerTransport
    from fcapz.ejtagaxi import AXIError

    bitfile = None if args.no_program else str(args.bit.resolve())
    if bitfile and not Path(bitfile).exists():
        print(f"hw_test: {bitfile} missing; run python fpga/arty_a7/build.py", file=sys.stderr)
        return 1
    transport = XilinxHwServerTransport(port=args.port, fpga_name="xc7a100t", bitfile=bitfile)
    bridge = EjtagAxiController(transport, chain=4)
    info = bridge.connect()
    print(f"hw_test: bridge connected {info}")
    ops = 0

    async def rd(addr: int) -> int:
        nonlocal ops
        ops += 1
        try:
            return bridge.axi_read(addr)
        except AXIError as e:
            raise hc.BusError(str(e)) from e

    async def wr(addr: int, value: int, wstrb: int) -> None:
        nonlocal ops
        ops += 1
        try:
            resp = bridge.axi_write(addr, value, wstrb)
        except AXIError as e:
            raise hc.BusError(str(e)) from e
        if resp:
            raise hc.BusError(f"write {addr:#x}: resp {resp}")

    try:
        t0 = time.monotonic()
        for i in range(args.loops):
            asyncio.run(hc.run_all(rd, wr, log=lambda s: print("hw_test:", s), seed=0x0AD2 + i))
        dt = time.monotonic() - t0
    except AssertionError as e:
        print(f"hw_test: FAIL {e}", file=sys.stderr)
        return 1
    finally:
        bridge.close()
    print(f"hw_test: PASS, {args.loops} loop(s), {ops} AXI transactions in {dt:.1f} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
