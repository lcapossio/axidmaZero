#!/usr/bin/env python3
# axidmaZero - board run of the emaczero_lite sample on the Arty VexRiscv shell
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Run emacz_zephyr's board suite against the lite shell and this sample.

emacz_zephyr's scripts/run_board_suite.py with its arguments (--shell vex
or zcu106_r5, --bit, --image, --interface or --bind, --board-ip, ...). Its
recovery step halts the AXI DMA's S2MM through its descriptor registers;
here it runs run_fault_test.py instead, once per channel and fault (a bad
descriptor, then a payload DECERR, on RX, then on TX). --no-recovery skips
it, reported skipped. With --rx-sweep, RX accounting at each listed rate
afterwards (20 s each).

  python sw/zephyr/samples/emaczero_lite/run_board.py --emacz-zephyr <checkout> \\
    --shell vex --bit vivado/arty_a7_vex_lite/arty_a7_100t_axdz.bit \\
    --image build/zephyr_emz_lite/zephyr/zephyr.bin \\
    --interface "<host NIC>" --board-ip <board IPv4> --rx-sweep 25,90
"""
import argparse
import subprocess
import sys
from pathlib import Path

# A buffer address outside each shell's DMA master map, aliasing, should
# the interconnect ignore the upper bits, into the unused half of the
# shell's dma_desc window: the Vex shell's master sees 0x9000_0000 -
# 0x9FFF_FFFF, the ZCU106's the low 2 GiB of PS DDR.
DECERR_ADDR = {"vex": 0x1F008000, "zcu106_r5": 0x87E08000}


def main() -> int:
    ap = argparse.ArgumentParser(add_help=False)
    ap.add_argument("--emacz-zephyr", type=Path, required=True, help="emacz_zephyr checkout")
    ap.add_argument("--rx-sweep", default="", help="comma-separated RX rates in Mbit/s, after the suite")
    ap.add_argument("--no-recovery", action="store_true", help="skip the fault-injection step")
    args, rest = ap.parse_known_args()
    scripts = args.emacz_zephyr.resolve() / "scripts"
    sys.path.insert(0, str(scripts))
    import run_board_suite as rbs

    # paths are taken relative to the caller, not to emacz_zephyr
    for opt in ("--bit", "--image"):
        if opt in rest:
            i = rest.index(opt) + 1
            rest[i] = str(Path(rest[i]).resolve())

    skipped = []
    fault_test = Path(__file__).resolve().parent / "run_fault_test.py"

    def lite_recovery(suite_args, shell) -> bool:
        if args.no_recovery:
            print("recovery: skipped (--no-recovery)", flush=True)
            skipped.append("recovery")
            return True
        if suite_args.shell not in DECERR_ADDR:
            print(f"recovery: no DECERR address known for shell {suite_args.shell}", flush=True)
            return False
        ok = True
        for chan in ("rx", "tx"):
            for fault in ("desc", "decerr"):
                print(f"----- {chan} fault {fault}", flush=True)
                ok &= subprocess.run([
                    sys.executable, str(fault_test), "--emacz-zephyr", str(args.emacz_zephyr.resolve()),
                    "--chan", chan, "--fault", fault, "--decerr-addr", hex(DECERR_ADDR[suite_args.shell]),
                    *rbs.jtag_args(shell), "--addr", hex(shell.perf_stats),
                    "--dma-base", hex(shell.dma_base), "--csr-base", hex(shell.csr_base),
                    "--board", str(suite_args.board_ip), "--bind", suite_args.bind,
                ], check=False).returncode == 0
        return ok

    rbs.test_recovery = lite_recovery
    sys.argv = ["run_board_suite.py", *rest]
    ns_parser = argparse.ArgumentParser(add_help=False)
    rbs.add_board_arguments(ns_parser)
    board, _ = ns_parser.parse_known_args(rest)
    rc = rbs.main()
    if skipped:
        print("recovery   skipped (not run; the line above reports it as pass)", flush=True)
    if rc != 0 or not args.rx_sweep:
        return rc

    shell = rbs.SHELLS[board.shell]
    bind = rbs.choose_bind_ip(board.board_ip, board.prefix, board.interface, board.bind)
    for rate in args.rx_sweep.split(","):
        print(f"===== rx sweep {rate} Mbit/s", flush=True)
        cmd = [sys.executable, str(scripts / "run_udp_accounting.py"), *rbs.jtag_args(shell),
               "--addr", hex(shell.perf_stats), "--target", str(board.board_ip),
               "--rate-mbps", rate, "--duration", "20"]
        cmd += ["--bind", bind]
        subprocess.run(cmd, check=False)
    return 0


if __name__ == "__main__":
    sys.exit(main())
