#!/usr/bin/env python3
# axidmaZero - channel fault injection under Linux on the ZCU106
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Fault a lite core channel under Linux; check the drivers recover.

The Linux counterpart of sw/zephyr/samples/emaczero_lite/run_fault_test.py.
Over JTAG (the PSU's AXI access, which does not stop the A53s), corrupt a
descriptor the driver posted, the one at PROD - 1:

  desc    CONTROL = 0: DESC_MALFORMED, raised before any memory access
  decerr  BUFFER_ADDR with bit 31 set, outside the DMA master's map (the
          low 2 GiB of PS DDR): a DECERR on the payload write (RX) or read
          (TX). Should the interconnect ignore that bit, the access lands
          in the slot's own buffer.
  trunc   (RX only) the capacity cut to TRUNC_CAP bytes: the next frame
          into the slot completes TRUNCATED, a packet result and not a
          fault; the provider reports it as DMA_TRANS_ABORTED.

RX (--chan rx): an RX descriptor stays posted until a frame arrives, so the
slot is corrupted while the link is idle, and UDP to the board then walks
the ring into it. The driver leaves the slot alone between the script's
read and write, which the idle link ensures.

TX (--chan tx): a TX descriptor is posted only while its frame is sent. So
while the board sends UDP, the script STOPs the TX channel. A stopped
channel still accepts the driver's submissions but runs none, and it drops
the descriptors it prefetched (docs/abi_lite.md section 13). Once the
channel is QUIESCENT and frames have queued, the slot is corrupted and the
channel ENABLEd: it resumes at DONE and reaches the slot. The driver does
not unmask STOPPED, so it sees the pause only as a slow link.

The provider quiesces and resets the channel and fails its descriptors;
emacZero restarts its datapath. The run passes when the kernel log shows
exactly one fault, on the injected channel, of the injected kind and at
the injected sequence number, one datapath restart and no failed restart,
the channel runs again with no fault recorded, and UDP sent afterwards
arrives without loss in both directions. For trunc it passes when the log
shows no fault and no restart, rx_errors grows by exactly one and the
channel and UDP are as above: what emacZero's driver does once it treats
DMA_TRANS_ABORTED as one bad frame (unpatched, it restarts the datapath).

Needs a board booted with zcu106_linux.py, both drivers loaded, eth1 up
and an iperf3 server on --port-iperf.

  python fpga/zcu106/linux_fault_test.py --fault desc --iperf3 "wsl.exe iperf3"
  python fpga/zcu106/linux_fault_test.py --chan tx --fault decerr --iperf3 "wsl.exe iperf3"
  python fpga/zcu106/linux_fault_test.py --fault trunc --iperf3 "wsl.exe iperf3"
"""
from __future__ import annotations

import argparse
import json
import re
import shlex
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import zcu106_linux as zl

HERE = Path(__file__).resolve().parent
CHAN = {"tx": 0, "rx": 1}
CHAN_BASE, CHAN_STRIDE = 0x8000, 0x40
RING_SLOTS = 128                     # RING_LOG2 7 in build.py
SLOT_BYTES = 64                      # DESC_STRIDE_LOG2 6
STATE_RUNNING = 0x02
TRUNC_CAP = 64                       # shorter than any UDP datagram the check sends
MARK = "AXDZ_FAULT_TEST"
# expected FAULT_CLASS and AXI response per channel and fault, as the provider logs them
EXPECT = {("rx", "desc"): ("0x10", "0"), ("rx", "decerr"): ("0x21", "3"),
          ("tx", "desc"): ("0x10", "0"), ("tx", "decerr"): ("0x20", "3")}

CORRUPT = r"""
switch "@FAULT@" {
    desc   { mwr -force [expr {$slot + 4}] 0 }
    trunc  { mwr -force [expr {$slot + 4}] [expr {($ctrl & ~0xffff) | @TRUNC@}] }
    default { mwr -force $slot [expr {$addr | 0x80000000}] }
}
"""

INJECT_RX = r"""
connect; set cable [board_cable xczu7]; select PSU
set c [expr {@CHAN@}]
proc rd {a} { return [mrd -force -value $a] }
set ring [rd [expr {$c + 0x08}]]
set prod [expr {[rd [expr {$c + 0x0C}]] & 0xffff}]
set done [expr {[rd [expr {$c + 0x10}]] & 0xffff}]
# the core may hold DONE, prefetch DONE + 1, and fetch DONE + 2 while the
# previous RESULT write is in flight; PROD - 1 must lie past all three
set gap [expr {($prod - $done) & 0xffff}]
if {$gap < 5 || $gap > @SLOTS@} { puts "SKIP gap $gap"; exit 0 }
set seq [expr {($prod - 1) & 0xffff}]
set slot [expr {$ring + ($seq % @SLOTS@) * @BYTES@}]
set addr [rd $slot]
set ctrl [rd [expr {$slot + 4}]]
@CORRUPT@
# traffic between the reads and the write must not have reached the slot
set done [expr {[rd [expr {$c + 0x10}]] & 0xffff}]
set gap [expr {($prod - $done) & 0xffff}]
# (the slot stays corrupted: the driver may already have reposted it, so
# writing the old words back could hand the core a stale buffer; a later
# fault is recovered from like any other, and this run fails)
if {$gap < 4 || $gap > @SLOTS@} { puts "RACE gap $gap"; exit 0 }
puts [format "HIT seq %d slot 0x%08x addr 0x%08x ctrl 0x%08x" $seq $slot $addr $ctrl]
exit 0
"""

# CMD (+0x00) STOP is 3 and ENABLE 2; STATUS.STATE 2 is RUNNING, 4 QUIESCENT
INJECT_TX = r"""
connect; set cable [board_cable xczu7]; select PSU
set c [expr {@CHAN@}]
proc rd {a} { return [mrd -force -value $a] }
if {([rd [expr {$c + 0x04}]] & 7) != 2} { puts "SKIP not running"; exit 0 }
# connected (hw_server can take many seconds to start): the caller starts
# the board's flow now; wait for it, PROD advancing
puts READY
flush stdout
set p0 [rd [expr {$c + 0x0C}]]
set t0 [clock milliseconds]
while {[rd [expr {$c + 0x0C}]] == $p0} {
    if {[clock milliseconds] - $t0 > 10000} { puts "SKIP no TX traffic"; exit 0 }
    after 10
}
proc state {} { global c; return [expr {[rd [expr {$c + 0x04}]] & 7}] }
proc wait_state {want ms} {
    set t0 [clock milliseconds]
    while {[set st [state]] != $want && [clock milliseconds] - $t0 <= $ms} {}
    return $st
}
# the driver never sees STOPPED, so every path after STOP must resume TX:
# ENABLE is accepted only in QUIESCENT (a STOPPING channel is waited out),
# and afterwards TX must leave STOPPING/QUIESCENT within a second (RUNNING,
# or FAULT at the slot, then the driver's reset and restart)
proc resume {} {
    global c
    if {[catch {
        if {[wait_state 4 5000] == 4} { mwr -force $c 2 }
        set t0 [clock milliseconds]
        while {[set st [state]] in {3 4} && [clock milliseconds] - $t0 <= 1000} {}
    } msg]} { set st "unknown ($msg)" }
    if {$st ni {0 1 2 5}} { puts "STUCK TX state $st after ENABLE" }
}
mwr -force $c 3
set failed [catch {
    set st [wait_state 4 2000]
    if {$st != 4} { error "SKIP state $st after STOP" }
    # let the driver queue frames behind the stopped channel
    after 20
    set ring [rd [expr {$c + 0x08}]]
    set prod [expr {[rd [expr {$c + 0x0C}]] & 0xffff}]
    set done [expr {[rd [expr {$c + 0x10}]] & 0xffff}]
    set gap [expr {($prod - $done) & 0xffff}]
    if {$gap < 2 || $gap > @SLOTS@} { error "SKIP gap $gap" }
    set seq [expr {($prod - 1) & 0xffff}]
    set slot [expr {$ring + ($seq % @SLOTS@) * @BYTES@}]
    set addr [rd $slot]
    set ctrl [rd [expr {$slot + 4}]]
    @CORRUPT@
    set hit [format "HIT seq %d slot 0x%08x addr 0x%08x ctrl 0x%08x pending %d" $seq $slot $addr $ctrl $gap]
} msg]
resume
if {$failed} {
    if {![string match "SKIP*" $msg]} { set msg "SKIP error after STOP: $msg" }
    puts $msg
    exit 0
}
puts $hit
exit 0
"""

CHANNEL = r"""
connect; set cable [board_cable xczu7]; select PSU
set c [expr {@CHAN@}]
puts [format "CHAN status 0x%08x error_info 0x%08x" [mrd -force -value [expr {$c + 0x04}]] [mrd -force -value [expr {$c + 0x24}]]]
exit 0
"""


def xsdb(body: str, args: argparse.Namespace, on_ready=None) -> str:
    """Run a TCL body; call on_ready() when it prints READY (then stderr joins stdout)."""
    procs = zl.TCL.split("step connect")[0]     # board_cable, select, step
    chan = args.csr + CHAN_BASE + CHAN[args.chan] * CHAN_STRIDE
    tcl = procs + body.replace("@CORRUPT@", CORRUPT.strip()).replace("@CHAN@", hex(chan)) \
        .replace("@SLOTS@", str(RING_SLOTS)).replace("@BYTES@", str(SLOT_BYTES)).replace("@FAULT@", args.fault) \
        .replace("@TRUNC@", str(TRUNC_CAP))
    exe = zl.find_xsdb()
    if exe is None:
        raise SystemExit("fault: xsdb not found (PATH, or next to vivado)")
    with tempfile.TemporaryDirectory() as tmp:
        script = Path(tmp) / "fault.tcl"
        script.write_text(tcl, encoding="utf-8")
        if on_ready is None:
            r = subprocess.run([exe, str(script)], capture_output=True, text=True, check=False)
            out, err, rc = r.stdout, r.stderr, r.returncode
        else:
            p = subprocess.Popen([exe, str(script)], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            lines = []
            for ln in p.stdout:
                lines.append(ln)
                if ln.strip() == "READY":
                    on_ready()
                    break
            rest, _ = p.communicate()
            out, err, rc = "".join(lines) + rest, "", p.returncode
    if rc != 0:
        raise SystemExit(f"fault: xsdb failed:\n{out[-1500:]}{err[-1500:]}")
    return out


def board(args: argparse.Namespace, *cmds: str) -> str:
    r = subprocess.run([sys.executable, str(HERE / "zcu106_linux.py"), "--port", args.port, "sh", *cmds],
                       capture_output=True, text=True, check=False)
    if r.returncode != 0:
        raise SystemExit(f"fault: console command failed: {cmds}\n{r.stdout[-800:]}{r.stderr[-400:]}")
    return r.stdout


def udp_start(args: argparse.Namespace, rate: str, seconds: float, reverse: bool = False) -> subprocess.Popen:
    """Start UDP to the board (from it with reverse)."""
    argv = shlex.split(args.iperf3) + ["-c", args.board, "-B", args.bind, "-p", str(args.port_iperf),
                                       "-u", "-b", rate, "-l", "1472", "-t", str(seconds), "-J"]
    if reverse:
        argv.append("-R")
    return subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True)


def udp_end(p: subprocess.Popen, seconds: float) -> dict:
    """Wait for a udp_start(); return the receiver's sum."""
    try:
        out, err = p.communicate(timeout=seconds + 30)
    except subprocess.TimeoutExpired:
        p.kill()
        out, err = p.communicate()
    try:
        doc = json.loads(out)
    except json.JSONDecodeError:
        doc = {}
    # on a failure (no server on --port-iperf, say) iperf3 -J still prints
    # an "end" object, an empty one, beside "error"
    end = doc.get("end") or {}
    s = end.get("sum_received") or end.get("sum")
    if "error" in doc or not s:
        raise SystemExit(f"fault: iperf3 failed: {doc.get('error', '')}\n{out[-800:]}{err[-800:]}")
    return {"packets": s.get("packets", 0), "lost": s.get("lost_packets", 0)}


def reap(p: subprocess.Popen, seconds: float) -> None:
    """Wait for an iperf3 we no longer read from; kill it if it hangs."""
    try:
        p.communicate(timeout=seconds + 30)
    except subprocess.TimeoutExpired:
        p.kill()
        p.communicate()


def udp(args: argparse.Namespace, rate: str, seconds: float, reverse: bool = False) -> dict:
    return udp_end(udp_start(args, rate, seconds, reverse), seconds)


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--chan", choices=("rx", "tx"), default="rx", help="the channel to fault")
    ap.add_argument("--fault", choices=("desc", "decerr", "trunc"), default="desc")
    ap.add_argument("--ifname", default="eth1", help="emacZero's interface on the board")
    ap.add_argument("--csr", type=lambda s: int(s, 0), default=0x81E00000, help="lite core CSR base")
    ap.add_argument("--port", default="COM15", help="board console")
    ap.add_argument("--board", default="192.168.237.50")
    ap.add_argument("--bind", default="192.168.237.1")
    ap.add_argument("--iperf3", default="iperf3", help="host iperf3 command")
    ap.add_argument("--port-iperf", type=int, default=5201, help="board iperf3 server port")
    ap.add_argument("--rate", default="100M",
                    help="UDP rate of the check after recovery (TX: also of the flow during the injection)")
    a = ap.parse_args()
    if a.fault == "trunc" and a.chan != "rx":
        ap.error("--fault trunc is RX only")
    trunc = a.fault == "trunc"

    def rx_errors() -> int:
        out = board(a, f"cat /sys/class/net/{a.ifname}/statistics/rx_errors")
        m = re.findall(r"^\s*(\d+)\s*$", out, re.MULTILINE)
        if not m:
            raise SystemExit(f"fault: no rx_errors from the board:\n{out[-400:]}")
        return int(m[-1])

    errors0 = rx_errors() if trunc else 0
    # a marker of this run only, so the log check never reads an older run
    mark = f"{MARK}_{int(time.time() * 1000)}"
    board(a, f"echo {mark} > /dev/kmsg")
    if a.chan == "rx":
        out = xsdb(INJECT_RX, a)
    else:
        # the board sends throughout the injection, so frames queue behind the STOP
        tx_seconds = 8
        flows = []
        try:
            out = xsdb(INJECT_TX, a, on_ready=lambda: flows.append(udp_start(a, a.rate, tx_seconds, reverse=True)))
        except SystemExit:
            for f in flows:                 # no iperf3 left behind
                reap(f, tx_seconds)
            raise
        stuck = re.search(r"^STUCK.*$", out, re.MULTILINE)
        if stuck:
            for f in flows:
                reap(f, tx_seconds)
            print(f"result=FAIL ({stuck.group(0)}: TX may be left stopped; reload the drivers)")
            return 1
        if not flows:
            print("result=FAIL (no injection: " + (re.findall(r"^SKIP.*$", out, re.MULTILINE) or ["?"])[0] + ")")
            return 1
        during = udp_end(flows[0], tx_seconds)
        print(f"during: udp {a.rate} from the board packets={during['packets']} lost={during['lost']}")
    hit = re.search(r"^HIT .*$", out, re.MULTILINE)
    if hit is None:
        print("result=FAIL (no injection: " + (re.findall(r"^(?:SKIP|RACE).*$", out, re.MULTILINE) or ["?"])[0] + ")")
        return 1
    print(f"chan={a.chan} fault={a.fault} {hit.group(0)[4:]}")

    if a.chan == "rx":
        # one second walks the 128-slot ring past the corrupted slot many times over
        udp(a, "20M", 1)
    deadline = time.monotonic() + 3.0
    while True:
        m = re.search(r"CHAN status 0x([0-9a-f]+) error_info 0x([0-9a-f]+)", xsdb(CHANNEL, a))
        status, err = int(m.group(1), 16), int(m.group(2), 16)
        if (status & 0x7 == STATE_RUNNING and err == 0) or time.monotonic() > deadline:
            break
        time.sleep(0.2)
    print(f"{a.chan}_status=0x{status:08x} {a.chan}_error_info=0x{err:08x}")

    after = udp(a, a.rate, 3)
    tx = udp(a, a.rate, 3, reverse=True)
    log = board(a, f"dmesg | sed -n '/{mark}/,$p'")
    # the kernel's record of the marker, not the console's echo of the command
    rec = re.search(rf"^\[\s*[\d.]+\] {re.escape(mark)}\s*$", log, re.MULTILINE)
    log = log[rec.start():] if rec else ""
    faults = re.findall(r"chan (\d+) fault: class (\S+) resp (\d+) seq (\d+)", log)
    seq = int(re.search(r"seq (\d+)", hit.group(0)).group(1))
    restarts = log.count("restarting the DMA datapath")
    print("kernel log after the mark:")
    for ln in log.splitlines()[1:]:
        if "] " in ln and "dmesg" not in ln:
            print("  " + ln.strip())
    print(f"after: udp {a.rate} to the board packets={after['packets']} lost={after['lost']}, "
          f"from it packets={tx['packets']} lost={tx['lost']}")

    if trunc:
        errors = rx_errors() - errors0
        print(f"rx_errors +{errors}")
        checks = {
            "marker_in_log": bool(log),
            "no_fault": not faults,
            "no_restart": restarts == 0,
            "one_rx_error": errors == 1,
            "rx_running": status & 0x7 == STATE_RUNNING and err == 0,
            "rx_lossless_after": after["packets"] > 0 and after["lost"] == 0,
            "tx_lossless_after": tx["packets"] > 0 and tx["lost"] == 0,
        }
    else:
        checks = {
            "marker_in_log": bool(log),
            f"one_{a.chan}_fault": [f[0] for f in faults] == [str(CHAN[a.chan])],
            "expected_fault": len(faults) == 1 and faults[0][1:3] == EXPECT[(a.chan, a.fault)]
            and int(faults[0][3]) == seq,
            "one_restart": restarts == 1,
            "no_failed_restart": "restart failed" not in log and "not reset" not in log,
            f"{a.chan}_running": status & 0x7 == STATE_RUNNING and err == 0,
            "rx_lossless_after": after["packets"] > 0 and after["lost"] == 0,
            "tx_lossless_after": tx["packets"] > 0 and tx["lost"] == 0,
        }
    for name, ok in checks.items():
        print(f"{name}={'ok' if ok else 'FAIL'}")
    ok = all(checks.values())
    print(f"result={'PASS' if ok else 'FAIL'}")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
