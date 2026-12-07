#!/usr/bin/env python3
# axidmaZero - ZCU106 Linux over JTAG and the serial console
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Boot Linux on the ZCU106 A53 over JTAG, run console commands, push files.

  boot  PL bitstream, PMU firmware, A53 FSBL, then U-Boot, BL31, the kernel
        Image (initramfs inside), the DTB and a boot script at 0x20000000,
        which U-Boot sources in JTAG boot mode. Targets are taken only from
        the cable whose PL is an xczu7, so other boards on the same
        hw_server are not touched. Logs the PS UART0 console meanwhile.
  sh    run shell commands on the console; fails on a non-zero exit status
        or a command still running after --max seconds
  push  copy a file to the board over the console (base64), check its md5

Both log in as root when the console shows a login prompt.

Adapted from the bring-up scripts of the emacZero Linux driver (ZCU106,
2026-10). Needs pyserial; xsdb from PATH or next to Vivado.

  python fpga/zcu106/zcu106_linux.py boot --bit B --pmufw P --fsbl F --images DIR --log L
  python fpga/zcu106/zcu106_linux.py sh "cmd" ...
  python fpga/zcu106/zcu106_linux.py push <local> <remote>
"""
from __future__ import annotations

import argparse
import base64
import hashlib
import re
import shutil
import subprocess
import sys
import tempfile
import threading
import time
from pathlib import Path

TCL = r"""
proc board_cable {tap} {
    set cables {}
    foreach t [targets -target-properties] {
        if {[dict get $t name] eq "PL" && [dict exists $t jtag_device_name] &&
            [string match -nocase "$tap*" [dict get $t jtag_device_name]]} {
            lappend cables [dict get $t jtag_cable_ctx]
        }
    }
    if {[llength $cables] != 1} { error "expected one cable with a $tap PL, found [llength $cables]" }
    return [lindex $cables 0]
}
proc select {pattern} {
    global cable
    set found {}
    foreach t [targets -target-properties] {
        if {[string match -nocase $pattern [dict get $t name]] &&
            [dict exists $t jtag_cable_ctx] && [dict get $t jtag_cable_ctx] eq $cable} {
            lappend found [dict get $t target_id]
        }
    }
    if {[llength $found] != 1} { error "expected one target $pattern on $cable, found [llength $found]" }
    targets -set [lindex $found 0]
}
proc step {name body} {
    if {[catch {uplevel 1 $body} err]} { puts "ERROR: $name: $err"; exit 1 }
    puts "STEP $name"
}
step connect { connect; set cable [board_cable xczu7]; puts "CABLE $cable" }
if {@PROBE@} {
    foreach p {PSU {PS TAP} PMU {Cortex-A53 #0}} { select $p; puts "FOUND $p" }
    puts LOAD_DONE
    exit 0
}
step jtag-boot {
    select PSU
    stop
    mwr 0xffca0010 0
    mwr 0xff5e0200 0x0100
    rst -system
    after 2000
}
step fpga { select {PS TAP}; fpga -file {@BIT@} -no-revision-check }
step pmufw {
    select PSU
    mwr 0xffca0038 0x1ff
    after 500
    select {MicroBlaze PMU}
    catch {stop}
    dow {@PMUFW@}
    con
    after 500
}
step fsbl {
    select PSU
    mwr 0xffff0000 0x14000000
    mask_write 0xfd1a0104 0x501 0x0
    after 200
    select {Cortex-A53 #0}
    catch {stop}
    rst -processor -clear-registers
    dow {@FSBL@}
    con
    after 5000
    stop
}
step images {
    select {Cortex-A53 #0}
    dow -data {@DTB@} 0x00100000
    dow -data {@IMAGE@} 0x00200000
    dow -data {@SCR@} 0x20000000
    dow {@UBOOT@}
    dow {@BL31@}
}
step run { con }
puts LOAD_DONE
exit 0
"""


def find_xsdb() -> str | None:
    xsdb = shutil.which("xsdb")
    vivado = shutil.which("vivado")
    if xsdb is None and vivado is not None:
        xsdb = shutil.which("xsdb", path=str(Path(vivado).resolve().parent))
    return xsdb


def console(port: str, log: Path, stop: threading.Event) -> None:
    import serial
    with serial.Serial(port, 115200, timeout=0.2) as s, open(log, "ab") as f:
        while not stop.is_set():
            d = s.read(4096)
            if d:
                f.write(d)
                f.flush()


def cmd_boot(a: argparse.Namespace) -> int:
    img = a.images
    fields = {"BIT": a.bit, "PMUFW": a.pmufw, "FSBL": a.fsbl, "DTB": img / "system.dtb" if img else None,
              "IMAGE": img / "Image" if img else None, "SCR": img / "boot.scr" if img else None,
              "UBOOT": img / "u-boot.elf" if img else None, "BL31": img / "bl31.elf" if img else None}
    tcl = TCL.replace("@PROBE@", "1" if a.probe else "0")
    if not a.probe:
        for k, p in fields.items():
            if p is None or not p.is_file():
                print(f"boot: missing {k}: {p}", file=sys.stderr)
                return 1
            tcl = tcl.replace(f"@{k}@", p.resolve().as_posix())
    xsdb = find_xsdb()
    if xsdb is None:
        print("boot: xsdb not found (PATH, or next to vivado)", file=sys.stderr)
        return 1

    stop = threading.Event()
    t = None
    if a.log and not a.probe:
        t = threading.Thread(target=console, args=(a.port, a.log, stop), daemon=True)
        t.start()
    with tempfile.TemporaryDirectory() as tmp:
        script = Path(tmp) / "boot.tcl"
        script.write_text(tcl, encoding="utf-8")
        r = subprocess.run([xsdb, str(script)], capture_output=True, text=True, check=False)
    for line in r.stdout.splitlines():
        if line.startswith(("STEP", "CABLE", "ERROR", "FOUND")):
            print(line, flush=True)
    ok = r.returncode == 0 and "LOAD_DONE" in r.stdout
    if not ok:
        sys.stderr.write(r.stderr[-3000:])
    elif t is not None:
        time.sleep(a.wait)
    stop.set()
    if t is not None:
        t.join(2)
    return 0 if ok else 1


def login(s) -> None:
    """Reach a shell prompt: log in as root if the console shows a login prompt."""
    def drain(seconds: float) -> bytes:
        buf, t0 = b"", time.time()
        while time.time() - t0 < seconds:
            buf += s.read(4096)
        return buf

    s.write(b"\n")
    if b"login:" in drain(1.5):
        s.write(b"root\n")
        drain(2.0)


def cmd_sh(a: argparse.Namespace) -> int:
    """Run each command. Fails on a non-zero exit status, and stops at a
    command that has not finished after --max seconds."""
    import serial
    mark = "__AXDZ_RC__"
    # its own line, ended, so output without a final newline and a read
    # that splits the status are both handled
    end = re.compile(rb"\n" + mark.encode() + rb"(\d+)\r?\n")
    rc = 0
    with serial.Serial(a.port, 115200, timeout=0.2) as s:
        login(s)
        for c in a.cmds:
            tail = f"; printf '\\n{mark}%d\\n' $?"
            s.write((c + tail + "\n").encode())
            buf, t0, m = b"", time.time(), None
            while m is None and time.time() - t0 < a.max:
                buf += s.read(4096)
                m = end.search(buf)
            out = buf.decode(errors="replace").replace("\r", "")
            out = re.sub(re.escape(mark) + r"\d*", "", out.replace(tail, ""))
            sys.stdout.write(out + "\n")
            sys.stdout.flush()
            if m is None:
                print(f"sh: still running after {a.max:.0f} s: {c}", file=sys.stderr)
                return 1
            if int(m.group(1)) != 0:
                print(f"sh: exit status {int(m.group(1))}: {c}", file=sys.stderr)
                rc = 1
    return rc


def cmd_push(a: argparse.Namespace) -> int:
    import serial
    data = a.local.read_bytes()
    b64 = base64.b64encode(data).decode()
    lines = [b64[i:i + 76] for i in range(0, len(b64), 76)]
    with serial.Serial(a.port, 115200, timeout=0.2) as s:
        login(s)
        s.write(b"stty -echo; cat > /tmp/push.b64\n")
        time.sleep(0.5)
        s.read(65536)
        for ln in lines:
            s.write(ln.encode() + b"\n")
            s.flush()
            time.sleep(0.008)
            if s.in_waiting:   # with echo off there is usually nothing to read
                s.read(s.in_waiting)
        time.sleep(0.5)
        s.write(b"\x04")
        time.sleep(0.5)
        s.write(f"base64 -d /tmp/push.b64 > {a.remote}; rm /tmp/push.b64; stty echo; md5sum {a.remote}\n".encode())
        time.sleep(2)
        out = s.read(65536).decode(errors="replace")
    local = hashlib.md5(data).hexdigest()
    ok = f"{local}  {a.remote}" in out
    print(f"push: {a.remote} {'ok' if ok else 'MISMATCH'} (md5 {local})")
    if not ok:
        print(out.strip()[-500:])
    return 0 if ok else 1


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--port", default="COM15", help="PS UART0 console (CP2108 interface 0)")
    sp = ap.add_subparsers(dest="cmd", required=True)
    b = sp.add_parser("boot")
    b.add_argument("--probe", action="store_true", help="only find the xczu7 cable's targets, no reset")
    b.add_argument("--bit", type=Path)
    b.add_argument("--pmufw", type=Path)
    b.add_argument("--fsbl", type=Path)
    b.add_argument("--images", type=Path, help="dir with u-boot.elf bl31.elf Image system.dtb boot.scr")
    b.add_argument("--log", type=Path, help="console log (appended)")
    b.add_argument("--wait", type=int, default=75, help="seconds of console log after the load")
    s = sp.add_parser("sh")
    s.add_argument("--max", type=float, default=60.0, help="seconds a command may take")
    s.add_argument("cmds", nargs="+")
    p = sp.add_parser("push")
    p.add_argument("local", type=Path)
    p.add_argument("remote")
    a = ap.parse_args()
    return {"boot": cmd_boot, "sh": cmd_sh, "push": cmd_push}[a.cmd](a)


if __name__ == "__main__":
    raise SystemExit(main())
