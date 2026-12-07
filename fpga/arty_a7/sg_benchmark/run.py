#!/usr/bin/env python3
# axidmaZero - matched-burst Arty BRAM benchmark runner
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import argparse
import json
import shutil
import struct
import subprocess
import sys
import time
from pathlib import Path

from fixture import RING_ENTRIES, prepare

SOURCE = Path(__file__).resolve().parent
ROOT = SOURCE.parents[2]
OUTPUT = ROOT / "build" / "arty_sg"
FREQ = 100_000_000
MONITOR = 0x30000
LITE_CHANNELS = (0x8000, 0x8040)
AMD_CHANNELS = (0x00, 0x30)
AMD_STATUS_ERRORS = 0x770
MODES = {
    "lite": (0x4C495457, "PROD/DONE ring recycling, one buffer per packet"),
    "amd": (0x414D4458, "tail pointer with hardware descriptor-status recycling, one buffer per packet"),
}
WORKLOADS = (("60-byte fixed", 5), ("1514-byte fixed", 5), ("mixed stress", 310))


def build(kind: str) -> None:
    vivado = shutil.which("vivado")
    if not vivado:
        raise SystemExit("Vivado must be on PATH")
    if not (ROOT / "fcapz" / "rtl" / "fcapz_ejtagaxi_xilinx7.v").is_file():
        raise SystemExit("Run git submodule update --init fcapz")
    subprocess.run([sys.executable, "scripts/gen_abi.py", "--headers-only"], cwd=ROOT, check=True)
    prepare(OUTPUT)
    log_path = OUTPUT / kind / "build.log"
    print(f"Vivado output: {log_path}", flush=True)
    with log_path.open("w", encoding="utf-8") as log:
        rc = subprocess.run([vivado, "-mode", "batch", "-nojournal", "-nolog", "-notrace",
                             "-source", str(SOURCE / f"build_{kind}.tcl")],
                            cwd=ROOT, stdout=log, stderr=subprocess.STDOUT).returncode
    if rc:
        raise SystemExit(f"Vivado exited with status {rc}. See {log_path}")
    print(OUTPUT / kind / f"{kind}_arty_bram_top.bit")


class Benchmark:
    def __init__(self, bridge, kind: str):
        self.bridge = bridge
        self.kind = kind
        self.expected_bd = [int(word, 16) for word in (OUTPUT / kind / "bd_expected.mem").read_text().splitlines()]

    def write(self, addr: int, value: int) -> None:
        response = self.bridge.axi_write(addr, value)
        assert response == 0, (hex(addr), hex(value), response)

    def monitor(self, word: int) -> int:
        return self.bridge.axi_read(MONITOR + 4 * word)

    def count(self, word: int) -> int:
        while True:
            high = self.monitor(word + 1)
            low = self.monitor(word)
            if high == self.monitor(word + 1):
                return (high << 32) | low

    def memory(self, addr: int, length: int) -> bytes:
        assert addr % 4 == 0 and length % 4 == 0
        words = []
        while length:
            count = min(16, length // 4, (4096 - addr % 4096) // 4)
            words.extend(self.bridge.burst_read(addr, count))
            addr += count * 4
            length -= count * 4
        return struct.pack(f"<{len(words)}I", *words)

    def expect_lite_state(self, channel: int, state: int) -> None:
        actual = self.bridge.axi_read(channel + 4)
        assert actual & 7 == state, (hex(channel), hex(actual), state)

    def reset_lite(self) -> None:
        for channel in LITE_CHANNELS:
            self.write(channel, 3)  # STOP
        for channel in LITE_CHANNELS:
            deadline = time.monotonic() + 5
            while self.bridge.axi_read(channel + 4) & 7 != 4:
                assert time.monotonic() < deadline, ("Lite quiesce timeout", hex(channel))
            self.write(channel, 4)  # RESET
            self.expect_lite_state(channel, 0)

    def reset_amd(self) -> None:
        self.write(0, 4)
        deadline = time.monotonic() + 5
        while self.bridge.axi_read(0) & 4:
            assert time.monotonic() < deadline, "AMD soft reset timeout"
            time.sleep(0.010)
        self.expect_amd_state(9, 1 | 8 | AMD_STATUS_ERRORS)

    def expect_amd_state(self, state: int, mask: int) -> None:
        for channel in AMD_CHANNELS:
            actual = self.bridge.axi_read(channel + 4)
            assert actual & mask == state, (hex(channel), hex(actual), state)

    def start(self, case) -> float:
        tx, rx = case["bd"]
        arm = case["mode"] * 0x10000
        if self.kind == "lite":
            for channel, base in zip(LITE_CHANNELS, (tx, rx), strict=True):
                self.expect_lite_state(channel, 0)
                self.write(channel + 8, base)
                self.write(channel, 1)  # CONFIGURE
                self.expect_lite_state(channel, 1)
            self.write(LITE_CHANNELS[1] + 12, RING_ENTRIES)
            for channel in reversed(LITE_CHANNELS):
                self.write(channel, 2)  # ENABLE
            for channel in LITE_CHANNELS:
                self.expect_lite_state(channel, 2)
            doorbell = LITE_CHANNELS[0] + 12
            value = RING_ENTRIES
        else:
            self.reset_amd()
            self.write(0x08, tx)
            self.write(0x38, rx)
            self.write(0x30, 0x00010001)
            self.write(0x00, 0x00010001)
            self.write(0x40, rx + 64 * (RING_ENTRIES - 1))
            doorbell = 0x10
            value = tx + 64 * (RING_ENTRIES - 1)
        # The wrapper uses the upper address bits to select the workload.
        start = time.monotonic()
        self.write(doorbell + arm, value)
        return start

    def check_descriptors(self, case) -> None:
        for direction, base in enumerate(case["bd"]):
            if self.kind == "lite":
                stride, status_offset, mask = 16, 12, 0xFFFFFFFF
            else:
                stride, status_offset = 64, 0x1C
                mask = 0xFC0007FF if direction else 0xF00007FF
            records = self.memory(base, RING_ENTRIES * stride)
            first = ((case["mode"] - 1) * 2 + direction) * RING_ENTRIES
            for slot in range(RING_ENTRIES):
                final = struct.unpack_from("<I", records, slot * stride + status_offset)[0]
                expected = self.expected_bd[first + slot]
                assert final & mask == expected, (direction, slot, hex(final), hex(expected))

    def measure(self, case, label: str, seconds: int) -> dict:
        start = self.start(case)
        previous = -1
        while True:
            status = self.monitor(1)
            assert status & 255 == 0, (label, "FPGA checker", hex(status),
                                       [hex(self.monitor(i)) for i in (12, 13, 14)])
            assert status >> 16 & 3 == case["mode"], (label, "monitor mode", hex(status))
            if status & 512:
                break
            assert status & 256, (label, "engine stopped", hex(status))
            cycles = self.count(2)
            assert cycles > previous, (label, "cycle count stalled", cycles)
            previous = cycles
            assert time.monotonic() - start < seconds + 25, (label, "timeout", cycles)
            print(f"RUN {label}: {cycles / FREQ:.1f}s, {self.monitor(6)} frames, "
                  f"{self.monitor(7)} ring passes", flush=True)
            time.sleep(10 if seconds == 310 else 1)

        host_seconds = time.monotonic() - start
        cycles, payload = self.count(2), self.count(4)
        frames, passes, tx, rx = (self.monitor(i) for i in (6, 7, 8, 9))
        assert cycles >= seconds * FREQ, (label, cycles, seconds)
        assert frames == tx == rx == RING_ENTRIES * passes, (label, frames, tx, rx, passes)
        assert payload == passes * case["bytes_per_ring"], (label, payload, passes)
        if self.kind == "lite":
            for channel in LITE_CHANNELS:
                self.expect_lite_state(channel, 2)
                assert self.bridge.axi_read(channel + 0x10) == tx & 0xFFFF, (label, hex(channel), tx)
        else:
            self.expect_amd_state(10, 1 | 2 | 8 | AMD_STATUS_ERRORS)
        self.check_descriptors(case)
        for buf in case["ranges"]:
            data = bytes.fromhex(buf["data"])
            golden = b"\xa5" * 4 + data + b"\xa5" * (buf["capacity"] + 4 - len(data))
            assert self.memory(buf["address"] - 4, len(golden)) == golden, (label, "RX readback or guard", buf["address"])

        result = dict(label=label, cycles=cycles, seconds=cycles / FREQ, host_seconds=host_seconds,
                      bytes=payload, frames=frames, ring_passes=passes, ring_wraps=passes - 1,
                      tx_bd=tx, rx_bd=rx, stream_stall_cycles=self.count(10),
                      mbps_per_direction=payload * 8 * FREQ / cycles / 1e6,
                      guarded_buffer_ranges=len(case["ranges"]), mode=MODES[self.kind][1])
        if self.kind == "lite":
            self.reset_lite()
        else:
            self.reset_amd()
        print(f"PASS {label}: {result['seconds']:.3f}s, {result['mbps_per_direction']:.3f} Mb/s per direction, "
              f"{frames} frames and {passes - 1} ring wraps", flush=True)
        return result

    def verify_image(self) -> None:
        actual = self.monitor(0)
        assert actual == MODES[self.kind][0], ("wrong benchmark image", hex(actual))
        if self.kind == "lite":
            read = self.bridge.axi_read
            assert read(0) == 0x4158445A and read(4) >> 16 == 7
            assert read(0x14) == 0x02022020 and read(0x58) & 0xFFFF == 0x4020
            info = read(0x3C)
            assert info & 1 and (info >> 8) & 31 == 6 and (info >> 13) & 7 == 4


def run(kind: str, port: int) -> None:
    if not __debug__:
        raise SystemExit("Run the benchmark with Python assertions enabled")
    shared = OUTPUT / "shared" / "fixture.json"
    if not shared.exists():
        raise SystemExit("Build the benchmark fixture before running it")
    sys.path.insert(0, str(ROOT / "fcapz" / "host"))
    from fcapz import EjtagAxiController, XilinxHwServerTransport

    fixture = json.loads(shared.read_text(encoding="ascii"))
    report = OUTPUT / kind / "measurements.json"
    bridge = EjtagAxiController(XilinxHwServerTransport(port=port, fpga_name="xc7a100t"), chain=4)
    try:
        print("JTAG bridge:", bridge.connect(), flush=True)
        board = Benchmark(bridge, kind)
        board.verify_image()
        results = [board.measure(case, label, seconds)
                   for case, (label, seconds) in zip(fixture["cases"], WORKLOADS, strict=True)]
        pending = report.with_suffix(".tmp")
        pending.write_text(json.dumps(results, indent=2) + "\n", encoding="ascii")
        pending.replace(report)
        print(f"Arty {kind} stress PASS. Measurements: {report}")
    finally:
        bridge.close()


def main() -> None:
    parser = argparse.ArgumentParser(description="Build and measure the matched 32-beat Arty benchmark")
    commands = parser.add_subparsers(dest="command", required=True)
    commands.add_parser("build").add_argument("core", choices=MODES)
    run_parser = commands.add_parser("run")
    run_parser.add_argument("core", choices=MODES)
    run_parser.add_argument("--port", type=int, default=3121, help="local hw_server port")
    args = parser.parse_args()
    if args.command == "build":
        build(args.core)
    else:
        run(args.core, args.port)


if __name__ == "__main__":
    main()
