# axidmaZero - matched-burst Arty BRAM benchmark fixture
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import json
import struct
from pathlib import Path

RING_ENTRIES = 64
PAYLOAD_BASE = 0x20000
LENGTHS = (
    (60,) * 16,
    (1514,) * 16,
    (1, 5, 9, 14, 17, 60, 61, 63, 64, 65, 127, 255, 511, 1023, 1514, 1518),
)


def write_mem(path: Path, values, digits: int) -> None:
    path.write_text("".join(f"{value:0{digits}x}\n" for value in values), encoding="ascii", newline="\n")


def prepare(out: Path) -> None:
    shared = out / "shared"
    shared.mkdir(parents=True, exist_ok=True)
    kinds = ("lite", "amd")
    payload = bytearray([0xA5]) * 0x10000
    desc = {kind: bytearray(0x8000) for kind in kinds}
    expected = {kind: [0] * 512 for kind in kinds}
    writes = []
    cases = []
    allocated = 0

    def allocate(size: int, cross_page: bool) -> int:
        nonlocal allocated
        if cross_page:
            allocated = ((allocated + 12 + 4095) & ~4095) - 12
        address = allocated
        allocated += size + 12
        assert allocated <= len(payload)
        return address

    for phase, profile in enumerate(LENGTHS):
        start = len(writes)
        slots = []
        ranges = []
        cache = {}
        for frame, length in enumerate(profile):
            variant = frame if phase == 2 else frame % 4
            if variant not in cache:
                aligned = (length + 3) & ~3
                capacity = aligned + 16
                data = bytes((17 * (phase + 1) + 29 * variant + i * 13 + (i >> 8)) & 255
                             for i in range(length))
                tx = allocate(aligned, phase == 2 and frame == 15)
                rx = allocate(capacity + 8, phase == 2 and frame == 14) + 4
                payload[tx:tx + length] = data
                ranges.append(dict(address=PAYLOAD_BASE + rx, length=length, capacity=capacity, data=data.hex()))
                cache[variant] = tx, rx, capacity, data
            tx, rx, capacity, data = cache[variant]
            slots.append((tx, rx, capacity, length))
            for offset in range(0, length, 4):
                part = data[offset:offset + 4]
                strobes = (1 << len(part)) - 1
                writes.append(((rx + offset) << 36) | (strobes << 32) | int.from_bytes(part, "little"))

        tx_base = 0x10000 + phase * 0x2000
        bases = [tx_base, tx_base + 0x1000]
        cases.append(dict(mode=phase + 1, bd=bases, sizes=profile, bytes_per_ring=4 * sum(profile),
                          lo=start, hi=len(writes) - 1, ranges=ranges))
        for direction, base in enumerate(bases):
            for slot in range(RING_ENTRIES):
                tx, rx, capacity, length = slots[slot % 16]
                address = PAYLOAD_BASE + (rx if direction else tx)
                control = capacity if direction else length
                index = (phase * 2 + direction) * RING_ENTRIES + slot
                offset = base - 0x10000
                next_bd = base + 64 * ((slot + 1) % RING_ENTRIES)
                struct.pack_into("<8I", desc["amd"], offset + 64 * slot, next_bd, 0, address, 0, 0, 0,
                                 control if direction else control | 0x0C000000, 0)
                expected["amd"][index] = 0x80000000 | (0x0C000000 if direction else 0) | length
                struct.pack_into("<4I", desc["lite"], offset + 16 * slot, address, control, 0, 0)
                expected["lite"][index] = length

    assert len(writes) <= 16384
    write_mem(shared / "p.mem", (word for (word,) in struct.iter_unpack("<I", payload)), 8)
    write_mem(shared / "p_expected.mem", writes + [0] * (16384 - len(writes)), 13)
    write_mem(shared / "frame_sizes.mem", [length for profile in LENGTHS for length in profile] + [0] * 16, 3)
    (shared / "fixture.json").write_text(json.dumps(dict(cases=cases), indent=2) + "\n",
                                         encoding="ascii", newline="\n")
    bounds = "".join(f"localparam [13:0] P_LO_{case['mode']} = 14'd{case['lo']}, "
                     f"P_HI_{case['mode']} = 14'd{case['hi']};\n" for case in cases)
    (shared / "stress_bounds.vh").write_text(bounds, encoding="ascii", newline="\n")
    for kind in kinds:
        path = out / kind
        path.mkdir(exist_ok=True)
        write_mem(path / "q.mem", (word for (word,) in struct.iter_unpack("<I", desc[kind])), 8)
        write_mem(path / "bd_expected.mem", expected[kind], 8)
