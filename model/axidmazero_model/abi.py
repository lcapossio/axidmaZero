# axidmaZero - ABI loader (reads abi/axidmazero_abi.toml)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Load the ABI definition and expose it as plain Python objects."""

from __future__ import annotations

import tomllib
from dataclasses import dataclass, field
from pathlib import Path

ABI_PATH = Path(__file__).resolve().parents[2] / "abi" / "axidmazero_abi.toml"


@dataclass(frozen=True)
class Field:
    name: str
    lsb: int
    width: int
    desc: str = ""

    @property
    def mask(self) -> int:
        return ((1 << self.width) - 1) << self.lsb

    def get(self, word: int) -> int:
        return (word >> self.lsb) & ((1 << self.width) - 1)

    def put(self, value: int) -> int:
        if value < 0 or value >> self.width:
            raise ValueError(f"{self.name}: {value} does not fit in {self.width} bits")
        return value << self.lsb


@dataclass(frozen=True)
class Reg:
    name: str
    offset: int
    access: str
    reset: object
    desc: str
    cmd: bool = False
    fields: tuple[Field, ...] = ()
    cap: str | None = None         # CAPS0 bit it needs: without it, reads 0 and ignores writes

    def field(self, name: str) -> Field:
        for f in self.fields:
            if f.name == name:
                return f
        raise KeyError(f"{self.name} has no field {name}")


@dataclass(frozen=True)
class MemField:
    """A field of an in-memory structure (byte offset, width in bits)."""

    name: str
    offset: int
    bits: int
    desc: str = ""


@dataclass(frozen=True)
class Layout:
    name: str
    nbytes: int
    fields: tuple[MemField, ...]
    rev: int = 0

    def field(self, name: str) -> MemField:
        for f in self.fields:
            if f.name == name:
                return f
        raise KeyError(f"{self.name} has no field {name}")

    def pack(self, values: dict[str, int]) -> bytes:
        buf = bytearray(self.nbytes)
        for name, value in values.items():
            f = self.field(name)
            if value < 0 or value >> f.bits:
                raise ValueError(f"{self.name}.{name}: {value:#x} does not fit in {f.bits} bits")
            buf[f.offset:f.offset + f.bits // 8] = value.to_bytes(f.bits // 8, "little")
        return bytes(buf)

    def unpack(self, data: bytes) -> dict[str, int]:
        if len(data) != self.nbytes:
            raise ValueError(f"{self.name}: expected {self.nbytes} bytes, got {len(data)}")
        return {f.name: int.from_bytes(data[f.offset:f.offset + f.bits // 8], "little")
                for f in self.fields}


@dataclass(frozen=True)
class Enum:
    name: str
    desc: str
    values: dict[str, int]
    extra: dict[str, dict] = field(default_factory=dict)

    def __getitem__(self, name: str) -> int:
        return self.values[name]

    def name_of(self, value: int) -> str:
        for k, v in self.values.items():
            if v == value:
                return k
        raise KeyError(f"{self.name}: no value {value:#x}")


def _fields(raw) -> tuple[Field, ...]:
    return tuple(Field(f["name"], f["lsb"], f["width"], f.get("desc", "")) for f in raw or ())


def _regs(raw) -> tuple[Reg, ...]:
    return tuple(Reg(r["name"], r["offset"], r["access"], r["reset"], r["desc"],
                     r.get("cmd", False), _fields(r.get("fields")), r.get("cap")) for r in raw)


def _mem_fields(raw) -> tuple[MemField, ...]:
    return tuple(MemField(f["name"], f["offset"], f["bits"], f.get("desc", "")) for f in raw)


class ABI:
    """Parsed ABI. Attribute names follow the TOML sections."""

    def __init__(self, raw: dict):
        self.raw = raw
        self.meta = raw["meta"]
        self.prefix = self.meta["prefix"]
        self.enums = {}
        for name, e in raw["enums"].items():
            values = {v["name"]: v["value"] for v in e["values"]}
            extra = {v["name"]: {k: x for k, x in v.items() if k not in ("name", "value")}
                     for v in e["values"]}
            self.enums[name] = Enum(name, e["desc"], values, extra)
        self.caps = {c["name"]: c["bit"] for c in raw["caps"]}
        self.caps_desc = {c["name"]: c["desc"] for c in raw["caps"]}
        self.mgmt_regs = _regs(raw["mgmt"]["reg"])
        self.window = raw["mgmt"]["window"]
        self.queue_regs = _regs(raw["queue"]["reg"])
        self.counters = raw["queue"]["counters"]
        for r in self.mgmt_regs + self.queue_regs:
            if r.cap is not None and r.cap not in self.caps:
                raise ValueError(f"{r.name}: cap {r.cap} is not a CAPS0 bit")
        d = raw["desc"]
        self.pkt_sq = Layout("pkt_sq", d["pkt_sq"]["bytes"], _mem_fields(d["pkt_sq"]["fields"]),
                             d["pkt_sq"]["rev"])
        self.pkt_cq = Layout("pkt_cq", d["pkt_cq"]["bytes"], _mem_fields(d["pkt_cq"]["fields"]),
                             d["pkt_cq"]["rev"])
        self.status_record = Layout("status_record", d["status_record"]["bytes"],
                                    _mem_fields(d["status_record"]["fields"]))
        self.frame_cq = Layout("frame_cq", d["frame_cq"]["bytes"],
                               _mem_fields(d["frame_cq"]["fields"]), d["frame_cq"]["rev"])
        fs = d["frame_sq"]
        plane_fields = []
        for p in range(fs["planes"]):
            base = fs["plane_base"] + p * fs["plane_stride"]
            for f in fs["plane_fields"]:
                plane_fields.append(MemField(f"P{p}_{f['name']}", base + f["offset"], f["bits"],
                                             f.get("desc", "")))
        self.frame_sq = Layout("frame_sq", fs["bytes"],
                               _mem_fields(fs["fields"]) + tuple(plane_fields), fs["rev"])
        self.frame_planes = fs["planes"]
        self.pkt_sq_control = _fields(d["pkt_sq_control"]["fields"])
        self.pkt_sq_control_reserved = d["pkt_sq_control"]["reserved_mask"]
        self.cq_status = _fields(d["cq_status"]["fields"])

    # -- lookups ----------------------------------------------------------
    def mreg(self, name: str) -> Reg:
        return next(r for r in self.mgmt_regs if r.name == name)

    def qreg(self, name: str) -> Reg:
        return next(r for r in self.queue_regs if r.name == name)

    def queue_reg_addr(self, q: int, name: str) -> int:
        if not 0 <= q < self.meta["max_queues"]:
            raise ValueError(f"queue {q} out of range")
        return self.meta["queue_base"] + q * self.meta["queue_stride"] + self.qreg(name).offset

    def version_word(self) -> int:
        m = self.meta
        return (m["abi_major"] << 24) | (m["abi_minor"] << 16) | m["impl_rev"]

    @staticmethod
    def field_of(fields: tuple[Field, ...], name: str) -> Field:
        for f in fields:
            if f.name == name:
                return f
        raise KeyError(name)


_cached: ABI | None = None


def load_abi(path: Path | None = None) -> ABI:
    """Return the parsed ABI (cached for the default path)."""
    global _cached
    if path is None and _cached is not None:
        return _cached
    with open(path or ABI_PATH, "rb") as fh:
        abi = ABI(tomllib.load(fh))
    if path is None:
        _cached = abi
    return abi
