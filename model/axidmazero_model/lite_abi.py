# axidmaZero - lite ABI loader (reads abi/axidmazero_lite.toml)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Load the lite personality ABI (docs/abi_lite.md).

The lite ABI is separate from the full one (abi.py): it reuses its field,
register, layout and enumeration types, and checks that every number it
shares with the full personality (ID, discovery offsets, state and command
numbers, error codes, capability bit positions) agrees with it."""

from __future__ import annotations

import tomllib
from pathlib import Path

from .abi import Enum, Field, Layout, Reg, _fields, _mem_fields, load_abi

LITE_ABI_PATH = Path(__file__).resolve().parents[2] / "abi" / "axidmazero_lite.toml"

TIERS = ("both", "ring", "direct")


def _lregs(raw) -> tuple[tuple[Reg, str, str | None], ...]:
    """(register, tier, LITE_INFO bit it needs) for each register."""
    out = []
    for r in raw:
        reg = Reg(r["name"], r["offset"], r["access"], r["reset"], r["desc"],
                  r.get("cmd", False), _fields(r.get("fields")))
        out.append((reg, r.get("tier", "both"), r.get("needs")))
    return tuple(out)


class LiteABI:
    """Parsed lite ABI. Attribute names follow the TOML sections."""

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
        self.mgmt = _lregs(raw["mgmt"]["reg"])
        self.chan = _lregs(raw["chan"]["reg"])
        self.mgmt_regs = tuple(r for r, _, _ in self.mgmt)
        self.chan_regs = tuple(r for r, _, _ in self.chan)
        self.tier = {r.name: t for r, t, _ in self.chan}
        self.needs = {r.name: n for r, _, n in self.mgmt + self.chan if n is not None}
        d = raw["desc"]
        self.ring = Layout("ring", d["ring"]["bytes"], _mem_fields(d["ring"]["fields"]), d["ring"]["rev"])
        self.control = _fields(d["control"]["fields"])
        self.control_reserved = d["control"]["reserved_mask"]
        self.result = _fields(d["result"]["fields"])
        self._check()

    # -- consistency ------------------------------------------------------
    def _check(self) -> None:
        info = {f.name for f in self.mreg("LITE_INFO").fields}
        for name, n in self.needs.items():
            if n not in info:
                raise ValueError(f"{name}: needs {n}, which is not a LITE_INFO field")
        for r, t, _ in self.chan:
            if t not in TIERS:
                raise ValueError(f"{r.name}: tier {t} is not one of {TIERS}")
        for tier in ("ring", "direct"):
            seen: dict[int, str] = {}
            for r, t, _ in self.chan:
                if t in ("both", tier):
                    if r.offset in seen:
                        raise ValueError(f"{tier} tier: {r.name} and {seen[r.offset]} share {r.offset:#x}")
                    seen[r.offset] = r.name
            if max(seen) >= self.meta["chan_stride"]:
                raise ValueError(f"{tier} tier: a channel register lies outside the channel stride")
        m = self.meta
        fixed = {"CAPS0": self.caps0(),
                 "QUEUE_INFO": m["num_chans"] | (1 << 8) | (1 << 16),
                 "BUS_INFO": m["addr_bits"] | (m["addr_bits"] << 8) | (m["mm_bytes_log2"] << 16)
                             | (m["st_bytes_log2"] << 24)}
        for name, value in fixed.items():
            if self.mreg(name).reset != value:
                raise ValueError(f"{name} reset {self.mreg(name).reset:#x} disagrees with meta/caps ({value:#x})")
        if self.meta["ring_log2_max"] >= self.meta["seq_bits"] - 1:
            raise ValueError("ring_log2_max must stay below seq_bits - 1 (occupancy under half the sequence space)")
        if self.mreg("ID").reset != m["id"]:
            raise ValueError("ID reset differs from meta id")
        full = load_abi()
        if self.meta["id"] != full.meta["id"]:
            raise ValueError("lite ID differs from the full ID")
        if (self.meta["abi_major"], self.meta["abi_minor"]) == (full.meta["abi_major"], full.meta["abi_minor"]):
            raise ValueError("lite VERSION must differ from the full VERSION")
        for name in ("qstate", "qcmd"):
            if self.enums[name].values != full.enums[name].values:
                raise ValueError(f"lite {name} numbers differ from the full personality")
        fe = full.enums["errclass"]
        le = self.enums["errclass"]
        for n, v in le.values.items():
            fn = _FULL_ALIAS.get(n, n)
            if fn not in fe.values:
                raise ValueError(f"errclass {n} has no full counterpart")
            if fe.values[fn] != v or fe.extra[fn]["fault"] != le.extra[n]["fault"]:
                raise ValueError(f"errclass {n} = {v:#x} differs from full {fn}")
        for n, b in self.caps.items():
            if n in full.caps and full.caps[n] != b:
                raise ValueError(f"CAPS0.{n} bit differs from the full personality")
            if n not in full.caps and b in full.caps.values():
                raise ValueError(f"CAPS0.{n} reuses a full capability bit")
        for r in self.mgmt_regs:
            fr = next((x for x in full.mgmt_regs if x.offset == r.offset), None)
            if fr is not None and fr.name != r.name:
                raise ValueError(f"mgmt {r.offset:#x}: lite {r.name} sits on full {fr.name}")
            fn = next((x for x in full.mgmt_regs if x.name == r.name), None)
            if fn is not None and fn.offset != r.offset:
                raise ValueError(f"mgmt {r.name} is at {r.offset:#x}, full has it at {fn.offset:#x}")

    # -- lookups ----------------------------------------------------------
    def mreg(self, name: str) -> Reg:
        return next(r for r in self.mgmt_regs if r.name == name)

    def creg(self, name: str) -> Reg:
        return next(r for r in self.chan_regs if r.name == name)

    def chan_reg_addr(self, c: int, name: str) -> int:
        if not 0 <= c < self.meta["num_chans"]:
            raise ValueError(f"channel {c} out of range")
        return self.meta["chan_base"] + c * self.meta["chan_stride"] + self.creg(name).offset

    def version_word(self) -> int:
        m = self.meta
        return (m["abi_major"] << 24) | (m["abi_minor"] << 16) | m["impl_rev"]

    def caps0(self) -> int:
        return sum(1 << b for b in self.caps.values())

    @staticmethod
    def field_of(fields: tuple[Field, ...], name: str) -> Field:
        for f in fields:
            if f.name == name:
                return f
        raise KeyError(name)


# lite classes whose code the full personality names differently
_FULL_ALIAS = {"AXI_RD_DESC": "AXI_RD_SQ", "AXI_WR_RESULT": "AXI_WR_CQ"}

_cached: LiteABI | None = None


def load_lite_abi(path: Path | None = None) -> LiteABI:
    """Return the parsed lite ABI (cached for the default path)."""
    global _cached
    if path is None and _cached is not None:
        return _cached
    with open(path or LITE_ABI_PATH, "rb") as fh:
        abi = LiteABI(tomllib.load(fh))
    if path is None:
        _cached = abi
    return abi
