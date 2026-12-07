# axidmaZero - tool discovery shared by the scripts
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Find external tools in PATH (never at fixed locations)."""

from __future__ import annotations

import importlib.util
import os
import shutil
import subprocess
from dataclasses import dataclass
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


@dataclass(frozen=True)
class Tool:
    name: str
    candidates: tuple[str, ...]
    purpose: str
    required: bool
    version_args: tuple[str, ...] = ("--version",)


TOOLS = (
    Tool("iverilog", ("iverilog",), "RTL simulation (cocotb)", True, ("-V",)),
    Tool("vvp", ("vvp",), "RTL simulation runtime (cocotb)", True, ("-V",)),
    Tool("verilator", ("verilator",), "RTL lint", True),
    Tool("cc", ("gcc", "clang", "cc"), "C header compile check", False),
    Tool("cxx", ("g++", "clang++", "c++"), "C/C++ linkage check of the driver headers", False),
    Tool("yosys", ("yosys",), "synthesis checks (later stages)", False, ("-V",)),
    Tool("rvcc", ("riscv64-unknown-elf-gcc", "riscv32-unknown-elf-gcc", "riscv64-zephyr-elf-gcc",
                  "riscv-none-elf-gcc"), "RISC-V bare-metal firmware (Arty VexRiscv)", False),
)

PY_PACKAGES = (("pytest", True), ("cocotb", True), ("cocotb_tools", True), ("cocotbext.axi", True))


def which(tool: Tool) -> str | None:
    for c in tool.candidates:
        path = shutil.which(c)
        if path:
            return path
    return None


def find(name: str) -> str | None:
    return which(next(t for t in TOOLS if t.name == name))


def version(tool: Tool, path: str) -> str:
    try:
        out = subprocess.run([path, *tool.version_args], capture_output=True, text=True, timeout=30)
    except (OSError, subprocess.TimeoutExpired) as exc:
        return f"(version query failed: {exc})"
    text = (out.stdout or out.stderr).strip().splitlines()
    if out.returncode != 0 and not text:
        return f"(found but does not run: exit {out.returncode}; missing libraries in PATH?)"
    return text[0] if text else "(no version output)"


def has_package(name: str) -> bool:
    try:
        return importlib.util.find_spec(name) is not None
    except ModuleNotFoundError:
        return False


def tool_env() -> dict[str, str]:
    """Environment for running tools.

    Relocatable Verilator builds (e.g. OSS CAD Suite on Windows) need
    VERILATOR_ROOT; when it is unset, derive it from the executable found in
    PATH (<prefix>/bin/verilator -> <prefix>/share/verilator). Only a root
    with its own bin/verilator_bin qualifies: distribution packages (Ubuntu:
    /usr/share/verilator, binaries in /usr/bin) have none and find their
    files without it, while the wrapper would look for the binary there.
    """
    env = dict(os.environ)
    v = find("verilator")
    if v and "VERILATOR_ROOT" not in env:
        root = Path(v).resolve().parent.parent / "share" / "verilator"
        if (root / "include" / "verilated.h").exists() and any((root / "bin").glob("verilator_bin*")):
            env["VERILATOR_ROOT"] = str(root)
    return env
