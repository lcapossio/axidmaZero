#!/usr/bin/env python3
# axidmaZero - report required and optional tools
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Report which tools were found in PATH. Exit 1 if a required one is missing."""

import sys

from toolenv import PY_PACKAGES, TOOLS, has_package, version, which


def main() -> int:
    missing = []
    print(f"python      {sys.version.split()[0]}  {sys.executable}")
    for name, required in PY_PACKAGES:
        ok = has_package(name)
        print(f"{name:<11} {'found' if ok else 'MISSING'}{'' if ok or not required else ' (required)'}")
        if required and not ok:
            missing.append(f"python package {name} (pip install -r requirements.txt)")
    for t in TOOLS:
        path = which(t)
        if path:
            print(f"{t.name:<11} {version(t, path)}  [{path}]")
        else:
            tag = "MISSING (required)" if t.required else "not found (optional)"
            print(f"{t.name:<11} {tag}: {t.purpose}; looked for {', '.join(t.candidates)} in PATH")
            if t.required:
                missing.append(f"{t.name} ({t.purpose})")
    if missing:
        print("\nRequired tools not in PATH:\n  " + "\n  ".join(missing), file=sys.stderr)
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
