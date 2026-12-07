# axidmaZero - pytest configuration
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Make the reference model importable without installing it."""

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "model"))


def pytest_addoption(parser):
    parser.addoption("--shard", default=None, metavar="K/N",
                     help="run every N-th test from the K-th (0-based), in collection order")


def pytest_collection_modifyitems(config, items):
    """--shard K/N keeps test i when i % N == K. Round robin spreads the
    long simulations, which are collected next to each other (the profile
    variants of one test), over the shards."""
    spec = config.getoption("--shard")
    if not spec:
        return
    k, n = (int(x) for x in spec.split("/"))
    if not 0 <= k < n:
        raise ValueError(f"--shard {spec}: need 0 <= K < N")
    keep = [it for i, it in enumerate(items) if i % n == k]
    drop = [it for i, it in enumerate(items) if i % n != k]
    if drop:
        config.hook.pytest_deselected(items=drop)
    items[:] = keep
