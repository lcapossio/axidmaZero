# axidmaZero - executable reference model of the software/hardware contract
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Reference model of the axidmaZero ABI (docs/abi.md).

The model encodes the contract rules as code so they can be tested before
any RTL exists and later used as the scoreboard for the RTL and the C
driver co-simulation.
"""

from .abi import ABI, load_abi
from .lite_abi import LiteABI, load_lite_abi
from .mover import MoverSpec, load_mover

__all__ = ["ABI", "LiteABI", "MoverSpec", "load_abi", "load_lite_abi", "load_mover"]
