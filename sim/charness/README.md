<!--
axidmaZero - C driver harness (pointer)
Author: Leonardo Capossio - bard0 design - hello@bard0.com
Copyright (c) 2026 Leonardo Capossio
SPDX-License-Identifier: Apache-2.0
-->

# C driver harness

The C driver harness this directory was reserved for is built, in
`tests/cosim/`, and run by `python scripts/run_cosim.py` (also a step of
`scripts/run_tests.py`). Verilator builds the RTL and links the **real**
bare-metal drivers (`sw/baremetal`), so the same C code that runs on the
boards is exercised in simulation:

- The driver's MMIO hooks become AXI4-Lite transactions on the DUT.
- A C++ memory model serves the DMA masters, with guard regions, random
  backpressure and latency, and injected `SLVERR`/`DECERR`.
- Stream endpoints model emacZero's byte-wide AXIS, with `terror`, or
  the streams run through emacZero's MAC in MII loopback.

Variants: `core` and `emac` (the full core, alone and behind emacZero),
`lite`, `lite_direct`, `lite_emac`, `lite_a40` and `lite_direct_a64`
(the lite core; the last two with DMA memory above 4 GiB), and `lite_arty`
and `lite_arty_direct` (the Arty board test against the Verilated
harness). What each covers: docs/architecture.md sections 15 and 16.

The cocotb lane (`tests/rtl`) stays for block-level tests.
