# Contributing to axidmaZero

## Conventions

- Branch `main`. Before pushing, run `python scripts/run_tests.py` on the
  exact sources being committed.
- Project source headers give the author, copyright year, and SPDX
  identifier. The project license is `Apache-2.0`. The Linux kernel
  files and the Lite C driver and headers they use are dual-licensed
  `GPL-2.0-only OR Apache-2.0`. Bundled third-party code retains its
  upstream attribution. See the [third-party notices](THIRD_PARTY_NOTICES.md).
- No absolute paths in any file. Tools are found through `PATH`.
- Build and test entry points use Python. Vivado and Quartus flows use
  tool-native Tcl. One-off scripts are kept local.
- Build outputs go in `build/`, `vivado/` or `quartus/` and are never
  committed.
- Describe the root cause, the fix, and how you verified it in the pull
  request or issue.

## RTL

- Verilog-2005 plus `$clog2`. Synchronous resets, active low (`rst_n`).
  No latches.
- `python scripts/lint.py` (Verilator `-Wall`) must be clean. Fix the
  warning; don't waive it. The waivers are scoped: `UNUSEDPARAM` on the
  generated constants header, `DECLFILENAME` on the lint's own
  header-check module, and the emacZero submodule's files (linted by
  their own project).
- Vendor-specific blocks (RAMs, FIFOs, clock crossings) go behind wrappers.
- Every AXI4-Lite slave exposes the ID at offset `0x0` and VERSION at `0x4`.
- Simulations print a periodic heartbeat.

## The ABI and generated files

`abi/axidmazero_abi.toml` is the single source of truth for the full
core's software ABI, `abi/axidmazero_lite.toml` for the lite core's, and
`abi/axidmazero_mover.toml` for the internal mover contract. After
changing one:

1. Run `python scripts/gen_abi.py`. It writes the headers into
   `build/gen/` (`axidmazero_abi.h`/`.vh`, `axidmazero_lite_abi.h`,
   `axidmazero_lite.vh`, `axidmazero_mover.vh`,
   `axidmazero_profiles.vh`), and rewrites the tables between the
   `BEGIN GENERATED` / `END GENERATED` markers in `docs/abi.md`,
   `docs/abi_lite.md` and `docs/movers.md`.
2. Update the hand-written semantics in the matching document, the
   reference model in `model/` and its tests together.
3. Commit the TOML and its document together. CI runs
   `gen_abi.py --check` and fails when a document is stale.

`build/gen/` is not tracked; the regression regenerates it. The Zephyr
module (`sw/zephyr/CMakeLists.txt`) and the Linux provider's Makefile
run `gen_abi.py --headers-only` themselves, so they need Python but no
tracked headers.

## Tests

- `tests/model/`: pytest, deterministic seeds. Every rule in `docs/abi.md`
  and `docs/movers.md` should have a test here.
- `tests/rtl/`: cocotb on Icarus. The pytest file `test_rtl.py` builds and
  runs the cocotb modules (`cocotb_*.py`).
- `tests/cosim/`: Verilator benches that link the real C drivers
  (`python scripts/run_cosim.py`).
