# Build and test

Run these commands from the repository root.

Requirements, all looked up in `PATH`:

- Python 3.11 or newer.
- Icarus Verilog 12 and Verilator 5, for lint and RTL simulation.
- Optional: a C compiler (gcc, clang or cc) for the header compile
  check; a C and a C++ compiler for the link check and the
  co-simulation; a RISC-V GCC for the firmware build. Steps whose
  compiler is missing are skipped and reported.

From a clean checkout (lint and co-simulation need the `emacZero`
submodule):

```
git submodule update --init emacZero
pip install -r requirements.txt
python scripts/check_tools.py      # what was found in PATH
python scripts/run_tests.py        # full regression
python scripts/run_tests.py --no-rtl   # without simulators: generator, model, C headers
python scripts/run_tests.py --jobs 4   # RTL tests in parallel (default: CPUs, at most 8)
python scripts/run_tests.py --shard 1/4   # a quarter of the RTL tests (CI)
```

The regression runs these steps in order:

1. Check the tools.
2. Check that `docs/abi.md`, `docs/abi_lite.md` and `docs/movers.md`
   are up to date with the TOML files.
3. Generate the headers.
4. Lint with Verilator (`-Wall`, warnings are errors), including both
   generated Verilog headers.
5. Run the model and ABI conformance tests.
6. Run the cocotb CSR tests, the read and write mover tests (checked
   beat by beat against the model) and the packet port tests, on each
   reference profile, and the Arty harness checks in simulation.
7. Compile the headers as strict C99, including a check that a missing
   cache-maintenance policy is a compile error.
8. Link a C caller of the platform hooks with a C++ implementation of
   them (the drivers themselves are linked by the co-simulation).
9. Run the C driver co-simulation (`scripts/run_cosim.py`). It covers
   the full and lite cores with emacZero, the standalone full core on
   64- and 512-bit memory buses, the standalone lite core, and the Arty
   lite harness.
10. Build the VexRiscv self-test firmware, when a RISC-V GCC is in
    `PATH`.

CI (GitHub Actions) runs the full regression on Ubuntu 24.04, split
over four runners (`--shard K/4`: each runs a quarter of the RTL tests,
the first also the other steps), and the `--no-rtl` subset on Windows.

On Windows with OSS CAD Suite, add its `bin` directory to `PATH`.
`VERILATOR_ROOT` is derived automatically from the `verilator` found there.

## VHDL translation of the Lite core

`rtl/vhdl/` holds a VHDL-2008 translation of the Lite core
(`axidmaz_lite_core` and its channel, TX, RX and memory modules), with
the same entity, port and generic names. The Verilog in `rtl/` stays the
reference; the VHDL is checked against it, not separately tested. It
needs the generated `build/gen/axidmazero_lite_pkg.vhd`
(`python scripts/gen_abi.py`), the VHDL form of the Lite ABI constants.
CLK_HZ and IMPL_REV are integer generics. The VHDL checks its generics
with asserts of severity failure where the Verilog uses `AXDZ_CHECK`;
Vivado acts on them only with `synth_design -assert`, which the Arty
build passes. The Verilog's simulation-only invariant checks are asserts
between `translate_off` and `translate_on`. `s_axis_tkeep` defaults to all
ones, so a byte-wide integration may leave it open as with the Verilog;
with a 32-bit stream an open TKEEP then means every beat is a full word,
where the Verilog's floats. The proofs below cover 0/1 values only: in
simulation, unknown (X) inputs can propagate differently in the two
languages, though reserved-field tests are reductions so that an unknown
reserved bit gives X in both. The full core is Verilog only.

`tests/vhdl/*.yml` are parity manifests for the
[translate-hdl](https://github.com/lcapossio/translateHDL) ladder
(0.8.0 or later, for the `include_dirs` manifest key, which points the
Verilog side at `build/gen`): with Yosys and GHDL (OSS CAD Suite) in
`PATH`, run

```
python <translate-hdl>/scripts/parity.py tests/vhdl/lite_core.yml --strict
```

and likewise `lite_mem.yml`, `lite_chan.yml`, `lite_tx.yml` and
`lite_rx.yml`. Each proves the VHDL sequentially equivalent to the
Verilog with an unbounded induction, per build parameter set: every
channel, TX and RX build the Lite variants use plus range corners for
the modules, and six configurations of the whole core. The TX proofs use
shortened packet lengths (MAX_LEN 1 to 130); MAX_LEN 65535 is not proven
(see `lite_tx.yml`). The regression does not run these proofs.

The Arty lite bitstream can be built with the VHDL core in place of the
Verilog one, the rest of the harness unchanged, and run through the same
board tests (see [Lite core on the board](#lite-core-on-the-board)):

```
python fpga/arty_a7/build.py --only bit-lite --tier ring --vhdl   # into vivado/arty_a7/lite_ring_vhdl/
python fpga/arty_a7/hw_test_lite.py --tier ring --vhdl
```

The ring build at 100 MHz passes all ten tests on the board.

## On hardware (Arty A7-100T)

Needs Vivado (2025.2 used) in `PATH` and `hw_server` running with the
board on USB-JTAG. The JTAG-to-AXI bridge and its host package come from
[fpgacapZero](https://github.com/lcapossio/fpgacapZero) (fcapz,
Apache-2.0), a git submodule at `fcapz/` (`--fcapz` selects another
checkout):

```
git submodule update --init fcapz
python fpga/arty_a7/build.py       # lint, bitstream and OOC Fmax runs into vivado/arty_a7/
python fpga/arty_a7/hw_test.py     # program the board and run the register checks
python fpga/arty_a7/hw_test.py --no-program --loops 50   # soak
```

The bitstream holds one management CSR block per reference profile
behind an AXI4-Lite decoder, reached from the host through the fcapz
bridge. The board test reads every discovery register of every block
against the model, checks the reserved offsets, the read-only
registers, the `GLOBAL_CTRL` full-word rule, the `irq_en` output and the
one-cycle `soft_reset` pulse (through a harness status window), and the
decoder's error responses. The same checks run in simulation in the
regression. AW/W ordering (W before AW, AW before W, both together) is
covered in simulation only, for the CSR block and for the decoder,
since the bridge fixes the order.

### Lite core on the board

A second bitstream runs the lite core
(`fpga/arty_a7/rtl/axidmaz_arty_lite_top.v`) with 128 KiB of block RAM as
DMA memory, an internal TX-to-RX loopback, and emacZero on the board's
DP83848 PHY. The host runs the lite C driver itself
(`sw/baremetal/src/axidmazero_lite.c`) inside a board test
(`fpga/arty_a7/host/hwtest_lite.c`), compiled into a shared library. The
test reaches the board's registers and DMA memory through the fcapz
bridge. It needs a C compiler in `PATH` and nothing on the RJ45, since
the MAC test puts the PHY in loopback. An MMCM makes the system clock,
100, 125 or 135 MHz (`--clk-mhz`), and the PHY's 25 MHz reference from the
board's 100 MHz oscillator.

```
python fpga/arty_a7/build.py --only bit-lite --tier ring     # or --tier direct; --clk-mhz 125|135
python fpga/arty_a7/hw_test_lite.py --tier ring              # program and run every test; --clk-mhz 125|135, --outstanding 2|4
python fpga/arty_a7/hw_test_lite.py --no-program --tests 0x37f --loops 20  # soak, without the MAC test
```

The tests:

- **Probe:** IDs and the harness memory.
- **Loopback:** packets of 1 to 1,514 bytes, data checked.
- **Error injection:** TUSER on chosen bytes gives a BAD result.
- **Truncation.**
- **Bus faults:** a TX read SLVERR and an RX write SLVERR, followed by
  reset, reclaim and traffic again.
- **Interrupt:** with coalescing, checked on the line and in the
  register.
- **Throughput:** timed by harness counters, independent of JTAG speed.
- **MAC:** 60 frames through emacZero and the PHY in loopback, with the
  MAC counters checked.
- **Latency:** 60-byte packets against a 64-clock memory round trip, the
  harness memory taking one burst at a time or four (below).
- **TX TUSER on TLAST (`tlast_tuser`):** the harness core is built with `TX_USER`.
  Packets submitted with `TLAST_TUSER` drive TX TUSER on their TLAST beat. The
  loopback carries it into RX TUSER, so those packets, and only those,
  complete `BAD`. This covers single packets at every length class,
  truncated ones, and back-to-back packets with random flags (200 on the
  ring tier, 40 on the direct tier). The harness counts TUSER on TLAST
  and off TLAST (`0x4C`); the off-TLAST count must stay 0.

The same test runs against the Verilated harness: `python
scripts/run_cosim.py --variant lite_arty` (or `lite_arty_direct`).

Status (2026-11-09): all eight tests pass on an Arty A7-100T with both
bitstreams (seed 1, one loop each, Ethernet cable on a live network), and
in simulation.

| Tier | Clock | Routed WNS | Board run | Throughput (harness counters) |
|---|---|---|---|---|
| Ring | 100 MHz | 0.710 ns | 8/8 pass, 635 s over JTAG | 0.93 bytes/clock, 745 Mb/s (32 x 1,514 bytes back to back) |
| Ring | 125 MHz | 0.126 ns | 8/8 pass, 770 s over JTAG | 0.93 bytes/clock, 932 Mb/s (32 x 1,514 bytes back to back) |
| Ring | 135 MHz | 0.008 ns | 8/8 pass, 691 s over JTAG | 0.93 bytes/clock, 1,006 Mb/s (32 x 1,514 bytes back to back) |
| Direct | 100 MHz | 0.859 ns | 8/8 pass, 187 s over JTAG | 0.94 bytes/clock, 754 Mb/s (one 1,514-byte packet) |
| Direct | 125 MHz | 0.182 ns | 8/8 pass, 183 s over JTAG | 0.94 bytes/clock, 943 Mb/s (one 1,514-byte packet) |
| Direct | 135 MHz | 0.009 ns | 8/8 pass, 194 s over JTAG | 0.94 bytes/clock, 1,018 Mb/s (one 1,514-byte packet) |

With `TX_USER` in the harness (2026-12-15, ABI 0.8, 100 MHz, seed 1):
all ten tests, including `tlast_tuser`, pass on the ring tier (routed WNS
0.663 ns, 1,127 s over JTAG, 0.98 bytes/clock). The direct tier passes
nine; `latency` reports PASS but is ring-only and skips (0.954 ns,
285 s, 1.00 bytes/clock).

After `ADDR_BITS` was added (2026-12-23, the default 32-bit build, ring
tier, 100 MHz, seed 1), all ten tests pass with the Verilog core (routed
WNS 0.663 ns, the same as before, 0.98 bytes/clock) and with the VHDL
core (1.247 ns). The board cannot test addresses above 4 GiB (128 KiB of
block RAM); co-simulation variants `lite_a40` and `lite_direct_a64` do.

The 125 and 135 MHz rows and the direct 100 MHz row are single runs
with the MMCM clocking (2026-11-09); the ring 100 MHz row and the soak
below predate it (the board clock straight from the oscillator). 135 MHz
was the limit of that RTL on this part (-1 speed grade): it met timing
with no margin. The near-critical paths were the RX capture's
byte count (`u_rx`), the CSR write decode into the TX channel's
interrupt state, and the PROD register enables; the first two were
restructured on 2026-11-12/13 (see below). The
loopback is inside the FPGA: the board's PHY is 100 Mb/s MII, so these
figures are the DMA's, not a 1 Gb/s link's.

Soak (`--loops`, the seed advancing from 2): ring tier 5 loops (seeds
2-6, 57 min), direct tier 15 loops (seeds 2-16, 45 min); every loop
passed all eight tests. With the two seed-1 runs that is 22 loops, 176
tests, with no failure and no stray network frame reaching the MAC test.

Soak at 135 MHz, the clock with no timing margin on that RTL (2026-11-11, MMCM
clocking): direct tier 10 loops (seeds 2-11, 38 min), ring tier 5 loops
(seeds 2-6, 58 min). Every loop passed all eight tests, and the MAC test
drained no stale frame. That soak, and the table above, predate the
byte-count and moderation restructure and the two-burst RX FIFO
default. Those runs used the 16-word RX FIFO.

RTL tested at 125 MHz (2026-11-13, MMCM clocking, 32-word RX FIFO): routed WNS +0.382 ns ring, +0.276 ns direct. Ring tier: full run
(seed 1) plus 5 soak loops (seeds 2-6, 43 min), every loop passing all
eight tests, 0.98 bytes/clock (988 Mb/s, 32 x 1,514 bytes back to back,
against 0.93 on the old RTL). Direct tier: full run plus 10 soak loops (seeds
2-11, 22 min), all passing, 1.00 bytes/clock (1,000 Mb/s, one 1,514-byte
packet, against 0.94 on the old RTL). The MAC test drained no stale frame.

Memory latency on the board (2026-11-19). The harness memory can hold
back read data and write responses and take several bursts in flight
(harness register `LATENCY`), as the co-simulation's memory does. The
latency test sends 32 back-to-back 60-byte packets, all posted before
one doorbell, with a 64-clock round trip on every read burst and write
response. Ring tier at 125 MHz, bytes per clock (gigabit needs 0.714 at
60 bytes):

| Build | Memory takes | TX alone | TX and RX (loopback) | Most bursts in flight, read / write |
|---|---|---|---|---|
| Default (1 in flight) | 1 or 4 bursts | 0.397 | 0.280 | 1 / 1 |
| `OUTSTANDING` 4 | 1 burst | 0.427 | 0.287 | 1 / 1 |
| `OUTSTANDING` 4 | 4 bursts | 0.828 | 0.717 | 3 / 1 (TX alone), 4 / 3 (loopback) |

- Every clock count equals the Verilated harness's
  (`run_cosim.py --variant lite_arty_o4`, `lite_arty`): nothing the host
  does after the doorbell reaches the DMA.
- The window is shorter than the co-simulation table's (32 packets from
  the first, against 200 after a warm-up), so the figures differ a
  little: 0.828 against 0.821 for TX alone.
- The AMD row in the latency table comes from simulation. The separate
  [100 MHz hardware comparison](performance.md#arty-a7-100t-hardware-2026-12-06)
  measures both cores on the Arty.
- `OUTSTANDING` 4 passes all nine tests. The default build's final
  bitstream ran the probe and latency tests; its earlier one, which
  differed only in the harness's read countdown, passed all nine. Routed
  WNS: +0.245 ns (`OUTSTANDING` 4) and +0.289 ns (default).

### Lite core on the DE25-Nano (Agilex 5)

The same harness and host test, built with Quartus Pro for the
DE25-Nano and driven through fcapz's Intel JTAG-to-AXI bridge:

```
python fpga/de25_nano/build.py                         # ring tier at 50 MHz; --tier direct, --outstanding 4
python fpga/arty_a7/hw_test_lite.py --board de25       # program with quartus_pgm and run every test but MAC
```

The board's Ethernet PHY belongs to the HPS, so the MAC test is left out
and the clock is the 50 MHz oscillator (no PLL). Ring tier, 2026-11-20:
setup slack 15.1 ns, all eight tests pass, and the throughput test takes
49,036 clocks for 32 x 1,514 bytes (0.98 bytes per clock), the same
count as on the Arty.
