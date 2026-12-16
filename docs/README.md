# axidmaZero user guide

axidmaZero provides two AXI packet DMA cores with their
own register and descriptor formats. See the [project overview](../README.md)
for the core diagrams and a quick hardware comparison.

| I want to | Start here |
|---|---|
| Pick a core and wire it into a design | [Integration](integration.md) |
| Build an FPGA image or run a regression | [Build and test guide](testing.md) |
| Compare area, timing, and throughput | [Resource usage and performance](performance.md) |
| Understand the datapaths, design decisions, or roadmap | [Architecture](architecture.md) |
| Program the Lite core | [Lite ABI](abi_lite.md) and [Zephyr/Linux drivers](lite_os_drivers.md) |
| Program the Full core | [Full ABI](abi.md) and the [Zephyr queue service](../sw/zephyr/README.md) |
| Work on the Full memory movers | [Mover contract](movers.md) |
| Send a change | [Contributing](../CONTRIBUTING.md) |

## Core status and roadmap

For configuration-specific results, see [resource usage and performance](performance.md).

**Status (2026-11-29).** Two cores, with separate datapaths and shared
tooling:

- **Lite core** ([ABI 0.6, 0.7 and 0.8](abi_lite.md)): one TX and one RX
  channel with 8-bit or 32-bit AXI4-Stream. The 8-bit configuration
  replaces the AMD AXI DMA in front of emacZero at
  about three quarters of its LUTs and a third of its flip-flops. It
  runs on hardware: the bare-metal driver on an Arty A7-100T and a
  DE25-Nano (Agilex 5), Zephyr
  on the Arty's VexRiscv and on the ZCU106's Cortex-R5, and Linux
  (arm64) on the ZCU106 over 1000BASE-X, with fault recovery tested on
  all three ([lite_os_drivers.md](lite_os_drivers.md)).
- **Full core** (stage 1 complete, [abi.md](abi.md)): the queue ABI and
  the internal mover contract are **frozen at ABI 0.2** (0.3 adds the
  counter reset rule, 0.4 the CQ consumer bound, 0.5 capability bits
  that let a small build leave facilities out); three items stay open
  until ABI 1.0. The two-queue packet core and its bare-metal driver
  pass the regression and C driver co-simulation. Its Arty system
  build meets 100 MHz and runs the bare-metal self-test on the board,
  where 200 frames go out and come back through the PHY loopback with
  every byte checked (2026-11-21, [fpga/arty_a7_vex](../fpga/arty_a7_vex/README.md)).
  Stage 2 adds 512-bit queue transfers, optional payload error recovery,
  address windows, split AXI masters, interrupt vector routing, and a
  9,018-byte frame profile with four AXI bursts in flight per direction.
  The [native Zephyr queue service](../sw/zephyr/README.md) supports exclusive
  TX and RX ownership, batched submission, and queue-local recovery.
  The optional `stage2_dre` profile accepts unaligned TX and RX
  buffer addresses and gathers TX packets across partial memory beats.
  `stage2_spill` also lets an RX packet span several posted buffers.

Video (stages 4-5) is not started. See
[the staging plan](architecture.md#15-staging).


## Features

Planned for v1. Each item is marked with the stage it lands in.

- **Native queue ABI** (stage 0, frozen at 0.2):
  - separate submission and completion rings per queue, 16 to 65,536
    entries, with the whole ring usable;
  - counter doorbells and a hardware-written status record;
  - a defined publication order (payload → CQ → status → IRQ);
  - IRQ arming with an expected consumer, so no notification is lost;
  - count, idle and age interrupt moderation.
- **Per-queue lifecycle** (stage 0 contract, stage 1 RTL):
  - `DISABLED → CONFIGURED → RUNNING → STOPPING → QUIESCENT`, plus `FAULT`;
  - a queue can stop or reset on its own while the other queues keep
    running;
  - outstanding AXI transactions are always finished, never abandoned;
  - an explicit buffer-reclamation rule.
- **Ethernet packet queues** (stages 1–2):
  - TX and RX, 64-bit addressing;
  - TX store-and-forward, so a memory read error never reaches the wire;
  - RX bad-frame / truncate / drain policies;
  - TX gather;
  - an unaligned-buffer realignment engine (DRE).
- **Video frame queues** (stages 4–5):
  - frame write (capture) and frame read (display);
  - up to 3 planes; formats RGB/BGR, XRGB/XBGR, YUYV/UYVY, NV12/NV16,
    GREY8, RAW16;
  - frame admission at SOF;
  - hold-last-frame display.
- **Mixed Ethernet and video** on one memory master with a QoS arbiter
  (stage 6).
- **Software**:
  - a bare-metal C driver (stage 1);
  - Zephyr (stage 2);
  - Linux (stage 3), dual-licensed `GPL-2.0-only OR Apache-2.0`.
- **Scalable** (stage 0 contract): one core, from a minimal DMA to a
  bandwidth-first high-performance build. Payload bus 32 to 512 bits,
  stream 8 to 512 bits, addresses 32 to 64 bits, burst length,
  outstanding transactions and counter width are all synthesis and
  simulation parameters. Optional features sit behind capability bits,
  and reference profiles (minimal, Ethernet, performance, video) are
  checked by the regression (docs/architecture.md section 8).
- **Portable**: no vendor IP, synchronous resets, and memories behind
  wrappers.

## Repository layout

| Path | Contents |
|---|---|
| `abi/axidmazero_abi.toml` | Single source of truth for registers, descriptors and codes |
| `abi/axidmazero_lite.toml` | Lite personality ABI (0.6 to 0.8): registers, ring descriptor, codes |
| `abi/axidmazero_mover.toml` | Internal mover contract: command, result and beat layouts |
| `docs/abi.md` | Normative ABI semantics plus generated tables |
| `docs/abi_lite.md` | Lite personality ABI semantics (0.6 to 0.8) plus generated tables |
| `docs/movers.md` | Internal frontend/mover contract (not software-visible) |
| `docs/architecture.md` | Architecture, decisions and staging plan |
| `model/axidmazero_model/` | Python reference model (ring arithmetic, descriptor validation, queue FSM, reclamation ledger, publication-order checker, RX input admission, mover contract, TX completion) |
| `rtl/` | Verilog RTL: the full core (`axidmaz_core.v` and its blocks) and the lite core (`axidmaz_lite_*.v`) |
| `fpga/arty_a7/` | Arty A7-100T hardware tests: CSR blocks and the lite core in a harness, driven from the host over JTAG |
| `fpga/arty_a7_vex/` | Arty A7-100T VexRiscv system with emacZero, for either core; runs Zephyr with the lite core |
| `fpga/de25_nano/` | DE25-Nano (Agilex 5): the Arty lite harness built with Quartus Pro, and the lite core out of context on Agilex 5 |
| `fpga/zcu106/` | ZCU106 shell (emacz_zephyr's `zcu106_r5` design with the lite core): Linux on the A53s or Zephyr on the R5, fault tests |
| `sw/baremetal/` | Bare-metal drivers (full and lite), platform hooks, ports and the VexRiscv self-test |
| `sw/zephyr/`, `zephyr/module.yml` | Zephyr module: full-core native queue service, lite DMA API and emacZero Ethernet drivers, and the `emaczero_lite` sample ([Zephyr documentation](../sw/zephyr/README.md)) |
| `sw/linux/axidmazero_lite/` | Linux dmaengine provider for the lite core, and its device tree binding |
| `sw/linux/dts/`, `sw/linux/zcu106/` | ZCU106 device tree, module staging and measured results |
| `scripts/` | Generator, tool check, lint, regression |
| `tests/model/` | Model and ABI conformance tests (pytest) |
| `tests/rtl/` | cocotb RTL tests (Icarus) |
| `tests/cosim/` | Verilator co-simulation: the real C drivers against the RTL (`scripts/run_cosim.py`) |
| `emacZero/`, `fcapz/` | Submodules: the MAC (RTL for lint, co-simulation and the board designs) and the JTAG-to-AXI bridge |

`build/` holds generated files (`build/gen/axidmazero_abi.h`,
`build/gen/axidmazero_abi.vh`, `build/gen/axidmazero_mover.vh`,
`build/gen/axidmazero_profiles.vh`). It is not tracked. Create it with
`python scripts/gen_abi.py`.
