# axidmaZero

Open-source, vendor-neutral packet DMA for FPGA designs. The Verilog
cores move packets between memory and AXI4-Stream sources and sinks,
with AXI4 memory access and AXI4-Lite control. Both cores work with
[emacZero](https://github.com/lcapossio/emacZero).

[User guide](docs/README.md) · [Quick start](#quick-start) ·
[Integration](#add-it-to-your-design) · [Board test](#build-from-source) ·
[License](#author-and-license)

## What's in the box

### Lite

A compact TX/RX DMA for the same single-buffer packet workloads as
AMD AXI DMA SG. The ring tier uses one descriptor per packet and writes
the result back in place. The direct tier submits one transfer per
channel through registers. Lite has a 32-bit memory port, 8- or 32-bit
AXI4-Stream, an RX error flag per packet from `TUSER`, an optional TX
`TUSER` error end per packet (`TX_USER`, such as a SpaceWire EEP), and
bare-metal, Zephyr, and Linux drivers. [Lite ABI](docs/abi_lite.md)

![Dark block diagram of Lite, with TX and RX channels sharing a 32-bit AXI master](docs/diagrams/lite.svg)

### Full

A configurable packet DMA for systems that need separate submission
and completion queues, multi-buffer TX gather, or per-queue recovery.
Profiles can add RX spill, data realignment, split descriptor and
payload AXI masters, and wide datapaths for jumbo frames. Full has
bare-metal and Zephyr queue drivers. [Full ABI](docs/abi.md)

![Dark block diagram of Full, with independent TX and RX queues and shared or split AXI movers](docs/diagrams/full.svg)

## Why axidmaZero

- **Portable RTL** uses standard AXI interfaces and no vendor IP in either core.
- **Packet-oriented operation** gives TX and RX independent lifecycle and
  recovery control. The ABIs define when descriptors and buffers can be
  reclaimed. [Architecture](docs/architecture.md)
- **Measured FPGA resources.** On the Arty A7-100T with Vivado 2025.2,
  Lite used 1,665 LUTs, 1,179 FFs, and one BRAM36 at 100 MHz. The 32-bit
  BRAM loopback sustained 1,934.90 Mb/s per direction in the 310-second
  mixed test with simultaneous TX/RX, 32-beat bursts, and backpressure.
  Full's tuned 32-bit SG profile with retained descriptors used 4,661 LUTs,
  4,452 FFs, and 3.5 BRAM tiles in a 125 MHz out-of-context route.
  [Throughput, routed resources, and timing](docs/performance.md)
- **Apache-2.0** RTL can be used in proprietary designs.

## Will it work on my board?

| Board | Exercised configurations |
|---|---|
| Arty A7-100T | Lite and Full BRAM loopback, bare-metal PHY loopback with Full, and Lite on Zephyr/VexRiscv. [Board tests](docs/testing.md#on-hardware-arty-a7-100t) · [VexRiscv system](fpga/arty_a7_vex/README.md) |
| DE25-Nano | Lite BRAM loopback on Agilex 5. [Board tests](docs/testing.md#lite-core-on-the-de25-nano-agilex-5) |
| ZCU106 | Lite with Zephyr on Cortex-R5 and Linux on the A53s, with 1000BASE-X network and fault-recovery tests. [Board system](fpga/zcu106/README.md) · [Driver results](docs/lite_os_drivers.md) |

Full packet DMA is implemented through stage 2. The
[staging plan](docs/architecture.md#15-staging) tracks the Full Linux
queue service and video frame transfers.

## Quick start

With Python 3.11 or newer, clone the project and run the ABI and model
checks. The runner also checks C headers when a compiler is available.

```sh
git clone https://github.com/lcapossio/axidmaZero.git
cd axidmaZero
python -m pip install -r requirements.txt
python scripts/run_tests.py --no-rtl
```

For the full regression, initialize the submodules, put Icarus Verilog
and Verilator on PATH, and run `python scripts/run_tests.py`.
[Requirements and test coverage](docs/testing.md)

## Add it to your design

Instantiate `axidmaz_lite_core` or `axidmaz_core`, connect the AXI memory
master and packet streams, and expose the AXI4-Lite registers to your
driver. Run `python scripts/gen_abi.py` and add `build/gen` to the
Verilog include path. The [integration guide](docs/integration.md)
covers core selection, port widths, driver setup, and reference designs.
Lite also comes as VHDL-2008 in [rtl/vhdl/](rtl/vhdl/), proven equivalent
to the Verilog ([VHDL translation](docs/testing.md#vhdl-translation-of-the-lite-core)).

## Build from source

For a Lite core bench on the Arty A7-100T, use Vivado and connect the
board to a running `hw_server` over USB-JTAG.

```sh
git submodule update --init emacZero fcapz
python fpga/arty_a7/build.py --only bit-lite
python fpga/arty_a7/hw_test_lite.py
```

See [board builds and tests](docs/testing.md#on-hardware-arty-a7-100t)
for the other core profiles, the DE25-Nano, and latency and soak tests.

## Project layout

| Path | Contents |
|---|---|
| [rtl/](rtl/) | Lite and Full cores, queues, and AXI movers; Lite in VHDL in [rtl/vhdl/](rtl/vhdl/) |
| [abi/](abi/) | Register, descriptor, and mover definitions |
| [fpga/](fpga/) | Board harnesses and reference systems |
| [sw/](sw/) | Bare-metal, Zephyr, and Linux drivers |
| [model/](model/) and [tests/](tests/) | Reference models, RTL tests, C-driver co-simulation, and QoR benches |

## Project links

- [User guide](docs/README.md) and [architecture](docs/architecture.md)
- [Benchmarks and resource usage](docs/performance.md)
- [Lite OS drivers](docs/lite_os_drivers.md) and [Full Zephyr queue service](sw/zephyr/README.md)
- [Contributing](CONTRIBUTING.md)

## Author and license

Leonardo Capossio · [bard0 design](https://www.bard0.com) · hello@bard0.com

Licensed under the [Apache License 2.0](LICENSE). The Linux kernel driver
files are dual-licensed `GPL-2.0-only OR Apache-2.0`. So
are the lite C driver and the headers it includes (`axidmazero_lite.c`,
`axidmazero_lite.h`, `axidmazero_err.h`, `axidmazero_platform.h` and the
generated `axidmazero_lite_abi.h`), so that the kernel providers can
build on them.

The Arty VexRiscv reference design includes generated RTL under the MIT
license. [Third-party notices](THIRD_PARTY_NOTICES.md)
