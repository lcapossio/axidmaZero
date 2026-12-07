# Arty A7-100T: VexRiscv + axidmaZero + emacZero

The stage-1 system on the Arty A7-100T. It is the emacz_zephyr VexRiscv shell
with the AMD AXI DMA replaced by axidmaZero (queue 0 TX, queue 1 RX) in
front of emacZero (MII, the board's DP83848 PHY).

- `rtl/axidmaz_arty_eth.v`: the core and the MAC as one block design
  module. The MAC's `terror` drives the core's `s_axis_tuser`, so errored
  frames arrive as `BAD_FRAME`, and nothing is dropped between the MAC and
  the core. A global reset (`stream_rst`) also resets the MAC, so
  software reprograms the MAC afterwards. The co-simulation
  (`tests/cosim/cosim_emac_top.v`, `python scripts/run_cosim.py`) uses the
  same connection.
- `scripts/build_vex.tcl`: the block design (see its header for the
  address map and interrupt lines). It has the following blocks:
  - the VexRiscv-full CPU with a 32 KiB I-cache and a write-through D-cache;
  - a boot ROM at 0 that jumps to DDR at `0x9000_0000`;
  - a machine timer, a UART at 115200 baud, and an AXI INTC;
  - MIG DDR3;
  - fcapz JTAG-to-AXI, the host loader;
  - a GPIO that holds the CPU in reset until an image is loaded.
- `build.py`: generates the core parameters (the model's `STAGE1` build
  at 32-bit addresses, 100 MHz), runs gen_abi and lint, then Vivado.

```
python fpga/arty_a7_vex/build.py              # bitstream -> vivado/arty_a7_vex/
python fpga/arty_a7_vex/build.py --bd-only    # block design only
python scripts/build_fw.py                    # self-test firmware -> build/fw/arty_vex.bin
```

Needs Vivado and, for the firmware, a RISC-V GCC (`riscv64-unknown-elf-gcc`,
e.g. the one shipped with the AMD tools) in PATH. It also needs the `emacZero`
and `fcapz` submodules checked out.

## Jumbo DMA benchmark

The `--jumbo` build connects the DMA's TX and RX AXI4-Stream ports
directly. The DMA uses the Stage 2 jumbo profile, a 100 MHz clock and
the board's DDR3. The benchmark bypasses the 100 Mb/s Ethernet path.

```
python fpga/arty_a7_vex/build.py --jumbo
python scripts/build_fw.py --jumbo
python <emacz_zephyr>/scripts/program_fpga.py --shell vex --bit vivado/arty_a7_vex_jumbo/arty_a7_100t_axdz.bit
python <emacz_zephyr>/scripts/load_zephyr_bram.py --shell vex --file <absolute-path-to-build/fw/jumbo/arty_vex.bin>
```

Capture the USB UART at 115200 baud before loading the image. The
firmware prints nine `AXDZ JUMBO RESULT` records and `AXDZ JUMBO PASS`.
Each batch starts with 256 descriptors prepared in each direction.
The timed interval runs from the TX doorbell call to the observed
completion of each queue. After timing, firmware checks the CQ entries,
the complete RX payload and the guard bytes after each packet.

The 100 MHz jumbo build routed on the XC7A100T-1 with +0.055 ns setup
slack and +0.015 ns hold slack after post-route physical optimization
(Vivado 2025.2). The DMA uses 7,622 logic LUTs, 872 LUTRAMs, 9,523 FFs,
7.5 BRAM tiles and no DSPs in the integrated design.

## Lite core (`--lite`)

`build.py --lite` builds the same shell with the lite core in place of
the stage-1 core, into `vivado/arty_a7_vex_lite/`:

- `rtl/axidmaz_arty_eth_lite.v`: channel 0 TX, channel 1 RX, one
  interrupt (INTC input 2), and a 32-bit memory master. There is no
  global stream reset, so the MAC resets with the system only.
- The address map is unchanged.
- The parameters are `LiteParams(rx_drop=1)`: ring tier, 256 entries of
  64 bytes, 2 TX slots, a 32-word RX FIFO, and the RX drop facility.

Routed at 100 MHz (2026-11-18, Vivado's default implementation): WNS
+0.034 ns, WHS +0.012 ns. Resources:

| Block | LUT (logic + memory) | FF | BRAM tiles | DSP |
|---|---|---|---|---|
| axidmaz_lite_core | 1,314 (1,268 + 46) | 1,117 | 1 | 0 |
| eth_mac_sys (MII) | 2,523 (2,139 + 384) | 2,009 | 3.5 | 0 |
| VexRiscv-full | 1,913 | 1,486 | 15.5 | 4 |
| whole design | 21,710 (18,902 + 2,808) | 23,016 | 30 | 4 |

It runs Zephyr with the sample `sw/zephyr/samples/emaczero_lite`, which
builds emacz_zephyr's network test app against this module's drivers:

```
west build -b arty_a7_vex sw/zephyr/samples/emaczero_lite -d build/zephyr_emz_lite --   -DEMACZ_ZEPHYR_DIR=<emacz_zephyr checkout>
python sw/zephyr/samples/emaczero_lite/run_board.py --emacz-zephyr <emacz_zephyr checkout>   --shell vex --bit vivado/arty_a7_vex_lite/arty_a7_100t_axdz.bit   --image build/zephyr_emz_lite/zephyr/zephyr.bin --interface "<host NIC>" --board-ip <IPv4>   --rx-sweep 25,90
```

On the board it passes emacz_zephyr's suite (2026-11-10). The suite's
recovery step drives AXI DMA registers, so `run_board.py` runs
`run_fault_test.py` there instead. It now faults each channel, RX then
TX, with a bad descriptor and with a DECERR, and checks that the driver
recovers (`--shell vex` picks this design's DECERR address and emacZero
CSR base). The Arty pass above predates the TX injections: it ran the
RX faults only; the TX faults have run on the ZCU106 R5 shell
(`fpga/zcu106`). Throughput is in `docs/lite_os_drivers.md` section 4.

## Self-test firmware

`sw/baremetal/examples/arty_vex` links the bare-metal driver with the
VexRiscv port (`sw/baremetal/ports/vexriscv/axdz_vex_platform.h`):
- clean is an uncached read, which drains the write-through D-cache;
- invalidate is the core's line-invalidate instruction.

The test finds the DP83848 on MDIO and puts it in loopback at 100 Mb/s full
duplex. It sends 200 frames of 14 to 1514 bytes through queue 0, gets them
back on queue 1 and compares each one with what was sent, padding included.
It prints `AXDZ PASS` on the UART. Rings and buffers are in cached DDR.

The test resets the core first (a global reset, which also resets the
MAC), so it can be reloaded without reprogramming. It prints the PHY's
BMSR before loopback, and it keeps at most one RX ring of frames in
flight: a TX slot frees once its frame is on the wire, before the looped
copy is received, and an RX side out of buffers overflows the MAC's FIFO.

On the board (2026-11-21, loaded with emacz_zephyr's `program_fpga.py`
and `load_zephyr_bram.py --shell vex`, console on the Arty's USB UART):
`AXDZ PASS`, 200 frames each way with every byte checked and every MAC
error counter at 0, on 3 runs from a fresh programming and 1 reload. The
2026-11-18 failure (no frame back) did not reproduce on any build, this
one included; that day's cabling of the Arty's RJ45 is not known. The
earlier firmware, without the in-flight limit, could let TX run more
than a ring ahead: one 892-byte frame then overflowed the MAC's FIFO and
came back flagged `BAD_FRAME`, at the same frame on every run.

## Origin of the copied files

These files were copied from emacz_zephyr at commit `dd8a3bc`. The
generated VexRiscv RTL is covered by the [third-party notice](../../THIRD_PARTY_NOTICES.md).
Local changes are listed below.

| File here | emacz_zephyr source |
|---|---|
| `rtl/VexRiscvAxi4.v` | `hardware/rtl/vexriscv/VexRiscvAxi4.v` (generated) |
| `rtl/vexriscv_full_axi_wrapper.v` | `hardware/rtl/vexriscv/vexriscv_full_axi_wrapper.v` |
| `rtl/boot_bram_rv32.v` | `hardware/rtl/vexriscv/boot_bram_rv32.v` |
| `rtl/riscv_mtimer.v` | `hardware/rtl/vexriscv/riscv_mtimer.v` |
| `rtl/clock_root_100m.v` | `hardware/rtl/clock_root_100m.v` |
| `xdc/arty_a7_100t.xdc` | `hardware/xdc/arty_a7_100t_mbv.xdc` |
| `mig/arty_a7_100t_mig.prj` | `hardware/mig/arty_a7_100t_mig.prj` |
| `scripts/build_vex.tcl` | ported from `hardware/scripts/build_arty_a7_vex.py`: AMD AXI DMA, stream statistics and CPU liveness GPIOs removed |

The emacZero submodule is pinned to `ab5f217`, the same commit emacz_zephyr
uses.

## Resources and timing

Routed at 100 MHz (2026-11-18): xc7a100t-1, Vivado 2025.2, a single
100 MHz SoC clock, Vivado's default synthesis and implementation (no
directives; the emacz_zephyr Explore directives this build used before
are not needed). WNS +0.105 ns, WHS +0.014 ns.

| Block | LUT (logic + memory) | FF | BRAM tiles | DSP |
|---|---|---|---|---|
| axidmaz_core (STAGE1, 32-bit addresses, 64-bit counters) | 8,159 (7,271 + 888) | 9,393 | 4.5 | 0 |
| eth_mac_sys (MII) | 2,518 (2,134 + 384) | 2,009 | 3.5 | 0 |
| VexRiscv-full | 1,915 | 1,490 | 15.5 | 4 |
| whole design | 28,824 (25,176 + 3,648) | 31,580 | 33.5 | 4 |

The first routed build (2026-11-06) missed timing by 3.417 ns (about
74 MHz): combinational paths across the core's blocks, 32-bit sequence
arithmetic from `cq_pub` through `queue_csr` and `rx_sched` into
`rx_port` and `wr_mover`. The core's RX path was pipelined and narrowed
on 2026-11-07 and 2026-11-18, and the reset from `proc_sys_reset` is
registered inside `axidmaz_arty_eth`.
