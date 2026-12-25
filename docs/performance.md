# Resource usage and performance

Per block, for the whole full core and for the lite core. Lite core
throughput on the ZCU106 under Linux, against the AMD AXI DMA, is in
[fpga/zcu106](../fpga/zcu106/README.md); under Zephyr in
[lite_os_drivers.md](lite_os_drivers.md) section 4.

Whole packet core (`rtl/axidmaz_core.v`, two queues;
`BuildParams.core_parameters()`):

| Build | Bus, `CAPS0` | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | 32-bit, none (ABI 0.5 optional facilities left out) | 4,347 | 740 | 5,675 | 2 | 125 MHz |
| Minimal, all ABI 0.4 facilities | 32-bit, `ABI04_OPTIONAL` | 5,136 | 826 | 6,554 | 2 | 126 MHz |
| Stage 1 | 64-bit, `RX_OFFSET`, `TX_SAF`, `COUNTERS`, `ABI04_OPTIONAL` | 7,423 | 834 | 9,376 | 5.5 | 126 MHz |

The ABI 0.5 optional facilities (watchdog, fault record, programmable
AXI attributes, runtime packet limit, TX metadata, epoch echo; abi.md
section 4) cost 786 LUT, 86 LUTRAM and 885 FF in the minimal build
(measured 2026-11-07, before the width reductions). Conditions as
below, clock constrained at 8.0 ns
(`python fpga/arty_a7/build.py --only ooc --top axidmaz_core`,
2026-11-18). All three meet 8 ns with Vivado's default synthesis and
implementation (no directives or strategies). The per-block tables below predate the 2026-11-07/08
resource work and are being refreshed.

The 2026-11-28 and 2026-11-29 runs use Vivado 2025.2 on the Arty A7-100T part at an
8 ns out-of-context constraint. The Stage 1 row is the baseline before
the scheduler and CSR timing changes.

| Build | Logic LUT | LUTRAM | FF | BRAM tiles | Setup slack | Estimated Fmax |
|---|---:|---:|---:|---:|---:|---:|
| Stage 1 baseline | 7,462 | 838 | 9,394 | 5 | -0.040 ns | 124.4 MHz |
| `stage2_jumbo` | 7,560 | 876 | 9,553 | 8 | +0.070 ns | 126.1 MHz |
| `stage2_windows` | 8,061 | 844 | 9,741 | 5 | -0.082 ns | 123.7 MHz |
| `stage2_nonhalt`, merged 64-bit | 7,339 | 838 | 9,389 | 5 | +0.142 ns | 127.3 MHz |
| `stage2_split`, 64-bit | 8,032 | 1,150 | 10,936 | 5 | +0.064 ns | 126.0 MHz |
| `stage2_512`, merged 512-bit | 11,106 | 1,520 | 14,355 | 16 | +0.047 ns | 125.7 MHz |
| Aligned TX gather, merged 64-bit | 7,427 | 960 | 9,596 | 5 | -0.010 ns | 124.8 MHz |
| `stage2_dre`, merged 64-bit | 7,870 | 960 | 9,647 | 5 | +0.078 ns | 126.2 MHz |
| Earlier `stage2_spill`, merged 64-bit | 8,150 | 966 | 9,731 | 5 | -0.278 ns | 120.8 MHz |
| Earlier `stage2_spill`, merged 64-bit, `--phys-opt` | 8,184 | 966 | 9,735 | 5 | +0.022 ns | 125.3 MHz |
| Previous `stage2_spill`, merged 64-bit, `--phys-opt` | 7,921 | 948 | 9,504 | 5 | +0.070 ns | 126.1 MHz |
| Prior `stage2_spill`, merged 64-bit, `--phys-opt` | 7,874 | 948 | 9,457 | 5 | +0.120 ns | 126.9 MHz |
| Current `stage2_spill`, merged 64-bit, `--phys-opt` | 7,770 | 948 | 9,251 | 5 | +0.029 ns | 125.5 MHz |

The current spill build uses narrower queue batch counts and aligned
address registers, bounded RX accounting and 4 KiB page state, and a
single occupancy count per FIFO. It meets 125 MHz with +0.015 ns hold slack.
Run `python fpga/arty_a7/build.py --only ooc --top axidmaz_core --profile stage2_spill --jobs 4 --phys-opt`.

The jumbo build sustains 1.000 byte per clock on each packet stream for
9,018-byte frames in bare-metal C-driver co-simulation with 32 cycles of
memory latency. The benchmark observed four outstanding AXI reads and
four writes. Run it with
`python scripts/run_cosim.py --variant core_jumbo --latency 32`.

With unaligned buffers and the same memory latency, the 64-bit
`stage2_dre` build sustains 0.984 TX and 1.000 RX stream bytes per
clock simultaneously for 1,514-byte packets. Run it with
`python scripts/run_cosim.py --variant core_dre --latency 32`.
The two gather builds use matching parameters apart from `CAPS0.DRE`.
Realignment adds 443 logic LUTs and 51 registers, with the same LUTRAM
and BRAM use. The DRE profile registers the RX FIFO output, adding one
cycle for the first beat of an empty FIFO and sustaining one beat per
cycle once data is available.

With RX spill enabled, simultaneous traffic sustained 0.997 RX stream
bytes per clock for 1,514-byte packets stored into two unaligned buffers
at 32 cycles of memory latency. Run the C-driver co-simulation with
`python scripts/run_cosim.py --variant core_spill --latency 32`.

## Queue-local RX recovery

The same C-driver suite injects an RX payload write error with TX active.
The driver measures from its first observation of RX FAULT to the first
verified packet after queue-local reset. It checks the error completion
and verifies TX payload and completion ordering through the recovery.
Both directions use 60-byte packets.

| Memory delay | RX recovery clocks | Unfaulted TX bytes/clock | TX bytes/clock during recovery |
|---:|---:|---:|---:|
| 0 | 374 | 0.984 | 0.984 |
| 32 | 1,918 | 0.334 | 0.275 |
| 64 | 3,116 | 0.169 | 0.135 |

The matching 64-bit split and merged profiles differ by 693 logic LUTs,
312 LUTRAMs and 1,547 FFs. Both use five BRAM tiles. The extra queue
movers are synthesized only when `CAPS0.SPLIT_MASTER` is set.
In a separate out-of-context comparison of the two-queue management
block, programmable IRQ routing adds eight logic LUTs and two FFs.
The 512-bit RX packer removed a segment-end clear that drove 512
registers. It adds 293 logic LUTs and meets the 125 MHz target with the
same LUTRAM, FF and BRAM counts as the previous packer.

## Full versus AMD AXI DMA and AXI MCDMA

The full-core profiles and AMD AXI DMA 7.1 run with 32-bit addresses,
32-bit AXI data, byte-wide packet streams, 16-beat maximum payload
bursts, one clock, and aligned buffers. Both have a separate descriptor
master. AMD exposes the two payload directions as separate AXI port
bundles and enables both DataMover store-and-forward options.
axidmaZero enables whole-packet TX store-and-forward. AMD's 11-bit
buffer length covers the Ethernet workload. axidmaZero supports 16 TX
segments, a 1,518-byte packet limit, and up to 1,024 entries per ring.
AMD links descriptors and writes their status in place. axidmaZero uses
separate submission and completion rings and a status record.
[AMD DataMover guide](https://docs.amd.com/r/en-US/pg022_axi_datamover/MM2S-Store-and-Forward)

AMD AXI MCDMA 1.2 is the comparison for Full as a queue-based packet DMA.
The test enables one TX and one RX channel, matching the implemented
Full core. MCDMA uses linked descriptors with in-place status updates
and supports up to 16 channels per direction. The MCDMA benchmark pauses
RX on descriptor starvation and checks its packet-drop counter.
[AMD AXI MCDMA guide](https://docs.amd.com/r/en-US/pg288-axi-mcdma/Feature-Summary)

Routed core resources at 125 MHz on the Arty A7-100T
(`xc7a100tcsg324-1`, Vivado 2025.2, default place and route).

| Core | Logic LUT | Memory LUT | FF | BRAM tiles | Setup slack | Hold slack | Est. Fmax |
|---|---:|---:|---:|---:|---:|---:|---:|
| AMD AXI DMA 7.1 | 1,621 | 114 | 3,342 | 2 | +1.927 ns | +0.050 ns | 187.5 MHz |
| AMD AXI MCDMA 1.2, one channel per direction | 2,481 | 202 | 4,723 | 4 | +0.800 ns | +0.052 ns | 168.6 MHz |
| `stage2_sg_32` | 7,683 | 1,250 | 10,651 | 2.5 | +0.026 ns | +0.027 ns | 129.9 MHz |
| `stage2_sg_32_compact` | 5,669 | 970 | 7,186 | 2.5 | +0.149 ns | +0.027 ns | 141.7 MHz |
| `stage2_sg_32_tuned`, original | 5,663 | 970 | 7,192 | 3 | +0.150 ns | +0.015 ns | 136.9 MHz |
| `stage2_sg_32_tuned`, prior | 5,104 | 780 | 5,999 | 3 | +0.153 ns | +0.028 ns | 137.0 MHz |
| `stage2_sg_32_tuned`, before descriptor sharing | 4,583 | 754 | 5,148 | 3 | +0.112 ns | +0.028 ns | — |
| `stage2_sg_32_tuned`, shared descriptors | 4,654 | 658 | 4,978 | 4 | +0.118 ns | +0.026 ns | — |
| `stage2_sg_32_tuned`, shared queue control | 4,248 | 632 | 4,790 | 4 | +0.286 ns | +0.014 ns | — |
| `stage2_sg_32_tuned`, retained descriptor records | 4,111 | 550 | 4,452 | 3.5 | +0.514 ns | +0.026 ns | 133.6 MHz |

Memory LUTs include shift-register LUTs.

The original sweep also tested 7.0, 6.0 and 5.5 ns. AXI DMA closed at
5.5 ns (181.8 MHz), and AXI MCDMA closed at 6.0 ns (166.7 MHz). The
pre-sharing tuned Full profile closed at 7.5 ns (133.3 MHz) in the default
flow with +0.085 ns setup and +0.028 ns hold slack. The original tuned profile missed
that target by 0.051 ns. The Fmax estimates use `1000 / (period - WNS)`
from the default sweeps, with period and slack in ns.
The AMD synthesis uses its generated IP constraints. Both cores use
the same clock constraints during routing.

The pre-sharing Full build's 7.0 ns aggressive route missed setup by
0.129 ns. Checking that same routed checkpoint at 7.15 ns (139.9 MHz)
met setup and hold with +0.021 ns and +0.027 ns slack, respectively.
This run used `phys_opt_design -directive AggressiveExplore` before
`route_design -directive AggressiveExplore`.

The shared descriptor implementation saves 25 total LUTs and 170 FFs at
125 MHz and adds one BRAM tile. Its default 133.3 MHz route uses 5,349 LUTs
and meets setup and hold with +0.141 ns and +0.028 ns slack. The aggressive
flow above meets 142.9 MHz with +0.012 ns setup and +0.039 ns hold slack,
using 5,460 LUTs, 4,978 FFs, and four BRAM tiles. A registered-head prototype
reduced the 125 MHz build to 5,174 LUTs and missed setup at the pre-sharing
139.9 MHz clock. The selected store forwards the RAM response to the queue
whose head it refills.

Sharing the queue address readback and doorbell legality check,
simplifying the packet and SQ retirement counters, and using four TX
buffer packet slots brings Full to 4,880 LUTs at 125 MHz. This saves
432 LUTs and 188 FFs from the shared descriptor build. The default
133.3 MHz route uses 4,895 LUTs and meets setup and hold with +0.239 ns
and +0.026 ns slack. The 142.9 MHz aggressive route uses 4,976 LUTs and
4,791 FFs. It meets timing with 0.000 ns setup and +0.016 ns hold slack.
At 125 MHz the measured LUT gap to MCDMA falls from 2,629 to 2,197.

The retained-record implementation writes validated SQ fields directly to
the TX and RX scheduler rings. The serial CQ writer reads cookies from a
shared RAM, and the queue management logic scans its existing address
readback RAM for `CONFIGURE` validation. This adds clocks to `CONFIGURE`
while keeping all 36 measured scatter-gather results identical across the
normal and single-buffer fixtures.

At 125 MHz this build uses 4,661 LUTs and 4,452 FFs. This saves 219 LUTs,
338 FFs, and half a BRAM tile from the shared queue control build. The
default 133.3 MHz route uses 4,683 LUTs with +0.105 ns setup and +0.069 ns
hold slack. The 142.9 MHz aggressive route uses 4,729 LUTs and 4,454 FFs
with +0.021 ns setup and +0.026 ns hold slack. The remaining LUT difference
from the 125 MHz MCDMA build is 1,978.

With physical optimization, the prior tuned Full profile closes at
7.0 ns (142.9 MHz) with +0.008 ns setup and +0.028 ns hold slack. The route
uses 5,212 logic LUTs, 780 memory LUTs, 6,000 FFs and three BRAM tiles. The
Vivado flow uses `opt_design`, `place_design`, `phys_opt_design -directive AggressiveExplore`,
`route_design -directive Explore`, and `phys_opt_design -directive Explore`
after routing. The 7.0 ns runs with only pre-route physical optimization
miss setup by 0.035 ns for the prior profile and 0.204 ns for the original
profile.

The common XSim test gives the two cores the same memory service of one
32-bit read beat and one 32-bit write beat per clock. The added delay
applies to the first beat of each read burst and to each write response.
The test posts up to 28 descriptors per direction in 32-entry rings,
polls every 100 clocks, and measures over a common 48,000-clock window
after warm-up. Every packet crosses four noncontiguous buffers. The
test checks TX payload,
`TKEEP` and `TLAST`, RX data and guard bytes, per-buffer lengths and
frame boundaries, and all posted descriptor completions.

Payload bytes per clock with both directions active, in TX / RX order.

| Packet | Memory delay | AMD AXI DMA 7.1 | AMD AXI MCDMA 1.2 | Full `stage2_sg_32` | Full tuned, prior | Full tuned, current |
|---|---:|---:|---:|---:|---:|---:|
| 1,514 B | 0 | 1.000 / 0.974 | 1.000 / 0.936 | 0.999 / 0.997 | 0.999 / 0.997 | 0.999 / 0.997 |
| 1,514 B | 32 | 1.000 / 0.974 | 1.000 / 0.936 | 0.675 / 0.997 | 0.999 / 0.997 | 0.999 / 0.997 |
| 1,514 B | 64 | 1.000 / 0.974 | 1.000 / 0.936 | 0.505 / 0.747 | 0.999 / 0.997 | 0.999 / 0.997 |
| 60 B | 0 | 0.397 / 0.398 | 0.375 / 0.375 | 0.508 / 0.493 | 0.558 / 0.557 | 0.571 / 0.568 |
| 60 B | 32 | 0.148 / 0.148 | 0.144 / 0.144 | 0.202 / 0.201 | 0.231 / 0.234 | 0.234 / 0.233 |
| 60 B | 64 | 0.090 / 0.090 | 0.089 / 0.089 | 0.122 / 0.125 | 0.141 / 0.148 | 0.138 / 0.152 |

`stage2_sg_32` retains the full optional management facilities from
`stage2_spill` apart from realignment and RX offset. `stage2_sg_32_compact`
omits optional management facilities and uses smaller internal queues.
`stage2_sg_32_tuned` adds two outstanding payload bursts per direction
and enough TX storage to fill one 1,514-byte packet while transmitting
another. Its four TX buffer packet slots allow multiple short packets
to be in the buffer. Its descriptor master transfers aligned 32-byte
records directly, with one in-flight burst in each direction. TX and RX share the SQ
assembler and validator and the CQ/status formatter. One BRAM holds the
validated SQ addresses and cookies in separate queue partitions. Each
queue retains its own sequence numbers, credits, faults and reset.
Software uses the same ABI 0.5 rings and status records. The 60-byte test
stresses descriptor service with four buffers per packet.
All 18 shared-descriptor cases pass with the same transferred bytes and
completion counts as before descriptor sharing. The shared queue control
build matches those results exactly. It also passed all 18 single-buffer
cases. Seventeen match exactly. With 60-byte duplex packets and 32 clocks
of memory delay, throughput rises from 0.782 / 0.782 to 0.794 / 0.790
TX / RX bytes per clock.

Run `python tests/qor/run_sg.py amd`,
`python tests/qor/run_sg.py mcdma`, and
`python tests/qor/run_sg.py stage2_sg_32_tuned` to reproduce the XSim
results, including TX-only and RX-only cases. Run place and route with
`vivado -mode batch -source tests/qor/sg_ooc_amd.tcl -tclargs build/sg_qor/amd 4 8 7 6 5.5`
for AXI DMA, `vivado -mode batch -source tests/qor/sg_ooc_amd.tcl -tclargs build/mcdma_compare/mcdma_ooc 4 -mcdma 8 7 6 5.5`
for AXI MCDMA, and
`python fpga/arty_a7/build.py --only ooc --top axidmaz_core --profile stage2_sg_32_tuned --sweep 8,7.5,7 --jobs 2`
for the default Full sweep.

Reproduce the current Full 142.9 MHz route with Vivado 2025.2.

```sh
python fpga/arty_a7/build.py --only ooc --top axidmaz_core --profile stage2_sg_32_tuned --period 7 --jobs 4 --ooc-flow aggressive
```

The aggressive flow synthesizes with four threads in this command, then
implements the checkpoint with two and uses `AggressiveExplore` for both
pre-route physical optimization and routing. Reports are under
`vivado/arty_a7/aggressive/ooc/`. Select `--ooc-flow explore-post` for the
earlier recipe that uses `Explore` for routing and post-route physical
optimization.

## Lite core

### Lite AXI4-Stream width on Arty A7-100T, 2026-12-06

Both images use the same Lite RTL at 100 MHz with a 32-bit AXI4
memory port and separate descriptor and payload BRAM banks. The test
recycles a 64-entry ring of single-buffer descriptors per direction.
Both builds use 16-byte descriptors, two TX slots, bursts of up to
16 beats, and up to four outstanding bursts. The BRAM contents, frame
sequence, and seeded memory backpressure generator are identical. The 8-bit image uses Lite ABI
0.6, and the 32-bit image uses Lite ABI 0.7 and checks TKEEP on each beat.

Payload throughput in Mb/s per direction with TX and RX active together.

| Workload | Duration | 8-bit stream | 32-bit stream | Speedup |
|---|---:|---:|---:|---:|
| 60-byte frames | 5 s | 722.48 | 1,666.85 | 2.31× |
| 1,514-byte frames | 5 s | 792.48 | 2,462.65 | 3.11× |
| Mixed frames with memory backpressure | 310 s | 781.78 | 1,588.70 | 2.03× |

The mixed workload cycled through 16 frame lengths from 1 to 1,518 bytes.
The 8-bit and 32-bit images verified 91,332,544 and 185,603,136 frames,
respectively. Both passed the payload, descriptor-completion, and
buffer-guard checks.

Routed utilization of the programmed images in Vivado 2025.2. LUTs
include LUTRAM and shift-register LUTs. The fixture includes the BRAM
banks, JTAG bridge, traffic generator, checker, and board glue.

| Stream width | Scope | LUTs | FFs | RAMB36 | RAMB18 |
|---|---|---:|---:|---:|---:|
| 8-bit | DMA core | 1,619 | 1,151 | 1 | 0 |
| 8-bit | Test fixture | 1,782 | 2,188 | 49 | 0 |
| 8-bit | Total | 3,401 | 3,339 | 50 | 0 |
| 32-bit | DMA core | 1,572 | 1,117 | 1 | 0 |
| 32-bit | Test fixture | 1,764 | 2,186 | 49 | 0 |
| 32-bit | Total | 3,336 | 3,303 | 50 | 0 |

Both images met timing with a 10 ns system-clock constraint.

| Stream width | System-clock setup slack | System-clock hold slack |
|---|---:|---:|
| 8-bit | +0.774 ns | +0.076 ns |
| 32-bit | +0.841 ns | +0.043 ns |

### Lite versus AMD AXI DMA SG

#### Arty A7-100T hardware, 2026-12-06

Both cores ran at 100 MHz on the same Arty A7-100T with 32-bit AXI memory
ports, a byte-wide stream loopback, and separate descriptor and payload
BRAM banks. Each direction recycled a 64-entry ring in 64-descriptor
batches with one buffer per frame. Lite used 16-byte descriptors and up
to four outstanding AXI bursts. The test includes each core's native ring
recycling. AMD's separate AXI ports can overlap descriptor and payload
traffic. Lite accesses both banks through its merged AXI master.

Payload throughput in Mb/s per direction with TX and RX active together.

| Workload | Duration | axidmaZero Lite | AMD AXI DMA 7.1 SG | Lite change |
|---|---:|---:|---:|---:|
| 60-byte frames | 5 s | 722.48 | 655.01 | +10.30% |
| 1,514-byte frames | 5 s | 792.48 | 792.65 | −0.02% |
| Mixed frames with memory backpressure | 310 s | 781.78 | 755.31 | +3.50% |

The mixed workload cycled through 16 frame lengths from 1 to 1,518 bytes
using the same seeded memory backpressure pattern on both builds. Lite
checked 91,332,544 frames and AMD checked 88,239,936. Both passed the
descriptor-completion, payload, and buffer-guard checks.

Routed utilization for the programmed images. LUT counts include
LUTRAM and shift-register LUTs. All BRAMs in these images are 36 Kb blocks.

| Build | Scope | LUTs | FFs | BRAMs |
|---|---|---:|---:|---:|
| Lite | DMA core | 1,618 | 1,151 | 1 |
| Lite | Test fixture | 1,778 | 2,188 | 49 |
| Lite | Total | 3,396 | 3,339 | 50 |
| AMD | DMA core | 1,720 | 3,311 | 2 |
| AMD | Test fixture | 1,820 | 2,153 | 49 |
| AMD | Total | 3,540 | 5,464 | 51 |

The fixture includes the BRAM banks, JTAG bridge, stress driver and
checker, and board glue. Both builds met all timing constraints. At
100 MHz, the routed system-clock setup and hold slack were +0.689 ns and
+0.054 ns for Lite and +1.098 ns and +0.012 ns for AMD.

#### 32-bit streams on Arty A7-100T, 2026-12-06

Lite and AMD AXI DMA 7.1 SG used 32-bit AXI4-Stream and 32-bit AXI4 memory
ports at 100 MHz. Both used the same payload and descriptor BRAM setup,
identical frame sequences and seeded memory backpressure, and recycled
64 single-buffer descriptors per direction. The fixture checked TKEEP
on every accepted stream beat. Each core used its native descriptor
format and ring recycling. Lite shares one AXI master for descriptors
and payload. AMD uses separate AXI ports. AMD's data realignment and
status/control stream were disabled.

Payload throughput in Mb/s per direction with TX and RX active together.

| Workload | Duration | axidmaZero Lite | AMD AXI DMA 7.1 SG | Lite change |
|---|---:|---:|---:|---:|
| 60-byte frames | 5 s | 1,666.85 | 1,206.60 | +38.14% |
| 1,514-byte frames | 5 s | 2,462.65 | 2,795.41 | -11.90% |
| Mixed frames with memory backpressure | 310 s | 1,588.70 | 1,876.64 | -15.34% |

During the 60-byte run, Lite's TX stream was backpressured for
12.6% of clock cycles. AMD's TX stream was backpressured for
50.8%.

In the 310-second mixed run, Lite verified 185,603,136 frames and
AMD verified 219,241,664. Both passed payload, descriptor-completion,
and buffer-guard checks.

Routed utilization for the programmed images in Vivado 2025.2. LUT
counts include LUTRAM and shift-register LUTs. The fixture includes the
BRAM banks, JTAG bridge, traffic generator, checker, and board logic.

| Build | Scope | LUTs | FFs | RAMB36 | RAMB18 |
|---|---|---:|---:|---:|---:|
| Lite | DMA core | 1,572 | 1,117 | 1 | 0 |
| Lite | Test fixture | 1,764 | 2,186 | 49 | 0 |
| Lite | Total | 3,336 | 3,303 | 50 | 0 |
| AMD | DMA core | 1,780 | 3,435 | 2 | 0 |
| AMD | Test fixture | 1,818 | 2,151 | 49 | 0 |
| AMD | Total | 3,598 | 5,586 | 51 | 0 |

Both builds met all timing constraints. The 100 MHz system-clock slack
comes from post-route timing.

| Build | Setup slack | Hold slack |
|---|---:|---:|
| Lite | +0.841 ns | +0.043 ns |
| AMD | +1.015 ns | +0.021 ns |

##### Lite write-burst tuning

The original 32-bit Lite image spent most of its extra clocks on RX
backpressure for large frames. In the mixed workload, most of the
difference occurred when TX offered no beat. These are hardware cycles
per frame, with accepted beats excluded from the two columns.

| Workload | Core | TX valid and RX stalled | No TX valid |
|---|---|---:|---:|
| 1,514 bytes | Original Lite | 93.61 | 19.22 |
| 1,514 bytes | AMD AXI DMA SG | 46.88 | 7.41 |
| 1,514 bytes | Tuned Lite | 16.69 | 35.25 |
| Mixed | Original Lite | 39.55 | 44.10 |
| Mixed | AMD AXI DMA SG | 36.88 | 21.14 |
| Mixed | Tuned Lite | 21.01 | 52.97 |

Lite's pipelined RX writer now advances after the address and final
data beat have both transferred. Write responses still retire in order,
and RESULT waits for the payload responses. The tuned image also sets
`MAX_BURST=32` and `RX_FIFO_WORDS=64`, compared with 16 and 32 in the
original Lite image. It keeps four outstanding bursts, the same 32-bit
AXI4-Stream, 32-bit memory port, and identical board fixture. The AMD
reference retains the 16-beat burst limit from the original comparison.
With both settings held at 16 and 32, respectively, throughput in the
accelerated fixture simulation rose from 1,666.88 to 1,773.70 Mb/s for
60-byte frames, from 2,462.69 to 2,594.49 Mb/s for 1,514-byte
frames, and from 1,587.80 to 1,623.75 Mb/s on mixed frames. The
32-beat profile reached 1,821.04, 2,810.71, and 1,687.18 Mb/s in
those workloads. On the benchmark's large-frame buffer addresses, the wider
burst limit reduced payload write bursts per frame from 25 to 13.

Payload Mb/s per direction, with simultaneous TX and RX at 100 MHz.

| Workload | Original Lite | Tuned Lite | AMD AXI DMA SG | Tuned Lite vs. AMD |
|---|---:|---:|---:|---:|
| 60-byte frames | 1,666.85 | 1,820.98 | 1,206.60 | +50.92% |
| 1,514-byte frames | 2,462.65 | 2,810.62 | 2,795.41 | +0.54% |
| Mixed frames | 1,588.70 | 1,686.33 | 1,876.64 | -10.14% |

Tuned Lite verified 197,008,832 frames per direction in the 310-second
mixed run and passed payload, descriptor-completion and buffer-guard checks. In cycle
simulation of this configuration, about two-thirds of the mixed TX
idle time occurred while the next packet's payload reads were in
flight. Lite still buffers each complete TX packet before sending it.

Routed resource columns give LUTs / flip-flops / RAMB36 blocks. Vivado
mapped the same fixture RTL differently in the two Lite builds. Timing
is system-clock slack at 100 MHz.

| Build | DMA core | Test fixture | Setup slack | Hold slack |
|---|---:|---:|---:|---:|
| Original Lite | 1,572 / 1,117 / 1 | 1,764 / 2,186 / 49 | +0.841 ns | +0.043 ns |
| Tuned Lite | 1,629 / 1,125 / 1 | 1,740 / 2,186 / 49 | +1.012 ns | +0.061 ns |
| AMD AXI DMA SG | 1,780 / 3,435 / 2 | 1,818 / 2,151 / 49 | +1.015 ns | +0.021 ns |

For paths with both endpoints inside the DMA hierarchy, worst setup
slack improved from +1.023 ns to +1.332 ns and worst hold slack improved
from +0.055 ns to +0.061 ns.

##### Lite packet prefetch tuning

`PACKET_PREFETCH=1` packs TX packets into the existing packet RAM and
reserves space as each payload read burst is issued. Short packets
leave room to start fetching subsequent long packets. TX still checks
all payload read responses before sending a packet. RX prefetches up to
eight descriptors and reports a prefetched error in ring order after
earlier packets retire.

Both Lite builds used 32-bit streams, a 32-bit memory port, 32-beat
bursts, a 64-word RX FIFO, and four outstanding bursts. All builds ran
on the same BRAM fixture at 100 MHz with simultaneous TX and RX.

| Workload | RX-tuned Lite | Prefetch Lite | AMD AXI DMA SG | Prefetch Lite vs. AMD |
|---|---:|---:|---:|---:|
| 60-byte frames | 1,820.98 | 1,824.23 | 1,206.60 | +51.19% |
| 1,514-byte frames | 2,810.62 | 2,810.01 | 2,795.41 | +0.52% |
| Mixed frames with backpressure | 1,686.33 | 1,934.90 | 1,876.64 | +3.10% |

Rates are payload Mb/s per direction. The AMD column uses 16-beat
bursts. The mixed run lasted 310 seconds and verified 226,048,512 frames
per direction for the prefetch image. The payload, descriptor-completion,
and buffer-guard checks passed.

Routed resources give LUTs / flip-flops / RAMB36 blocks. Timing is
system-clock slack at 100 MHz. The prefetch image used Vivado's Explore
placement and routing directives and AggressiveExplore physical
optimization. The RX-tuned Lite and AMD images used Vivado's default
placement, physical optimization, and routing directives.

| Build | DMA core | Test fixture | Setup slack | Hold slack |
|---|---:|---:|---:|---:|
| RX-tuned Lite | 1,629 / 1,125 / 1 | 1,740 / 2,186 / 49 | +1.012 ns | +0.061 ns |
| Prefetch Lite | 1,665 / 1,179 / 1 | 1,744 / 2,186 / 49 | +0.866 ns | +0.051 ns |
| AMD AXI DMA SG | 1,780 / 3,435 / 2 | 1,818 / 2,151 / 49 | +1.015 ns | +0.021 ns |

Core-internal setup slack was +1.332 ns for RX-tuned Lite and +1.658 ns
for Prefetch Lite. The prefetch image's worst system-clock setup path
is inside the test fixture.

##### Matched 32-beat mixed run on Arty A7-100T, 2026-12-06

Prefetch Lite and AMD AXI DMA 7.1 SG used a 32-beat maximum for payload
reads and writes. Both ran at 100 MHz with 32-bit AXI4-Stream and memory
ports, the same descriptor and payload BRAM fixture, and the same mixed
frame sequence and seeded memory backpressure. The runs lasted 310 seconds
with TX and RX active together. Both passed the payload,
descriptor-completion, and buffer-guard checks.

| Build | Payload Mb/s per direction | Frames per direction |
|---|---:|---:|
| Prefetch Lite, 32 beats | 1,934.90 | 226,048,512 |
| AMD AXI DMA SG, 32 beats | 1,940.66 | 226,721,472 |
| AMD AXI DMA SG, 16 beats (reference) | 1,876.64 | 219,241,664 |

The 32-beat AMD build gained 3.41% over the 16-beat AMD build and
finished 5.76 Mb/s per direction (0.30%) ahead of Prefetch Lite.

Utilization covers the DMA core hierarchy. Timing is post-route
system-clock slack for the complete programmed image at 100 MHz. Both
32-beat builds met timing in Vivado 2025.2.

| Build | Core LUTs | Core FFs | Core RAMB36 | Core RAMB18 | Setup slack | Hold slack |
|---|---:|---:|---:|---:|---:|---:|
| Prefetch Lite, 32 beats | 1,665 | 1,179 | 1 | 0 | +0.866 ns | +0.051 ns |
| AMD AXI DMA SG, 32 beats | 1,802 | 3,453 | 2 | 0 | +0.821 ns | +0.024 ns |

[Reproduce the Arty benchmark](../fpga/arty_a7/sg_benchmark/README.md).

#### XSim throughput and out-of-context timing

Lite's ring tier and AXI DMA 7.1 run the same single-buffer XSim test,
with the same AXI widths, burst limit, memory service, 32-entry rings,
and at most 28 descriptors posted per direction. The Lite profile uses
four outstanding bursts and a merged AXI master. AMD uses separate
descriptor, TX payload, and RX payload ports subject to the same total
memory bandwidth. The same scoreboard checks payload, packet boundaries,
and descriptor completion on each core.

Resources at 125 MHz on the Arty A7-100T. Estimated Fmax is the best
setup-derived result across the 8.0, 7.0, 6.0, and 5.5 ns routes.

| Core | Logic LUT | Memory LUT | FF | BRAM tiles | Highest passing target | Est. Fmax |
|---|---:|---:|---:|---:|---:|---:|
| Lite `lite_ring32_o4`, previous | 1,498 | 50 | 1,133 | 1 | 166.7 MHz | 172.4 MHz |
| Lite `lite_ring32_o4`, current | 1,539 | 46 | 1,154 | 1 | 166.7 MHz | 177.9 MHz |
| AMD AXI DMA 7.1 SG | 1,621 | 114 | 3,342 | 2 | 181.8 MHz | 187.5 MHz |

Payload bytes per clock with both directions active, in TX / RX order.

| Packet | Memory delay | Lite ring, previous | Lite ring, current | AMD AXI DMA 7.1 SG |
|---|---:|---:|---:|---:|
| 1,514 B | 0 | 0.989 / 0.989 | 0.998 / 1.000 | 1.000 / 0.994 |
| 1,514 B | 32 | 0.989 / 0.989 | 0.997 / 1.000 | 1.000 / 0.994 |
| 1,514 B | 64 | 0.989 / 0.989 | 0.997 / 1.000 | 1.000 / 0.994 |
| 60 B | 0 | 0.769 / 0.769 | 0.941 / 1.000 | 1.000 / 0.857 |
| 60 B | 32 | 0.769 / 0.769 | 0.941 / 1.000 | 0.572 / 0.572 |
| 60 B | 64 | 0.765 / 0.730 | 0.760 / 0.760 | 0.355 / 0.355 |

The current Lite ring can accept the next RX packet while finishing the
previous packet's writes. TX can start the next descriptor once the result
write's address and data are accepted. Each descriptor still completes only
after its own write response.
The 6.0 ns route has +0.056 ns setup slack and +0.099 ns hold slack.

Run `python tests/qor/run_sg.py lite` and `python tests/qor/run_sg.py amd --segments 1`
to reproduce the XSim comparisons. The matching Lite OOC profile is
`lite_ring32_o4`. The ZCU106 Linux comparison includes separate real
network measurements. [Board results](../fpga/zcu106/README.md#interrupt-moderation-2026-11-13)

### Other Lite profiles

Lite core (`rtl/axidmaz_lite_core.v`, docs/abi_lite.md: one TX and one
RX channel, 32-bit memory master, byte-wide streams;
`LiteParams.rtl_parameters()`), default builds unless the row says otherwise (`MAX_LEN` 1518,
`RX_CAP_MAX` 2048, `MAX_BURST` 16, RX FIFO 32 words, no `RX_DROP`):

| Build | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|
| Ring tier (256-entry rings, 64-byte slots, 2 TX slots) | 1,261 | 46 | 1,050 | 1 | 181 MHz |
| Ring tier, RX FIFO 16 words | 1,260 | 46 | 1,047 | 1 | 186 MHz |
| Ring tier, 2 AXI bursts in flight (`OUTSTANDING` 2) | 1,482 | 52 | 1,106 | 1 | 182 MHz |
| Ring tier, 4 AXI bursts in flight (`OUTSTANDING` 4) | 1,500 | 52 | 1,136 | 1 | 180 MHz |
| Direct tier (register submission, 1 TX slot) | 1,067 | 40 | 1,046 | 0.5 | 183 MHz |
| AMD AXI DMA 7.1, emacZero's configuration (below) | 1,655 | 119 | 3,427 | 2 | 173 MHz |
| AMD AXI DMA 7.1, the same in direct mode (no scatter-gather) | 1,131 | 98 | 1,773 | 2 | 176 MHz |

`ADDR_BITS` above 32 (one `ADDR_HI` window per channel, ABI 0.9), measured
against the same day's 32-bit build by the same method (2026-12-22, OOC
profiles `lite_ring_a40`, `lite_ring_a64` and `lite_direct_a64`):

| Build | LUT | FF | Fmax |
|---|---|---|---|
| Ring tier, `ADDR_BITS` 32 (default) | 1,279 | 1,011 | 179 MHz |
| Ring tier, `ADDR_BITS` 40 | 1,306 | 1,027 | |
| Ring tier, `ADDR_BITS` 64 | 1,382 | 1,075 | 188 MHz |
| Direct tier, `ADDR_BITS` 32 (default) | 1,086 | 1,026 | 189 MHz |
| Direct tier, `ADDR_BITS` 40 | 1,088 | 1,041 | |
| Direct tier, `ADDR_BITS` 64 | 1,170 | 1,090 | 189 MHz |

The 32-bit rows are identical, post-route, to the core built before
`ADDR_BITS` existed. The Fmax differences are within placement noise.

Conditions as below. Resources with the clock constrained at 8.0 ns
(`python fpga/arty_a7/build.py --only ooc --top axidmaz_lite_core`,
2026-11-20). Fmax is the best of three runs constrained at 5.0, 5.5 and
6.0 ns, 1000 / (period - WNS) for each
(`build.py --only ooc --top axidmaz_lite_core --sweep 5.0,5.5,6.0`;
the AMD rows by the same method on the same flow). A run at 8.0 ns
understates Fmax for both cores, since Vivado stops optimising once a
path meets the constraint (the 8.0 ns runs give 134 to 147 MHz for the
lite builds and 152 for AMD's scatter-gather build); across periods one build moves by 5 to
15 MHz with placement alone, so differences of that size are noise.
Before 2026-11-20 the ring tier reached 141 MHz (143 with `OUTSTANDING`
2) and the direct tier 169 by this method, against AMD's 173 and 176: the limits were the PROD
legality check (three carry chains in a row), the channel reset decoded
from the CSR write address and data (fanout about 490), the interrupt
moderation compares behind their counter increments, and the TX
admission arithmetic for `OUTSTANDING` above 1. Those are now two
parallel subtractions, a RESET command predecoded a clock early at CSR
capture, compares made on both candidate counts, and admission values
registered on R_VAL's settling clock, with the same clock cycles at every
pin (checked in co-simulation against the previous RTL clock by clock:
every handshake and the IRQ on every clock, payloads while valid).
The CSR slave also lost its separate 52-bit holding bank (about 48
flip-flops). The default RX FIFO holds two bursts (`2 * MAX_BURST`),
with which the ring tier receives back-to-back 1,514-byte frames at
gigabit line rate in co-simulation (the direct tier, one slot and a
software round trip per packet, is not a gigabit configuration). The 16-word row, one burst and the default until
2026-11-13, stalls RX capture at each burst start: 0.947 bytes per clock
against 0.990, where gigabit needs 0.984 (measured at `MAX_BURST` 16).
Before 2026-11-12 the RX byte count's compare and increment waited on
TREADY, which made it the core's critical path: the ring tier reached
127 MHz and the 32-word build missed 8.0 ns by 0.016 ns. Now they use
registers only, as do the interrupt moderation compares, which waited on
the CSR write decode.

`OUTSTANDING` above 1 overlaps the memory round trips: the next payload
burst is requested before the previous one completes, TX fetches the
next descriptor ahead of the current payload (so it returns first) and
reads the next packet's payload while the previous one's still arrives,
it does not wait for RESULT responses before the next packet, and RX admits the next packet
while the previous one's writes complete. Co-simulation, bytes per
clock with every read burst and write response delayed 64 clocks (TX /
RX; gigabit needs 0.984 at 1,514 bytes, 0.714 at 60):

| Build | 1,514 B | 60 B | 60 B, both at once |
|---|---|---|---|
| Ring tier, default (1 in flight) | 0.725 / 0.738 | 0.320 / 0.400 | 0.213 / 0.306 |
| Ring tier, `OUTSTANDING` 2 | 0.997 / 0.990 | 0.585 / 0.728 | 0.457 / 0.567 |
| Ring tier, `OUTSTANDING` 4 | 0.997 / 0.990 | 0.821 / 0.728 | 0.818 / 0.727 |
| AMD AXI DMA 7.1, scatter-gather (xsim, the same memory model) | 1.000 / 0.997 | 0.712 / 0.694 | 0.362 / 0.362 |

`OUTSTANDING` 4 passes the Arty hardware test at 125 MHz, and the
harness memory reproduces this latency model on the board: 0.828 bytes
per clock for 60-byte TX, the same clock counts as in simulation
("Lite core on the board", 2026-11-19). With no added latency all lite builds give the default's figures (0.997
/ 0.990 at 1,514 bytes); at 32 clocks `OUTSTANDING` 4 keeps 1,514-byte
frames at line rate and 60-byte ones at 0.923 / 0.759
(`python scripts/run_cosim.py --variant lite_o4 --latency 32`). The AMD row is the same flow (out of context, xc7a100t-1,
Vivado 2025.2, 8.0 ns, 2026-11-09) on the IP as the emacz_zephyr ZCU106
design builds it: scatter-gather, no status/control stream, 16-bit
length, 32-bit addresses and memory data, 8-bit streams, no DRE, bursts
of 16, one clock; the direct-mode row differs only in `c_include_sg = 0`
(2026-11-09). LUT counts logic only; LUTRAM is the separate column.

The same lite builds out of context on Agilex 5 (A5EB013BB23BE4SR1,
Quartus Pro 26.1, default flow, which includes the Hyper-Retimer;
`python fpga/de25_nano/build.py --ooc --sweep 2.5,2.75,3.0`,
2026-11-20). Resources at 3.0 ns; Fmax is the best of the three
periods by the method above. ALUTs are not Xilinx LUTs, so compare these
rows with each other, not with the table above:

| Build | ALM | ALUT | FF | M20K | Fmax |
|---|---|---|---|---|---|
| Ring tier | 1,258 | 1,725 | 1,133 | 4 | 355 MHz |
| Ring tier, RX FIFO 16 words | 1,229 | 1,708 | 1,128 | 4 | 364 MHz |
| Ring tier, `OUTSTANDING` 2 | 1,372 | 1,866 | 1,217 | 3 | 365 MHz |
| Ring tier, `OUTSTANDING` 4 | 1,385 | 1,873 | 1,247 | 3 | 360 MHz |
| Direct tier | 1,137 | 1,451 | 1,127 | 2 | 380 MHz |

The flip-flop count grows at tighter periods as the retimer moves
registers (ring tier: 1,214 at 2.5 ns). The worst path at 2.5 ns is the
RX channel's PROD logic. The AMD AXI DMA is AMD-only, so there is no
Agilex row for it.

Lite hardware-test bitstreams (`build.py --only bit-lite`, placed and
routed on the Arty A7-100T, 100 MHz, Vivado 2025.2, 2026-11-09). The
lite core in the harness is built with 32-entry rings and `RX_DROP`.
Inside a flattened design it is larger than the out-of-context runs
above.

| Bitstream | Whole design LUT / LUTRAM / FF / BRAM | Lite core in it | WNS |
|---|---|---|---|
| Ring tier | 4,739 / 982 / 4,985 / 35 | 1,446 / 46 / 1,114 / 1 | +0.710 ns |
| Direct tier | 4,521 / 976 / 4,980 / 34.5 | 1,228 / 40 / 1,110 / 0.5 | +0.957 ns |

The rest of each design: emacZero about 2,220 / 830 / 1,910 / 2, the fcapz
bridge 756 / 104 / 1,255, the harness and its 128 KiB memory (32 BRAM).

Management CSR block (`rtl/axidmaz_mgmt_csr.v`), per reference profile:

| Profile | LUT | FF | Fmax |
|---|---|---|---|
| Minimal | 36 | 42 | 365 MHz |
| Ethernet | 46 | 46 | 344 MHz |
| Performance | 48 | 48 | 355 MHz |
| Video | 49 | 49 | 341 MHz |

Read mover (`rtl/axidmaz_rd_mover.v`), with each profile's parameters
(`BuildParams.rd_mover_parameters()`; DRE off, one AXI ID):

| Profile | Bus | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | 32-bit, 1 burst in flight | 782 | 66 | 953 | 4 | 163 MHz |
| Ethernet | 64-bit, 4 in flight | 826 | 66 | 1,029 | 4.5 | 166 MHz |
| Performance | 256-bit, 64-bit addresses, 16 in flight | 1,139 | 90 | 1,676 | 7.5 | 150 MHz |
| Video | 128-bit, 40-bit addresses, 8 in flight | 944 | 72 | 1,233 | 5.5 | 163 MHz |

It sustains one beat per clock across bursts and commands whenever two
bursts fit in flight (all profiles but Minimal, which allows one and so
exposes the read latency).

Write mover (`rtl/axidmaz_wr_mover.v`), with each profile's parameters
(`BuildParams.wr_mover_parameters()`; DRE off, one AXI ID):

| Profile | Bus | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | 32-bit, 1 burst in flight | 444 | 212 | 1,207 | 2.5 | 161 MHz |
| Ethernet | 64-bit, 4 in flight | 451 | 212 | 1,214 | 3 | 160 MHz |
| Performance | 256-bit, 64-bit addresses, 16 in flight | 598 | 242 | 1,522 | 6.5 | 182 MHz |
| Video | 128-bit, 40-bit addresses, 8 in flight | 505 | 188 | 1,269 | 4.5 | 155 MHz |

It sustains one W beat per clock across bursts and commands whenever two
bursts fit in flight; with one (Minimal) each burst waits for the
previous B response (0.67 beats per clock with 16-beat bursts and a
4-clock B latency).

Packet input port (`rtl/axidmaz_pkt_in.v`, one per RX queue), with each
profile's stream and bus widths (`BuildParams.pkt_in_parameters()`):

| Profile | Stream to bus | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | 8-bit to 32-bit | 177 | 24 | 215 | 0 | 201 MHz |
| Ethernet | 8-bit to 64-bit, RX offset | 266 | 24 | 311 | 0 | 208 MHz |
| Performance | 64-bit to 256-bit | 652 | 24 | 887 | 0 | 201 MHz |
| Video | 32-bit to 128-bit | 345 | 24 | 503 | 0 | 207 MHz |

It takes one stream beat per clock, waiting at most one clock at the end
of a segment.

Packet output port (`rtl/axidmaz_pkt_out.v`, one per TX queue;
`BuildParams.pkt_out_parameters()`):

| Profile | Bus to stream | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | 32-bit to 8-bit | 51 | 0 | 86 | 0 | 316 MHz |
| Ethernet | 64-bit to 8-bit | 77 | 0 | 151 | 0 | 301 MHz |
| Performance | 256-bit to 64-bit | 220 | 0 | 536 | 0 | 256 MHz |
| Video | 128-bit to 32-bit | 120 | 0 | 278 | 0 | 292 MHz |

It sends one stream beat per clock with no gap between mover beats.

Queue register block (`rtl/axidmaz_queue_csr.v`, one per queue; run as a
PKT_RX queue, `BuildParams.queue_csr_parameters("PKT_RX")`):

| Profile | Ring limit, queue addresses | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | 16 entries, 32-bit | 693 | 0 | 591 | 0 | 156 MHz |
| Ethernet | 1,024 entries, 32-bit | 675 | 0 | 591 | 0 | 159 MHz |
| Performance | 65,536 entries, 64-bit | 666 | 0 | 591 | 0 | 147 MHz |
| Video | 64 entries, 40-bit | 671 | 0 | 591 | 0 | 147 MHz |

Its configuration registers are 64 bits wide whatever the address width;
the queue counters are a separate block (below).

Descriptor check (`rtl/axidmaz_desc_check.v`, one per packet queue; run as
a PKT_TX queue, `BuildParams.desc_check_parameters("PKT_TX")`):

| Profile | Gather, payload addresses | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | none, 32-bit | 211 | 0 | 613 | 0 | 188 MHz |
| Ethernet | 16 segments, 32-bit | 211 | 0 | 613 | 0 | 183 MHz |
| Performance | 32 segments, 64-bit | 212 | 0 | 616 | 0 | 187 MHz |
| Video | none, 40-bit | 209 | 0 | 616 | 0 | 195 MHz |

It validates one 32-byte entry per clock, two clocks after it arrives.

SQ fetch (`rtl/axidmaz_sq_fetch.v`, one per packet queue, with its
descriptor check and entry buffer; run as a PKT_TX queue,
`BuildParams.sq_fetch_parameters("PKT_TX")`):

| Profile | Bus, entry buffer | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | 32-bit, 16 entries | 574 | 98 | 1,162 | 0 | 161 MHz |
| Ethernet | 64-bit, 16 entries | 577 | 98 | 1,129 | 0 | 164 MHz |
| Performance | 256-bit, 32 entries | 579 | 118 | 1,042 | 0 | 169 MHz |
| Video | 128-bit, 16 entries | 572 | 102 | 1,091 | 0 | 171 MHz |

It keeps the bus busy with entries: one 32-byte entry per 32/DW-byte bus
words.

CQ publisher (`rtl/axidmaz_cq_pub.v`, one per packet queue;
`BuildParams.cq_pub_parameters()`):

| Profile | Bus, completions buffered | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | 32-bit, 16 | 647 | 132 | 873 | 0 | 152 MHz |
| Ethernet | 64-bit, 16 | 630 | 132 | 872 | 0 | 159 MHz |
| Performance | 256-bit, 16 | 624 | 132 | 872 | 0 | 161 MHz |
| Video | 128-bit, 16 | 601 | 132 | 871 | 0 | 162 MHz |

CQ writes of up to 8 entries, 4 writes outstanding. In the bench, CQ entries
use 88 to 89 % of the bus clocks; status writes take most of the rest.

Queue counters (`rtl/axidmaz_counters.v`, one per queue with
`CAPS0.COUNTERS`; `BuildParams.counters_parameters()`):

| Profile | Counter width | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | not built | 0 | 0 | 0 | 0 | - |
| Ethernet | 64-bit | 267 | 0 | 1,280 | 0 | 267 MHz |
| Performance | 64-bit | 267 | 0 | 1,280 | 0 | 267 MHz |
| Video | 32-bit | 170 | 0 | 640 | 0 | 357 MHz |

Ten counters plus their snapshot copies, all in flip-flops.

Command arbiter (`rtl/axidmaz_cmd_arb.v`, one in front of each shared
mover; `BuildParams.cmd_arb_parameters()`, read mover):

| Profile | Requesters, commands outstanding | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | 3, 16 | 430 | 2 | 341 | 0 | 252 MHz |
| Ethernet | 3, 16 | 430 | 2 | 341 | 0 | 252 MHz |
| Performance | 9, 64, chain lock | 1,084 | 6 | 374 | 0 | 138 MHz |
| Video | 5, 32, chain lock | 661 | 4 | 353 | 0 | 172 MHz |

Most of it is the 160-bit command multiplexer and the two-entry skid
register; one command per clock. The chain lock (`CHAIN`, DRE read
movers only) keeps a gathered packet's commands together.

TX packet buffer (`rtl/axidmaz_tx_buf.v`, one per PKT_TX queue;
`BuildParams.tx_buf_parameters()`):

| Profile | Beats held, packets | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | 512 x 32-bit, 32 | 109 | 22 | 71 | 1 | 217 MHz |
| Ethernet | 256 x 64-bit, 32, store-and-forward | 108 | 24 | 67 | 1.5 | 226 MHz |
| Performance | 1,024 x 256-bit, 32, store-and-forward | 121 | 24 | 77 | 7.5 | 204 MHz |
| Video | 1,024 x 128-bit, 32 | 114 | 22 | 76 | 4 | 205 MHz |

At least one maximum packet of beats (two in the performance build) in
block RAM, packet metadata in LUTRAM; one beat per clock in and out,
one idle clock between packets on the stream.

TX scheduler (`rtl/axidmaz_tx_sched.v`, one per PKT_TX queue;
`BuildParams.tx_sched_parameters()`):

| Profile | Bus, rings | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|---|
| Minimal | 32-bit, 64 packets, 64 segments | 1,216 | 280 | 786 | 1.5 | 134 MHz |
| Ethernet | 64-bit, 64 packets, 64 segments | 1,213 | 280 | 785 | 1.5 | 140 MHz |
| Performance | 256-bit, 64-bit addresses, 64 packets, 64 segments | 1,217 | 284 | 787 | 2 | 137 MHz |
| Video | 128-bit, 40-bit addresses, 64 packets, 64 segments | 1,215 | 284 | 787 | 2 | 135 MHz |

Segment addresses and lengths in block RAM, packet state in LUTRAM and
flip-flops; one entry taken, one command and one completion per clock.

Conditions: xc7a100tcsg324-1 (Arty A7-100T), Vivado 2025.2,
out-of-context synthesis, place and route with default settings, clock
constrained at 2.0 ns (CSR) and 4.0 ns (movers, ports and queue blocks), Fmax = 1 / (period -
WNS) on register-to-register paths; LUT is "LUT as Logic" and LUTRAM
"LUT as Memory" of the utilization report (`python fpga/arty_a7/build.py
--only ooc`, 2026-11-01 to 2026-11-03).

Hardware test build (four CSR blocks, decoder and fcapz bridge): 982 LUT
(104 as distributed RAM), 1,477 FF, no BRAM or DSP; timing met at
100 MHz with 2.595 ns setup slack, the worst path inside the bridge.
All register checks pass on the board, including a 50-loop soak (17,400
AXI transactions).
