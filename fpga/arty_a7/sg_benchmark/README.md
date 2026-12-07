# Matched 32-beat Arty benchmark

This reproduces the [32-beat mixed comparison](../../../docs/performance.md#matched-32-beat-mixed-run-on-arty-a7-100t-2026-12-06)
on an Arty A7-100T. Both images use 32-bit memory and AXI4-Stream at
100 MHz with the same seeded memory backpressure and separate descriptor
and payload BRAM banks. Lite uses packet prefetch, four outstanding bursts,
and a 64-word RX FIFO. The AMD image generates AXI DMA 7.1 SG from the
Vivado IP catalog with 32-beat MM2S and S2MM bursts.

From the repository root, with Python 3.11 or newer and Vivado 2025.2 on
`PATH`, initialize the JTAG bridge submodule and build the two images.

```sh
git submodule update --init fcapz
python fpga/arty_a7/sg_benchmark/run.py build lite
python fpga/arty_a7/sg_benchmark/run.py build amd
```

Connect one Arty A7-100T to the local `hw_server`. In Vivado Hardware
Manager, program `build/arty_sg/lite/lite_arty_bram_top.bit` into the board
and close the hardware target to release JTAG. Run the Lite measurement.

```sh
python fpga/arty_a7/sg_benchmark/run.py run lite
```

Program `build/arty_sg/amd/amd_arty_bram_top.bit` the same way, then run the
AMD measurement.

```sh
python fpga/arty_a7/sg_benchmark/run.py run amd
```

The runner defaults to port 3121. Use `--port` for a different local
`hw_server` port. Program the image before each measurement to initialize
the BRAMs. Each run checks two 5-second fixed-frame workloads and one
310-second mixed-frame workload with simultaneous TX and RX, then writes
`measurements.json` beside the bitstream. `hier.rpt` reports the `u_dma`
core resources and `timing.rpt` reports the post-route system-clock slack.
