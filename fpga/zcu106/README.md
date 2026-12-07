# ZCU106 shell

The emacz_zephyr `zcu106_r5` block design, with its AXI DMA 7.1 replaced by
the axidmaZero lite core. The emacZero Linux driver was first measured on
that design (emacZero `sw/linux/README.md`), which makes this the
like-for-like comparison:

- ZCU106 (xczu7ev-ffvc1156-2-e) and Linux 6.12 on the four A53s, or
  Zephyr on Cortex-R5 #0 (section "Zephyr on the R5");
- emacZero on SFP0 over 1000BASE-X, behind the shell's TX store-and-forward
  and RX error-drop FIFOs;
- the DMA reaches PS DDR through S_AXI_HP0_FPD, non-coherent, at 150 MHz.

| Path | Purpose |
|---|---|
| `build.py` | Bitstream, XSA, A53 and R5 FSBLs, PMU firmware |
| `rtl/axidmaz_lite_bd.v` | The lite core as a block design module reference |
| `zcu106_linux.py` | JTAG boot, console commands, file push |
| `linux_fault_test.py` | RX and TX channel fault injection under Linux, and RX truncation (a packet error) |
| `../../sw/linux/dts/zcu106-axidmazero-lite.dts` | Device tree: board tree plus the PL nodes |
| `../../sw/linux/zcu106/stage.py` | Builds the modules and the DTB, collects the boot files |
| `../../sw/linux/zcu106/results/` | Benchmark records |

## What changes against the AXI DMA design

`build.py` generates the emacz_zephyr design with that repository's own
`hardware/scripts/build_zcu106.py`, then edits the generated Tcl. Each edit
must match exactly once, and each kind of address-map line it rewrites must
be present, or the build stops. Nothing in the emacz_zephyr checkout is
modified.

- CSRs at the AXI DMA's address, 0x81E00000 (64 KiB).
- One AXI4 memory master into `ddr_ic` in place of MM2S, S2MM and SG. It is
  mapped onto the same low 2 GiB of PS DDR.
- One interrupt on `pl_ps_irq0` bit 1 (GIC SPI 90). Bit 2 is unused, so the
  PCS GPIO (SPI 89) and emacZero (SPI 92) keep their numbers.
- Core parameters from the model's `LiteParams`:
  - ring tier, `RING_LOG2` 7 (128 entries);
  - `MAX_BURST` 16 with the default 32-word RX FIFO;
  - `RX_DROP` 0: RX back-pressures when no buffer is posted, as the AXI DMA
    does, and the shell's FIFOs and the MAC drop whole frames behind it;
  - `CLK_HZ` 150 MHz.
- The shell drops frames that end with `terror` before the DMA, so the
  core's `s_axis_tuser` is tied low.

## Build

```sh
python fpga/zcu106/build.py --emacz-zephyr <emacz_zephyr checkout>
```

The build first regenerates the ABI headers and lints the RTL. Output goes
to `vivado/zcu106_lite`:

- `zcu106_lite_wrapper.bit` and `zcu106_lite.xsa`;
- `fsbl_a53/executable.elf`, `fsbl_r5/executable.elf` and
  `pmufw/executable.elf`, from xsct, one run per application.

`--sw-only` rebuilds the ELFs from an existing XSA.

## Linux

The kernel, U-Boot and ATF are those of the emacZero bring-up:

- Buildroot 2026.02.3 with `zynqmp_zcu106_defconfig`;
- linux-xlnx `xlnx_rebase_v6.12_LTS` 6.12.60, with `CONFIG_PAGE_POOL`;
- an initramfs Image and a `boot.scr` that runs
  `booti 0x00200000 - 0x00100000`.

The kernel needs `CONFIG_PHYLINK`, `CONFIG_FIXED_PHY`, `CONFIG_GPIO_XILINX`
and `CONFIG_PAGE_POOL`. `CONFIG_XILINX_DMA` is not needed.

On Linux (WSL here), from a copy of this repository:

```sh
python3 sw/linux/zcu106/stage.py --kdir <kernel tree> --cross <.../aarch64-linux-> \
    --emaczero <emacZero checkout> --base <dir with Image u-boot.elf bl31.elf boot.scr> \
    --out <stage>
```

This builds `axidmazero-lite.ko` and `emaczero.ko` into `<stage>/modules`,
and the DTB into `<stage>/system.dtb`.

## Boot and bring-up

The console is PS UART0, the CP2108's first port. Select the serial
port assigned by your host and use 115200 8N1.
The JTAG steps only use the cable whose PL is an xczu7. Other boards on the
same hw_server are not touched, but the boot resets the ZCU106's PS.

`boot --probe` lists the targets without resetting anything. Run it first.
In git-bash, set `MSYS_NO_PATHCONV=1` so that board paths such as `/tmp`
are not rewritten.

```sh
python fpga/zcu106/zcu106_linux.py boot --probe
python fpga/zcu106/zcu106_linux.py boot --bit vivado/zcu106_lite/zcu106_lite_wrapper.bit \
    --pmufw vivado/zcu106_lite/pmufw/executable.elf --fsbl vivado/zcu106_lite/fsbl_a53/executable.elf \
    --images <stage> --log console.log
python fpga/zcu106/zcu106_linux.py push <stage>/modules/axidmazero-lite.ko /tmp/axdz.ko
python fpga/zcu106/zcu106_linux.py push <stage>/modules/emaczero.ko /tmp/emz.ko
python fpga/zcu106/zcu106_linux.py sh "insmod /tmp/axdz.ko" "insmod /tmp/emz.ko" \
    "ip link set eth1 up" "ip addr add 192.168.237.50/24 dev eth1" "iperf3 -s -D -A 2"
```

## Benchmark

The benchmark uses emacZero's `sw/linux/scripts/linux_bench.py`, under the
conditions of its AXI DMA records. The records here are in
`sw/linux/zcu106/results/`.

### First run, 2026-11-13

- Build: routed WNS +1.850 ns, WHS +0.010 ns at 150 MHz.
- Drivers: the unmodified emacZero driver over `axidmazero-lite`. Both
  probe, and phylink brings the link up at 1 Gb/s.
- Record: [results/zcu106-1000basex-2026-11-13-lite.md](../../sw/linux/zcu106/results/zcu106-1000basex-2026-11-13-lite.md).
  The MAC's counters and the interface's agree in every test.
- Comparison: the AXI DMA column is emacZero's threaded-NAPI record
  `zcu106-1000basex-2026-10-25-threaded.md`. It used the same board, PC,
  kernel and driver settings, but an older emacZero driver build.

All figures are Mb/s. "Rx" means the board receives, "Tx" that it sends.

| Test | axidmaZero lite | AXI DMA 7.1 |
|---|---:|---:|
| TCP, board receives | 941, 4 retransmits | 941, 0 retransmits |
| TCP, board sends | 977, 0 retransmits | 962, 0 retransmits |
| UDP 950 offered, board receives | 938, 162 gaps | 930, 0 gaps |
| UDP 950 offered, board sends | 922 at the PC | 858 at the PC |
| TCP both directions, 10 s, Rx / Tx | 935 / 847 | 835 / 929 |
| TCP both directions, 300 s, Rx / Tx | 934 / 742 | 799 / 931 |

- **Both directions busy:** the board receives at close to line rate
  (934 Mb/s against 799), but sends less (742 against 931, with 8,768
  retransmits in the soak). The cause was the interrupt rate, see below.
- **UDP towards the board:** 161 frames were dropped at the MAC for FIFO
  full. RX back-pressure reached the MAC, and the AXI DMA run had none.
- **UDP from the board:** the MAC sent every frame the interface did, so
  the gaps were lost beyond the board, at the PC.
- All figures are single runs. Earlier AXI DMA runs varied by up to
  190 Mb/s on UDP sends.

### Interrupt moderation, 2026-11-13

The first run's provider asked for one interrupt per completion
(`IRQ_COAL` 1/0). With both directions busy that was about 148k
interrupts/s, all on CPU0, which also ran the NAPI work. The DMA itself
kept up:

| pktgen, 1514-byte frames, board sends | Mb/s | DMA interrupts/s |
|---|---:|---:|
| idle link | 984 | |
| 950 Mb/s of UDP arriving, IRQ_COAL 1/0 | 894 | 143k |
| same, the DMA interrupt moved to CPU1 | 982 | |
| same, IRQ_COAL 16/10 (the new default) | 984 | 87k |
| same, IRQ_COAL 32/20 | 984 | 71k |

The provider now writes `IRQ_COAL` on every channel start (a channel
reset restores 1/0): one interrupt per 16 completions, or 10 us after the
first, through the `irq_count` and `irq_age_us` module parameters. Ping
from the PC averages 0.38 ms with 16/10.

Record: [results/zcu106-1000basex-2026-11-13-lite-coal.md](../../sw/linux/zcu106/results/zcu106-1000basex-2026-11-13-lite-coal.md),
same conditions as the first run:

| Test | 1/0 | 16/10 | AXI DMA 7.1 |
|---|---:|---:|---:|
| TCP, board receives | 941, 4 retransmits | 941, 0 retransmits | 941, 0 |
| TCP, board sends | 977, 0 retransmits | 969, 0 retransmits | 962, 0 |
| UDP 950 offered, board receives | 938, 162 gaps | 922, 211 gaps | 930, 0 gaps |
| UDP 950 offered, board sends | 922 at the PC | 970 at the PC | 858 at the PC |
| TCP both directions, 10 s, Rx / Tx | 935 / 847 | 929 / 905 | 835 / 929 |
| TCP both directions, 300 s, Rx / Tx | 934 / 742 | 932 / 922 | 799 / 931 |

- In the 300 s soak the board now sends 922 Mb/s with no retransmits
  (742 with 8,768 before) and still receives at 932.
- UDP towards the board: the MAC dropped nothing (161 for FIFO full
  before). All 806,666 frames reached the interface, so the 211 gaps
  were lost above the driver, in the socket.
- The soak's MAC TX count is one frame short of the interface's, out of
  27.9M. linux_bench marks the test "differ" for it; its note puts a loss
  of that size on emacZero's counter fold (read and clear), not on the
  datapath.

## Fault recovery

`linux_fault_test.py` faults a channel under Linux, as
`sw/zephyr/samples/emaczero_lite/run_fault_test.py` does for RX on the
Arty. Over JTAG, through the PSU's AXI access, which leaves the A53s
running, it corrupts the descriptor the driver posted last:

- `desc`: CONTROL = 0, DESC_MALFORMED (class 0x10);
- `decerr`: the buffer address with bit 31 set, outside the master's map,
  a DECERR on the payload write (RX, class 0x21) or read (TX, class
  0x20), resp 3.

RX (`--chan rx`, the default): the slot is corrupted while the link is
idle, then UDP to the board walks the ring into it.

TX (`--chan tx`): a TX descriptor is posted only while its frame is
sent, so there is no idle window. While the board sends UDP at
100 Mb/s, the script STOPs the TX channel. A stopped channel still
accepts the driver's submissions but runs none (`docs/abi_lite.md`
section 13). Once it is QUIESCENT and frames have queued behind it, the
script corrupts the last one and ENABLEs the channel, which resumes at
DONE and reaches the slot. The driver leaves STOPPED masked, so the
pause looks like a slow link to it, and nothing else would restart TX:
every path after the STOP, errors included, waits for QUIESCENT, sends
ENABLE and checks that the channel runs (or faulted), and the run fails
with `STUCK` otherwise. The flow starts only once xsdb has connected
(its hw_server can take longer to start than a whole flow).

A run passes when the kernel log has exactly one fault, on the injected
channel, of the injected class and at the injected sequence number, one
emacZero datapath restart and no failed restart, the channel runs with
ERROR_INFO clear, and 3 s of UDP at 100 Mb/s each way afterwards loses
nothing.

```sh
python fpga/zcu106/linux_fault_test.py --fault desc --iperf3 "wsl.exe iperf3"
python fpga/zcu106/linux_fault_test.py --chan tx --fault decerr --iperf3 "wsl.exe iperf3"
```

TX, 2026-11-14: `decerr` 5 of 5 and `desc` 4 of 5, with 4 to 64
descriptors queued behind the STOP. In the failing `desc` run the fault,
the restart and the channel state were all as expected, but 16 of
25,790 packets from the board were lost in the check afterwards. That
loss is on the PC's side: in 12 fault-free 3 s runs at 100 Mb/s, one
lost 40 packets at the PC while the board's TX error and drop counters
stayed unchanged. RX `desc` and `decerr` passed again with the same
script.

In the 2026-11-14 rerun with the reviewed script, TX `decerr` passed
6 of 7 and `desc` passed 6 of 6. RX `desc` passed 1 of 1 and `decerr`
passed 2 of 2. The
failing run, the first after boot, again had the expected fault, one
restart and a running channel, then lost packets at the PC in the check
afterwards.

The emacZero driver is unmodified: it restarts its datapath on any failed
completion, which is what the provider reports for a faulted channel.

### Truncation and the patched emacZero driver, 2026-11-18

`--fault trunc` (RX only) cuts a posted descriptor's capacity to 64
bytes, so the next frame into it completes `TRUNCATED`: a packet result,
reported as `DMA_TRANS_ABORTED`, with the channel still running. It
passes when the log shows no fault and no restart, `rx_errors` grows by
exactly one, and UDP afterwards is lossless both ways.

```sh
python fpga/zcu106/linux_fault_test.py --fault trunc --iperf3 "wsl.exe iperf3"
```

- With emacZero's driver patched as in docs/lite_os_drivers.md section
  3.2 (items 1 to 3): truncation 3 of 3; the channel faults still
  recover, RX `desc` 2/2 and `decerr` 2/2, TX `desc` 2/2 and `decerr`
  3/3 (one more TX run injected nothing: no frame was queued at the
  STOP). TCP afterwards: 925 Mb/s received, 950 Mb/s sent, no
  retransmissions.
- With the unmodified driver, the same truncation restarts the whole
  datapath (one `restarting the DMA datapath`), so the run fails its
  `no_restart` check: one bad frame costs a full DMA recovery.

## Zephyr on the R5

The same bitstream runs Zephyr on Cortex-R5 #0, a 32-bit ARM core
(ARMv7-R): the sample `sw/zephyr/samples/emaczero_lite` with its
`zcu106_r5` board files, emacz_zephyr's app and board, and this
repository's lite DMA and emacZero drivers. The frame buffers are
cacheable and the DMA does not snoop the R5's D-cache, so the driver's
cache maintenance is on. The PC reaches the board at 192.168.237.200.

Build (WSL here; the R5 needs Zephyr's CMSIS module, which a RISC-V
build does not):

```sh
cmake -G Ninja -B build/zephyr_emz_lite_r5 -S sw/zephyr/samples/emaczero_lite \
    -DBOARD=zcu106_r5 -DEMACZ_ZEPHYR_DIR=<emacz_zephyr checkout> \
    -DZEPHYR_EXTRA_MODULES=<zephyr modules>/hal/cmsis \
    -DZEPHYR_TOOLCHAIN_VARIANT=cross-compile \
    -DCROSS_COMPILE=<zephyr-sdk>/arm-zephyr-eabi/bin/arm-zephyr-eabi-
ninja -C build/zephyr_emz_lite_r5
```

Boot with emacz_zephyr's loader (it resets the ZCU106's PS), then run
emacz_zephyr's board suite with the lite fault tests:

```sh
python <emacz_zephyr>/scripts/load_zynqmp_r5.py --shell zcu106_r5 \
    --elf build/zephyr_emz_lite_r5/zephyr/zephyr.elf \
    --bit vivado/zcu106_lite/zcu106_lite_wrapper.bit --fsbl vivado/zcu106_lite/fsbl_r5/executable.elf
python sw/zephyr/samples/emaczero_lite/run_board.py --emacz-zephyr <emacz_zephyr> \
    --shell zcu106_r5 --skip-boot --bind 192.168.237.1 --board-ip 192.168.237.200
```

2026-11-14, Zephyr 4.3.0, arm-zephyr-eabi gcc (Zephyr SDK 0.17.4): the
suite (provision, RX, recovery, TX, both directions) passes in 2 of 3 passes. In the third, all four faults passed, but the suite's TX step (unthrottled, about 235 Mb/s) lost datagrams after the MAC. Repeated by hand, unthrottled, 4 of 11 runs lost 2 to 78 of about 109,400 at the PC, while in every run the MAC's frame count was the board's count plus its reply and no frame ended with `tx_er`; at 100 Mb/s 6 of 6 runs were lossless. That is the PC's receiver, not the DMA.
Its recovery step runs four faults (`run_fault_test.py`: RX `desc` and
`decerr`, then TX `desc` and `decerr`). Each counts exactly one DMA
failure on the faulted channel, the channel runs again with ERROR_INFO
clear, and RX and TX are exact afterwards. With 16 TX frames queued
behind the held MAC, the TX fault lands every time.
