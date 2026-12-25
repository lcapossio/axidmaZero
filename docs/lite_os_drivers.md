# Lite core: Zephyr and Linux drivers

Author: Leonardo Capossio - bard0 design - hello@bard0.com

**Status (2026-11-14):** both drivers run on hardware with emacZero:
Zephyr on the Arty A7's VexRiscv and on the ZCU106's Cortex-R5, Linux
(arm64) on the ZCU106's A53s, with fault recovery tested. Section 4
lists what was built, against which trees, and what ran where. The
emacZero repositories' drivers are not patched yet (section 3); this
repository carries the patched Zephyr driver as its own copy.

Both drivers are generic adapters around the bare-metal lite driver
(`sw/baremetal/src/axidmazero_lite.c`), which is compiled unchanged into
each one. A port supplies only a platform header (MMIO, barriers, delay,
cache). The same driver source runs in the Verilator co-simulation and in
the Arty board test, so the register-level behavior the OS drivers rely
on is the co-simulated behavior.

Both drivers probe every Lite ABI from 0.6 to 0.9. On a core built with
`ADDR_BITS` above 32 (ABI 0.9, per-channel `ADDR_HI` windows), they use
window 0, the low 4 GiB, which their buffers come from. Only the
bare-metal API selects another window (`axdz_lite_set_window()`, or a
ring above 4 GiB). Linux keeps rings and buffers there with a 32-bit
DMA mask. Zephyr refuses to start with a ring outside the low 4 GiB,
and refuses a block address that does not fit a pointer
(`CONFIG_DMA_64BIT` on a 32-bit CPU) instead of truncating it. On a
64-bit CPU without `CONFIG_DMA_64BIT`, where the DMA API carries 32-bit
addresses, its emacZero Ethernet client refuses to start with packet
buffers above 4 GiB, and sends a frame whose network buffer lies there
through its own TX buffers instead of in place.

The lite C driver and the headers it includes are dual-licensed
`GPL-2.0-only OR Apache-2.0`, as are the Linux provider files. The Zephyr
files are Apache-2.0.

Both drivers number the channels the way the AMD AXI DMA drivers do:

- **0, TX:** memory to stream (MM2S).
- **1, RX:** stream to memory (S2MM).

One descriptor is one packet, since the core has no gather. One interrupt
line serves both channels.

## 1. Zephyr (`sw/zephyr`, module `zephyr/module.yml`)

| Item | Value |
|---|---|
| Compatible | `bard0,axidmazero-lite` (`sw/zephyr/dts/bindings/dma/`) |
| Kconfig | `DMA_AXIDMAZERO_LITE` (default y with an enabled node) |
| Ring storage | `DMA_AXIDMAZERO_LITE_RING_BYTES` per channel, static, aligned to itself. Optional `memory-region` places it, e.g. uncached. |
| Cache | `DMA_AXIDMAZERO_LITE_MANUAL_CACHE_COHERENCY` (default y with `CACHE_MANAGEMENT` and `DCACHE`) |
| RX drop | `DMA_AXIDMAZERO_LITE_RX_DROP_NORES` (default n): on a core built with `RX_DROP`, sets `CFG.DROP_NORES`, so a packet with no buffer posted is dropped whole instead of held off |
| Interrupt moderation | `DMA_AXIDMAZERO_LITE_IRQ_COAL_COUNT` (default 1) and `_AGE_US` (default 0), written to both channels' `IRQ_COAL` after every reset |
| Non-standard API | `dma_axidmazero_lite_last_result(dev, ch, &bytes, &flags)` and `dma_axidmazero_lite_rx_dropped(dev, &count)` in `<zephyr/drivers/dma/dma_axidmazero_lite.h>` |
| emacZero driver | `ETH_EMACZERO_LITE` (`drivers/ethernet/eth_emaczero_lite.c`): the emacZero driver with the section 3.1 changes, under its own Kconfig names |
| ABI header | Generated at CMake time by `scripts/gen_abi.py --headers-only` (Python 3.11) |

Use it as an extra module:

```
cmake -B build -S <app> -DBOARD=<board> -DEXTRA_ZEPHYR_MODULES=<path to axidmaZero>
```

API behavior, as a Xilinx AXI DMA client sees it:

- **`dma_config()`:**
  - On first use, after `dma_stop()`, or after a fault, it stops, resets
    and configures the channel.
  - Otherwise it only replaces the callback.
  - It then queues the head block chain, one entry per block. The whole
    chain is checked first (address, length, alignment, ring space): a
    refused block returns an error with nothing queued.
  - `linked_channel` is ignored, since there is no checksum offload.
- **`dma_reload()`:** queues one entry. Returns `-EBUSY` when the ring (or
  the direct tier's single slot) is full.
- **`dma_start()`:** enables the channel, posts the queued entries and
  arms the interrupt.
- **`dma_stop()`:** requests STOP and returns. `get_status().busy` stays
  set until the channel is quiescent, as the AXI DMA's does until it
  halts. Completions the channel published before then may still be
  called back, late with interrupt moderation, until `dma_config()`
  resets the channel: each channel is reset by its own `dma_config()`
  only, never by the other's.
- **`get_status().busy`** is also set on a faulted channel until its
  outstanding AXI transactions have retired (STATUS.MEM_QUIET, and
  STREAM_QUIET for TX). A client that waits for `!busy` before taking its
  buffers back is safe after a fault too.
- **Callbacks:** in order, from the interrupt:
  - `DMA_STATUS_COMPLETE` for the good completion of a chain's last
    block, and of every `dma_reload()` block (a one-block list).
  - `DMA_STATUS_BLOCK` for the good completion of an earlier block of
    the chain, only with `complete_callback_en` set. emacZero configures
    one block at a time with it set, so it sees `DMA_STATUS_COMPLETE`.
  - `-EBADMSG` when the completion has BAD, TRUNCATED or ABORTED set,
    for any block.
    The channel keeps running and the buffer is the caller's again.
  - `-EIO` once, when the channel faults, after every completion
    published before it. A result write already offered at the fault
    may still land and advance DONE, so the interrupt waits for
    MEM_QUIET (up to 100 µs) and takes the completions up to DONE
    first. Nothing is called back after it until `dma_config()`. The
    channel then needs `dma_stop()` and `dma_config()`.
- **`dma_axidmazero_lite_last_result()`:** called from the callback, it
  gives the bytes and flags of that completion. It replaces
  `dma_xilinx_axi_dma_last_received_frame_length()`.
- **`dma_axidmazero_lite_rx_dropped()`:** the packets the core dropped
  for want of a buffer since init. It is the `DROP_NORES` register,
  carried across the resets of `dma_config()`, so it only grows. These
  drops raise no completion, so a client that counts its losses reads
  this. The AXI DMA has no such count, because it holds the stream off
  instead.
- **Cache maintenance**, when enabled, matches the Xilinx driver:
  - TX buffers are cleaned at submission.
  - RX buffers are invalidated at submission, and must then be
    cache-line aligned.
  - RX buffers are invalidated again over the received bytes at
    completion.
  - Rings are maintained through the lite driver's hooks. Ring slots
    narrower than a cache line would share lines between entries the CPU
    and the core own, so the driver then refuses to start unless the node
    has a `memory-region`, which it takes as uncached.

## 2. Linux (`sw/linux/axidmazero_lite`, dmaengine provider)

| Item | Value |
|---|---|
| Compatible | `bard0,axidmazero-lite` (binding: `bard0,axidmazero-lite.yaml` in the same directory) |
| Channels | `#dma-cells = <1>`: `dmas = <&dma 0>, <&dma 1>; dma-names = "tx", "rx";` |
| Build | `make KDIR=<kernel tree> [ARCH=... CROSS_COMPILE=...]`. Generates the ABI header into `build/linux_gen`, then runs Kbuild. |
| Module | `axidmazero-lite.ko` (`MODULE_LICENSE("GPL")`, the GPL-2.0 option of the dual license) |
| Interrupt moderation | Module parameters `irq_count` (default 16) and `irq_age_us` (default 10), 0 to 255, written to both channels' `IRQ_COAL` each time a channel starts (a reset restores 1/0). On the ZCU106 one interrupt per completion saturated a CPU with both directions at line rate (`fpga/zcu106/README.md`). |

Behavior, as a client of `xilinx_dma` sees it:

- **`dmaengine_prep_slave_single()` / `prep_slave_sg`:**
  - Takes one segment, 4-byte aligned, below 4 GiB (the DMA mask is 32
    bits). A core built with `ADDR_BITS` above 32 (ABI 0.9) probes, and
    both channels stay in window 0, the low 4 GiB.
  - TX: 1 to MAX_LEN bytes.
  - RX: a multiple of 4, up to RX_CAP_MAX. The length is rounded down to
    whole words.
- **Completions** run in a tasklet, in order, through `callback_result`:
  - `residue` is the requested length minus the bytes, so an RX client
    gets the frame length as it does from `xilinx_dma`.
  - `DMA_TRANS_NOERROR` for a good completion.
  - `DMA_TRANS_ABORTED` for a bad, truncated or aborted packet. The
    channel keeps running.
  - `DMA_TRANS_READ_FAILED` (TX) or `DMA_TRANS_WRITE_FAILED` (RX) for
    every descriptor on a channel that faulted, queued or submitted
    later. The provider first quiesces and resets the channel, so no
    buffer goes back while the core can still write it. Prep fails until
    `dmaengine_terminate_*()`.
  - If that reset fails, nothing completes: the core may still own the
    buffers. `terminate_all` then returns `-EIO`, and the client must keep
    its buffers. Releasing the channel leaks the ring rather than free
    memory the core may fetch from.
- **`terminate_all`:**
  - Stops and resets the channel, then restarts it, running and empty.
  - Drops every descriptor without a callback.
  - `device_synchronize` kills the tasklet.
- **Channel allocation** (`dma_request_chan`) allocates the coherent ring
  and starts the channel. Release stops it and frees the ring. A channel
  an earlier owner left running is taken over with `axdz_lite_adopt()`.
- **Unbind** is not offered (`suppress_bind_attrs`): the dmaengine core
  cannot unbind a provider under a client. The driver goes at module
  unload, which a held channel blocks, or when the platform device
  itself is removed (e.g. a device tree overlay). Then remove frees the
  IRQ, marks each channel removed, halts it, joins its tasklet and
  unregisters the device; its memory is freed through `device_release`.
  A channel held across that last case is not safe to release: the 6.8
  core touches memory unregister has freed. Release clients first.

## 3. Changes the emacZero drivers need (patch list)

The public emacZero and emacz_zephyr repositories are not changed here.
These are the edits to make there when switching a design to the lite
core. For Zephyr they are applied in
`sw/zephyr/drivers/ethernet/eth_emaczero_lite.c`. That file is a copy of
the emacz_zephyr driver under `ETH_EMACZERO_LITE_*` names, so it builds
beside a tree that still has the original.

### 3.1 Zephyr: `drivers/ethernet/eth_emaczero.c` (emacz_zephyr patches 0004+)

1. **Include and channel numbers:**
   - Include `<zephyr/drivers/dma/dma_axidmazero_lite.h>` in place of
     `../dma/dma_xilinx_axi_dma.h`.
   - `XILINX_AXI_DMA_TX_CHANNEL_NUM` / `_RX_CHANNEL_NUM` become
     `AXIDMAZERO_LITE_TX_CHANNEL` / `_RX_CHANNEL`. The values are the same.
2. **Frame length:**
   `dma_xilinx_axi_dma_last_received_frame_length(dma)` becomes
   `dma_axidmazero_lite_last_result(dma, AXIDMAZERO_LITE_RX_CHANNEL, &len, &flags)`.
3. **Packet errors are not channel errors.**
   - Today `emz_dma_rx_callback()` and `emz_dma_tx_callback()` start
     recovery on any `status < 0`.
   - With the lite core, `-EBADMSG` means that packet only: count it
     (`rx_errors` / `tx_errors`), take the buffer back and repost it.
   - Only other negative codes (`-EIO`, a fault) call
     `emz_dma_request_recover()`.
   - Unpatched, every bad frame costs a full DMA recovery. That is safe,
     but slow.
4. **Ring capacity:**
   - The `BUILD_ASSERT`s against
     `CONFIG_DMA_XILINX_AXI_DMA_SG_DESCRIPTOR_NUM_RX/TX` go.
   - The lite ring size is the core's build (2^RING_LOG2 entries,
     discovered at run time). The direct tier has one RX entry and
     TX_SLOTS TX entries.
   - Post at most `dma_get_status().free` entries, and treat `-EBUSY`
     from `dma_reload()` as "full, try after a completion".
   - On the direct tier, `ETH_EMACZERO_RX_DMA_POST_COUNT` is effectively
     1.
5. **`linked_channel`:** `XILINX_AXI_DMA_LINKED_CHANNEL_NO_CSUM_OFFLOAD`
   is 0, so leave the field 0.
5a. **Loss accounting:**
   - A `-EBADMSG` RX completion with BAD set is a MAC `terror` frame. It
     is already in the MAC's `RX_ERR`, which `emz_get_stats()` adds to
     `errors.rx`, so count only TRUNCATED and ABORTED in the callback.
   - Add `dma_axidmazero_lite_rx_dropped()` to `rx_missed_errors` and
     `errors.rx`.
   - Set `DMA_AXIDMAZERO_LITE_RX_DROP_NORES=y` on a core with `RX_DROP`.
     Held off, emacZero's RX FIFO overflows mid-frame under overload and
     passes on truncated frames that are DMA'd and then thrown away
     (section 4).
6. **Kconfig:**
   - `depends on DMA_XILINX_AXI_DMA` becomes
     `depends on DMA_XILINX_AXI_DMA || DMA_AXIDMAZERO_LITE`.
   - The help text's DMA references become generic.
7. **Device tree:**
   - `axistream-connected` points at the `bard0,axidmazero-lite` node,
     which has one interrupt in place of two.
   - The descriptor `memory-region` moves to that node.
8. **Recovery sequence:** `dma_stop()` both, poll `!busy`, then
   `dma_config()`, as today.
   - Poll `!busy` before taking any buffer back, after `-EIO` too: a
     faulted channel reports busy until its AXI work has retired.
   - The lite `dma_config()` after a stop resets the channel and drops
     its completions. Check its return: if the reset fails, the buffers
     are not safe to reuse.
   - `emz_dma_recover()` already takes back every posted buffer itself.
   - It rebuilds RX at once but leaves TX for the next send's
     `dma_config()`. Until then the stopped TX channel may still call
     back completions of the old ring, which must not count against the
     new ring's slots. The in-tree client
     (`sw/zephyr/drivers/ethernet/eth_emaczero_lite.c`) keeps them off
     with `tx_ring_live`.
9. **Hardware wrappers:**
   - The RX error gate in front of S2MM can go: the core reports BAD per
     packet.
   - The TX frame buffer in front of the MAC can go: the core buffers a
     whole TX packet before sending it.
   - Both exist only because of the AMD core (architecture.md section 16).

### 3.2 Linux: `sw/linux/emaczero/emaczero.c`

Items 1 to 3 are written as a three-patch series against emacZero's
`main` (d7af89e), for emacZero to apply; with the AXI DMA they change
nothing, since `xilinx_dma` never reports `DMA_TRANS_ABORTED` and its
terminate always returns 0. On the ZCU106 (2026-11-18) the patched
driver passes the truncation test and every channel fault test
(fpga/zcu106/README.md).

1. **Interrupt masking:**
   - `emz_dma_chan_irq()` looks for `xlnx,axi-dma-1.00.a` channel child
     nodes and returns 0 for another provider. The stop path then cannot
     mask the DMA interrupts around `dmaengine_terminate_sync()`.
   - The lite provider does not need that masking: its terminate holds
     the channel lock across stop and reset, and its tasklet takes the
     same lock.
   - The comment above `emz_dma_stop()` should say so.
   - **`dmaengine_terminate_sync()` can fail.** Check its return. On
     `-EIO` the channel could not be reset and may still write the
     buffers: keep them mapped and allocated (leak them) instead of
     freeing them, and report the device as failed.
2. **Packet errors are not channel errors.**
   - `emz_rx_dma_done()` / `emz_tx_dma_done()` call `emz_request_reset()`
     on any result other than `DMA_TRANS_NOERROR`.
   - With the lite provider, `DMA_TRANS_ABORTED` is a bad packet: drop
     it, count it, and repost.
   - Reset only on `DMA_TRANS_READ_FAILED` / `DMA_TRANS_WRITE_FAILED`.
3. **Buffer shape:**
   - RX buffers must be 4-byte aligned, with a length that is a multiple
     of 4 and at most RX_CAP_MAX (2048 by default). `EMZ_RX_BUF_LEN`
     must fit.
   - TX buffers must be 4-byte aligned. The driver's TX bounce slots
     already are; zero-copy TX from `skb->data` at `NET_IP_ALIGN` would
     not be.
4. **Device tree:**
   - `dmas = <&lite 0>, <&lite 1>; dma-names = "tx", "rx";`
   - One interrupt on the lite node.
   - `CONFIG_XILINX_DMA` is no longer needed for the MAC.
5. **Ring depth:** a ring-tier core takes at most 2^RING_LOG2 entries per
   channel and the direct tier 1 (RX) or TX_SLOTS (TX). Descriptors
   beyond that wait in the provider's submitted list. The driver's ring
   sizes need no change, but a deep RX ring on the direct tier only
   queues in software.

## 4. What was verified, and where

| Item | Check | Result |
|---|---|---|
| Zephyr drivers on hardware | Sample `sw/zephyr/samples/emaczero_lite` (emacz_zephyr's network test app at `dd8a3bc`, the lite DMA and emacZero drivers) on the lite VexRiscv shell (`fpga/arty_a7_vex`, `--lite`), Arty A7-100T, 100 Mb/s link to a PC, `run_board.py` | Passes the emacz_zephyr board suite: boot, provision, RX, TX and bidi. Its recovery step, which drives AXI DMA registers, is replaced by `run_fault_test.py` (below). Rates are in the table below. |
| Zephyr drivers on 32-bit ARM hardware | The same sample (`boards/zcu106_r5.*`) on Cortex-R5 #0 of the ZCU106 shell (`fpga/zcu106`, the bitstream the Linux rows use), Zephyr 4.3.0, arm-zephyr-eabi gcc (Zephyr SDK 0.17.4), cacheable frame buffers with the driver's cache maintenance, 1000BASE-X to a PC, `run_board.py --shell zcu106_r5` (2026-11-14) | Builds with no compiler warnings. The emacz_zephyr board suite, its recovery step running `run_fault_test.py` for RX and TX, `desc` and `decerr` each (below), passes in 2 of 3 passes. In the third every fault passed, and the unthrottled TX step (about 235 Mb/s) lost datagrams after the MAC, at the PC: the MAC sent every frame, and at 100 Mb/s 6 of 6 runs are lossless. See `fpga/zcu106/README.md`. |
| Zephyr driver | Built into a test app (`sw/zephyr/tests/build_only`) for `arty_a7_vex` (emacz_zephyr board, VexRiscv rv32imac), Zephyr 4.3.0 (`xlnx_rel_v2026.1`, the tree emacz_zephyr pins), riscv64-unknown-elf-gcc 13.2 | Compiles and links. Manual cache maintenance on; also built coherent with warnings as errors (our sources clean; the board's link fails only on its own RWX segment warning, made fatal). |
| Linux provider | `make W=1` against Ubuntu's 6.8.0-149-generic headers, x86_64, gcc 13.3 | Builds with no warnings. |
| Linux provider, 32-bit ARM | `make W=1` against linux-xlnx 6.6.80, `ARCH=arm`, Ubuntu's arm-linux-gnueabihf gcc 13.3: `multi_v7_defconfig` (32-bit `dma_addr_t`, built kernel, so modpost checks every symbol) and `multi_v7_lpae_defconfig` (64-bit `dma_addr_t` and `phys_addr_t`) (2026-11-14) | Builds with no warnings; modpost resolves every symbol; no 64-bit division helper is pulled in. The driver sets a 32-bit DMA mask, so on LPAE the buffers it gets fit its 32-bit address registers. |
| Linux binding | `make dt_binding_check` (dtschema, linux-xlnx 6.6.80 meta-schemas) on `bard0,axidmazero-lite.yaml`; `dt-validate` of the ZCU106 DTB (`sw/linux/dts`) against the processed schemas, emacZero's `bard0,emaczero.yaml` included (2026-11-14) | The example's node name failed `^dma-controller(@.*)?$`; fixed. Then clean. The DTB has no finding on the nodes it adds (the PL clock, bus, GPIO, DMA and MAC); planted errors in the DMA and MAC nodes are caught. dtschema crashes on the stock `zynqmp.dtsi` display ports (scalar `reg`), so the DTB check ran with a local workaround that skips those entries. `bard0` is not in the kernel's `vendor-prefixes.yaml`; an upstream submission adds it. |
| Linux provider on hardware | ZCU106 shell (`fpga/zcu106`: the emacz_zephyr `zcu106_r5` design with the lite core in place of the AXI DMA, 150 MHz), Linux 6.12.60 arm64 (linux-xlnx, Buildroot gcc), built `W=1`; the unmodified emacZero driver over it, 1000BASE-X to a PC, emacZero's `linux_bench.py` (2026-11-13) | Builds with no warnings. Both drivers probe; ping, TCP, UDP, both directions and a 300 s soak run, the MAC's and the interface's counters agree in every test of the first run; in the moderated run's 300 s soak they differ by one frame (27,858,296 against 27,858,297 sent), the size of loss the driver's read-and-clear fold of the MAC counters allows (`sw/linux/zcu106/results`). With interrupt moderation 16/10 the 300 s soak runs at 932 Mb/s received and 922 sent. 20 `ifdown`/`ifup` cycles and `rmmod`/`insmod` are clean. Fault recovery (`fpga/zcu106/linux_fault_test.py`, a descriptor corrupted over JTAG while Linux runs): RX `desc` 6 of 6 and `decerr` 6 of 6; TX (corrupted behind a STOP, then ENABLE) `decerr` 5 of 5 and `desc` 4 of 5, each with one channel fault and one emacZero datapath restart. Afterwards UDP is lossless both ways, except in the failed TX run, which lost 16 packets at the PC, a PC-side loss that fault-free runs also show. Re-run with the reviewed script: TX `decerr` 6 of 7 and `desc` 6 of 6, RX 3 of 3; the failing run again recovered correctly and then lost packets at the PC. Rates against the AXI DMA: `fpga/zcu106/README.md`. |
| Shared driver | Unchanged in all of the above, the lite cosim variants and the Arty board test, in simulation and on an Arty A7-100T (both tiers) | Passes |

Measured on the same board on 2026-11-09, emacz_zephyr's methods,
1472-byte UDP payloads, 100 MHz. RX is offered at 90 Mb/s for 20 s. The
AXI DMA column is emacz_zephyr's own shell and app at `dd8a3bc`. The
lite shell then had a one-burst RX FIFO (the default until 2026-11-13);
these rates are CPU-bound (below), not FIFO-bound. Rates are in Mb/s:

| Load | AXI DMA | Lite |
|---|---|---|
| TX, unthrottled, 5 s | 23.04 | 22.58 to 22.95 |
| TX while RX takes 3 | 19.68 | 18.96 to 19.22 |
| RX at 25, lossless? | yes | yes |
| RX at 90 offered (3 runs) | 32.7 to 34.5 | 29.1 |

- **TX** is the same within run-to-run spread.
- **RX saturation** is about 17% lower: re-measured on 2026-11-10, 28.0
  to 28.9 against 34.3 to 34.6. What was measured:
  - CPU: both builds are saturated at 90 Mb/s offered. Lite spends 6%
    more CPU per frame at 25 Mb/s and 18% more per delivered frame at
    90.
  - Where: half of the extra is the socket's `memcpy`, in its word-merge
    loop for a source that is not word-aligned. The rest is spread over
    the stack (`net_if_ipv4_is_addr_bcast_raw`, mutexes, `ethernet_recv`).
    The DMA driver's own functions are small in both builds.
  - The shell: a DDR probe (a pointer chase over 1 MiB, and copies out of
    invalidated buffers) gives the same cycle counts on both bitstreams:
    81 cycles per miss and 33.5k per 1472-byte copy. That copy is
    compute-bound: it takes 31k cycles even from the cache.
  - Code layout: shifting all code by 8 to 1024 bytes (sample option
    `-DEMZ_LITE_TEXT_PAD`), including `memcpy` placed at the AMD
    image's address, gives 28.0 to 28.9.
  - Data layout: shifting `.bss` and the pools by 256 bytes to 8 KiB
    (`-DEMZ_LITE_DATA_PAD`) gives 28.2 to 28.7.
  - Interrupts: moderation like the AXI DMA's (32 completions or
    40 us) or 4 / 20 us gives 28.3 to 28.8.
  - Relative code layout explains most of it. The 32 KiB I-cache is
    direct-mapped, and uniform shifts keep the conflicts between hot
    functions. Packing the profiled hot functions at the start of `.text`
    removes them (emacz_zephyr's `read_pc_samples.py hot-ld`; neither
    image above had a list). Measured on 2026-11-10 with 12 s runs at 90
    offered (two per image, four where noted) and 5 s unthrottled TX runs
    (as many as the RX runs):

    | Image | RX at 90 offered | TX |
    |---|---|---|
    | AXI DMA, no list | 34.6, 34.5 | 23.0 |
    | AXI DMA, RX + TX list (27 KiB) | 37.6, 34.3 | 28.9 |
    | Lite, no list | 28.3 to 28.6 (4 runs) | 22.8 |
    | Lite, RX list (14 KiB) | 32.7 to 32.9 (4 runs) | 25.8 |
    | Lite, RX + TX list (20 KiB) | 30.6, 28.1 | 24.6 |
    | Lite, RX + TX list (27 KiB) | 27.9 to 30.5 (4 runs) | 26.1 |

    The sample now packs the 14 KiB RX list by default
    (`boards/arty_a7_vex_hot_text.ld`, `CONFIG_EMACZ_APP_HOT_TEXT`). A
    bigger list is not better: what it leaves out still aliases onto it.
    About 5% remains against the AXI DMA without a list, and more against
    the AXI DMA with one.
  - Re-measured on 2026-11-22 over a switch on a busier LAN (20 s at 90
    offered): AXI DMA without a list 32.7 on its first run, then 34.2 to
    34.5 (5 runs); lite with the RX list 32.72 to 32.75 (3 runs). PC
    samples of both at 25 Mb/s, where nothing is dropped, give lite 13%
    more CPU per frame. The two largest shares of that are `memcpy` and
    `emz_rx_refill`, each 3.4% of the AXI DMA's per-frame cost.
    `emz_rx_refill` is the same source in both drivers. Its samples
    land where it re-enables interrupts, so they stand for the DMA
    driver's reload and start that run under its lock.
  - One thing found inside that: the shared driver wrote each descriptor
    word as four byte stores, because the slot pointer is a byte pointer.
    On this write-through D-cache that is 16 bus writes per descriptor,
    and the doorbell's cache clean waits for them. The AXI DMA driver
    writes words. With word accesses on little-endian GCC and Clang
    builds (the byte loop stays for the others), the lite measured 33.00
    to 33.08 (3 runs). That gain is about 1%, inside the swings code
    moves alone cause (below), and has not been re-profiled, so it is not
    separated from layout. About 4% remains, not explained.
  - On that LAN the AXI DMA build lost 14 frames in the MAC (RX_DROP) in
    each 20 s run at 25 Mb/s (2 runs); the lite lost none.
  - Re-measured on 2026-11-26 on a direct cable (20 s at 90 offered, 5
    runs each, both suites passing): AXI DMA without a list 34.41 to
    34.53; lite with the RX list 33.37 to 33.60. About 3% remains.
  - Tried then, and not kept: Zephyr's `start()` skipping the two
    `STATUS` reads per refill and TX frame (a doorbell without its state
    check while the driver knows the channel is RUNNING), with and
    without the `IRQ_ARM` write. Both measured 30.3 to 32.2, 1.4 lower
    than the same source without them. Removing a register read cannot
    cost time by itself: the DMA driver's functions are not in the hot
    list, so any change in their size moves the code after them, which
    is the layout effect above. A change this small cannot be judged by
    a single image.
- **DROP_NORES matters.** Without `DMA_AXIDMAZERO_LITE_RX_DROP_NORES`,
  the lite RX saturated at 24.2 to 25.6. The MAC passed on 31k
  truncated frames per run (`RX_ERR_OVERFLOW`), each DMA'd and then
  discarded.

**Fault recovery** (`run_fault_test.py`, 2026-11-10). Over JTAG it
corrupts the RX descriptor at `PROD - 1` while 5 Mb/s of traffic runs:

- `desc`: CONTROL = 0, a DESC_MALFORMED fault;
- `decerr`: a buffer outside the DMA master's map, a DECERR on the
  payload write (`AXI_WR_PAYLOAD`) with the rest of the packet
  discarded.

Each run passes when the driver counts one `rx_dma_failed`, the channel
returns to RUNNING with ERROR_INFO clear, every packet sent in the next
2 s arrives, and TX answers.

- First version: `decerr` 7 of 7, `desc` 12 of 13. The failing `desc`
  run recovered but then lost 8 frames, counted in `errors.rx`, in the
  next 2 s. It came minutes after the cable was reconnected, before the
  test printed the MAC's CRC count or the core's drop count. Likely
  cause: the refill gap of the next item. Frames the core drops for
  want of a buffer (DROP_NORES) go into errors.rx and not into the MAC's
  RX_DROP, which is what that run showed. Not reproduced since the fix
  (below, and 8 of 8 on 2026-11-22, each with the core's drop count
  unchanged after recovery).
- Recovery then re-enabled RX with one buffer posted and refilled the
  rest afterwards; with DROP_NORES, frames in that gap were dropped
  (Astra 122). It now posts every free buffer before `dma_start()`.
- With that fix, 8 of 8 runs pass (2 of them inside the suite), and
  each fault costs exactly one frame.

**Layout sensitivity.** The recovery fix moved code without touching
the RX path, and RX at 90 Mb/s offered went from 29.1 (3 runs, within
0.05) to 27.2 to 28.6 (3 runs).

**TX faults** (`run_fault_test.py --chan tx`, 2026-11-14). A TX
descriptor is posted only for as long as its frame takes to send. While
the board sends 20 Mb/s (the app's `t` benchmark), the test clears
emacZero's `CTRL.tx_en` over JTAG. The MAC then takes no new frame, the
core stalls part-way through one, and the driver queues frames behind it
until its 16 TX buffers are used (senders get `ENOBUFS`; no recovery
starts). The test corrupts the last one queued and sets `tx_en` again;
every path restores `CTRL` and reads it back. A STOP of the channel, as
the Linux test uses, does not hold under Zephyr: the driver's
`dma_start()` for each frame ENABLEs a QUIESCENT channel, which is the
documented API behaviour. A run passes when the driver counts one
`tx_dma_failed` and no `rx_dma_failed`, the channel runs with ERROR_INFO
clear, RX is exact over the next 2 s, and every datagram the board sends
in the next 2 s arrives (emacz_zephyr's `run_tx_accounting.py`).

The test now reads the ring size from `LITE_INFO` (the ZCU106 core has
128 entries, the Arty's 256) and takes the DECERR address per shell:
the Arty's, 0x1F00_8000, is ordinary DDR on the ZCU106, where the first
RX `decerr` run therefore wrote a frame into unused memory and raised no
fault. `run_board.py` passes 0x87E0_8000 there. These runs were on the
ZCU106 R5 (section 4), and passed RX `desc` 4 of 4 and `decerr` 3 of 3 (with the corrected address), TX `desc` 6 of 6 and `decerr` 6 of 6, each TX fault with 16 frames queued. The Arty was
not rerun with this version: the PC's link was cabled to the ZCU106.

Not done:

- the emacZero patches in the emacZero repositories: the Zephyr ones
  are applied in this repository's copy of the driver, the Linux ones
  written and tested on the ZCU106 but not yet applied there;
- a 32-bit ARM Linux run. The build is checked (section 4) and the
  Zephyr drivers run on a 32-bit ARM core (the R5), but there is no
  Zynq-7000 board here, and Linux on the ZCU106 runs AArch64.
