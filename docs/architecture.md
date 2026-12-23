<!--
  axidmaZero - architecture
  Author: Leonardo Capossio - bard0 design - hello@bard0.com
  Copyright (c) 2026 Leonardo Capossio
  SPDX-License-Identifier: Apache-2.0
-->

# axidmaZero - Architecture

The full core's stage 1 packet core is complete. Stage 2 adds a 512-bit
memory bus, optional data realignment, `NONHALT`, address windows, split
masters, and a jumbo frame profile with four AXI bursts in flight per
direction. Lite uses ABI 0.6 for 8-bit streams and ABI 0.7 for 32-bit
streams; a build with the optional TX TUSER output (`TX_USER`) reports
ABI 0.8 at either width, and any build with `ADDR_BITS` above 32 reports
ABI 0.9. The bare-metal, Zephyr and Linux drivers share the Lite probe.
Sections 15 and 16 track implementation status. The
[performance guide](performance.md) dates and labels the measured results.

## Index

- [1. Goal](#1-goal)
- [2. Why: what the AMD AXI DMA costs emacZero today](#2-why-what-the-amd-axi-dma-costs-emaczero-today)
- [3. Constraints](#3-constraints)
- [4. Architecture](#4-architecture)
- [5. Register apertures](#5-register-apertures)
- [6. Compatibility: native only](#6-compatibility-native-only)
- [7. Native queue ABI](#7-native-queue-abi)
- [8. Datapath](#8-datapath)
- [9. Packet layer and emacZero integration](#9-packet-layer-and-emaczero-integration)
- [10. Video frame-buffer channels](#10-video-frame-buffer-channels)
- [11. Reset, quiescence and faults](#11-reset-quiescence-and-faults)
- [12. Protection, attributes, observability](#12-protection-attributes-observability)
- [13. Software](#13-software)
- [14. Verification and hardware acceptance](#14-verification-and-hardware-acceptance)
- [15. Staging](#15-staging)
- [16. Lite personality](#16-lite-personality)
- [17. Out of scope (deliberate cuts)](#17-out-of-scope-deliberate-cuts)
- [18. Top risks](#18-top-risks)
- [19. Open decisions](#19-open-decisions)

## 1. Goal

A generic, fast, full-featured AXI DMA in portable Verilog-2001 with no vendor
IP, that:

1. Replaces the AMD AXI DMA 7.1 (PG021) in front of
   [emacZero](https://github.com/lcapossio/emacZero) in the emacz_zephyr
   (Zephyr) and emacZero Linux systems, with its own drivers.
2. Runs on any FPGA vendor (AMD, Intel, Lattice, Gowin, Efinix, ...) with
   the same RTL and the same drivers.
3. Has one native ABI that removes the measured PG021 pain points and gives
   a direct NAPI/Zephyr packet path for small-frame performance. No PG021
   (or other vendor) register compatibility - see section 6.
4. Is a general-purpose DMA (MM2S, S2MM, later MM2MM), not an Ethernet-only
   engine.
5. Covers video: a frame-buffer writer (capture, the role of AMD
   `v_frmbuf_wr`) and reader (display), built from the same mover library,
   for vtpgZero, the ArduIMX477_KV260 camera pipeline and KV260_DP.

## 2. Why: what the AMD AXI DMA costs emacZero today

From emacZero's Linux README (`sw/linux/README.md` in the emacZero
repository, newer than the commit the `emacZero` submodule pins) (ZCU106, A53 @ 1.2 GHz, Linux 6.12.60,
AXI DMA 7.1 SG, 32-bit MM, 8-bit streams, no DRE, 150 MHz, non-coherent):

| Pain point | Consequence |
|---|---|
| Stopping/resetting either channel resets the whole core | Any error rebuilds both TX and RX, clears the other channel's IRQ enables |
| 32-bit address width (as built) | RAM above 4 GB needs `GFP_DMA32`/SWIOTLB bounce |
| No DRE | Every TX frame copied into an aligned bounce buffer |
| Per-descriptor dmaengine cost, ~1 MM2S IRQ per 1.5 frames | 60-byte TX: 6.4 % (burst 1) / 18.5 % (burst 16) of 1G line rate |
| IRQ threshold/delay quirks (threshold > 255 ignored, delay off by default) | Lone frames can wait forever without `xlnx,irq-delay` |
| `terror` arrives with the last byte | An external block must drop bad frames before the DMA |
| TX is cut-through on GMII/RGMII | An external store-and-forward FIFO is required to avoid underrun |

The small-frame ceiling is mainly a **software** cost (dmaengine descriptor
prep/submit/callback per frame), amplified by the hardware configuration; it
is not shown to be an intrinsic hardware limit. A faster DMA through the same
dmaengine path will not fix it - the native ring path (sections 7, 13) is what
addresses it. Note: newer upstream `xilinx_dma` allows tail extension while
busy (6.12 vendor branch does not); re-measure on newer kernels before
attributing the gap.

The Zephyr patches emacz_zephyr carries (0001-0003) are all driver fixes
(cache coherency, descriptor placement, halt reporting), not workarounds for
hardware quirks.

## 3. Constraints

- bard0 project conventions (to be mirrored in-repo in CONTRIBUTING.md:
  sync resets, no
  latches, reg0 = ASCII ID, reg1 = version, Python-only scripting, CI,
  lint in regression, vendor-specific primitives behind wrappers).
- Verilog-2001 (matches emacZero; Icarus + Verilator + Yosys friendly).
- No vendor IP; RAM/FIFO/CDC behind wrappers with portable behavioral
  defaults and optional vendor implementations.
- License: Apache-2.0 (matches emacZero).
- One core, from a very minimal DMA to a bandwidth-first high-performance
  one (user requirement, 2026-10-31). Optional features sit behind
  `CAPS0` bits, and every width and size is a synthesis/simulation
  parameter (section 8). The performance profile is the design centre:
  the smaller builds are reductions of it, not a separate design, and no
  simplification taken for a small build may cap the large one.

## 4. Architecture

[Full packet datapath block diagram](diagrams/full.svg)

```
            AXI4-Lite (CSR)
                  |
   +--------------+-------------------------------------------+
   |  Management CSR  (ID, VERSION, CAPS, global reset,       |
   |                   fault records, counters, windows)      |
   |                  |                                       |
   |   Queue frontend: SQ/CQ rings, contiguous SQ prefetch,   |
   |   CQ publication, IRQ moderation, per-queue reset        |
   |                  |                                       |
   |   Packet scheduler (SOP/EOP across buffers, RX spill/    |
   |   truncate/drop policy, late-error aggregation)          |
   |                  |                                       |
   |   Internal command / completion interface                |
   |        |                               |                 |
   |   AXI4 read engine                AXI4 write engine      |
   |   (align, narrow edges,           (WSTRB, 4K split,      |
   |    4K split, credits)              BRESP tracking)       |
   |        |                               |                 |
   |   MM2S stream packer              S2MM stream unpacker   |
   +--------|-------------------------------|-----------------+
            |  m_axis                        |  s_axis
     [opt. TX store-and-forward]     [opt. RX error-drop buffer, not
                                      needed: terror goes to the CQ]
            |                                |
         emacZero s_axis               emacZero m_axis (+terror,tsof)
```

AXI master topologies (elaboration parameter): **merged** (one AXI4 master
for queue and payload traffic) or **split** (one queue master plus one
payload master), so
descriptor/completion traffic can be isolated and carry its own
AxCACHE/AxPROT. The first profile is merged. The `stage2_split` profile
uses `m_axi_q_*` for SQ, CQ and status records and `m_axi_*` for payloads.
The queue port uses one outstanding burst per direction and buffers at
most four commands. Each split mover uses its own address width inside
the core. Global reset drains both ports, and the RX scheduler still
waits for the payload's B responses before issuing its CQ entry.

Key ideas:

- **iDMA-style split**: frontends turn descriptors into internal commands;
  the backend movers know nothing about descriptor formats.
- **One native software interface** for every channel type; the
  frontend/backend split keeps a future compatibility frontend possible
  but none is planned.
- **Packet layer is separate** from the memory mover (reusable with other
  producers/consumers), enabled per instance in the emacZero wrapper.
- **One repository, one mover library, specialised cores.** Packet
  (Ethernet) and frame (video) channels are fixed per channel at
  elaboration and have their own schedulers and stream adapters; they
  share the backend RTL, SQ/CQ mechanics and management conventions. An
  optional combined wrapper merges several cores behind one AXI master
  with a QoS arbiter (section 10). Reusing backend RTL is the default;
  sharing one backend *instance* between channels is an implementation
  option, not a requirement. No runtime packet/video personality switch.
- Reset domains are per logical core and per queue: resetting one queue
  (e.g. Ethernet TX) never resets another queue or an unrelated video
  channel in the same wrapper.

## 5. Register apertures

64 KiB CSR window:

| Offset | Aperture |
|---|---|
| `0x0000` | Management: `0x00` ID = `0x4158445A` ("AXDZ", most-significant byte first), `0x04` VERSION (ABI major/minor + implementation revision, layout frozen in stage 0), then CAPS bits, numeric limits (queue count, descriptor revisions, address widths, ring/length limits, IRQ vector count), global reset, fault records, counter snapshot, address windows, IRQ pending summary and queue-to-vector routing |
| `0x1000 + q x 0x400` | Queue `q` block (up to 16 queues, ending at `0x4FFF`): SQ/CQ base and size, status-record address, SQ producer doorbell, CQ consumer, epoch, moderation, IRQ arm, control/reset/state |

Rules:

- **Doorbells are counters**: writing the 32-bit SQ producer publishes every
  entry up to that sequence; rewriting the same value is harmless; an
  illegal advance is rejected and recorded as a fault. Same for the CQ
  consumer (returns credits).
- **64-bit values on 32-bit AXI-Lite**: low/high shadow words, writable
  only while the queue is disabled, latched atomically by CONFIGURE/ENABLE.
  Live 64-bit counters and fault addresses are read through an explicit
  snapshot, never two plain reads.
- Command/doorbell registers reject partial (WSTRB) writes without side
  effects; ordinary storage registers honour strobes. Out-of-range
  accesses get a defined response.
- First profile: **one level-high aggregated IRQ**; per-queue routing to N
  vectors is in the ABI and advertised.
- Rings and status records may live in DDR or in on-chip RAM reachable by
  the queue master (2 queues x 16 entries x 32 B SQ + CQ = 2 KiB): same
  ABI, no second interface.

Device tree compatible: `bard0,axidmazero` (plus a per-core-type string
for packet and frame cores).

## 6. Compatibility: native only

Decision (2026-10-29): **no PG021 register/descriptor compatibility**, and
no other vendor DMA compatibility. All software is our own: bare-metal C,
Zephyr DMA driver plus emacZero backend, Linux dmaengine provider plus
emacZero netdev backend, V4L2 bridge for video.

Consequences:

- The ABI is designed only for performance and correct recovery: per-queue
  reset, 64-bit addresses, SQ/CQ rings, `terror` in the completion, no
  64-byte linked descriptors, no PG021 IRQ threshold/delay quirks.
- emacz_zephyr moves from the upstream Xilinx AXI DMA driver (and its
  carried patches 0001-0003) to our Zephyr driver; the emacZero Linux driver
  gets a native-ring backend instead of `xilinx_dma`.
- No unchanged vendor driver can be reused, so the first board feedback
  comes from our bare-metal reference driver: it is written together with
  the RTL, co-simulated against it, and brought up on the Arty in stage 1.
  Co-simulation does not replace early hardware feedback.
- emacz_zephyr's DMA recovery test edits PG021 descriptors and registers
  (`scripts/run_dma_recovery_test.py`); it is replaced by a native test
  (malformed entry submitted before publication, or a deterministic fault
  target) that asserts RX-local recovery while TX continues, stale-epoch
  rejection, exact buffer reclamation and subsequent RX accounting.
- Comparison with the AMD AXI DMA is done at application level (same
  tests and traffic, same reported numbers as `emacZero/sw/linux/README.md`
  and the emacz_zephyr suites), not by swapping IP under an unchanged
  driver.
- The frontend/backend split leaves room for a compatibility frontend if a
  real user ever needs one; none is planned.

## 7. Native queue ABI

Per queue: a contiguous **submission queue (SQ)** and a separate
**completion queue (CQ)**, power-of-two rings of 16 to 65,536 entries
(implemented limits advertised; full capacity usable, no hidden empty
slot), plus a hardware-written **64-byte status record**. Decided: separate
SQ/CQ (not in-place writeback) - CPU and hardware writes stay on different
cache lines, the safe choice for non-coherent systems, and completions can
be polled from NAPI.

Status record (aligned to at least the platform cache-maintenance granule):
`+0x00` CQ producer, `+0x04` SQ fetch consumer, `+0x08` epoch, `+0x0C`
state/fault summary, rest reserved. The words are not an atomic multi-word
snapshot.

SQ entry (32 B, little-endian):

| Off | Field | Meaning |
|---:|---|---|
| 0x00 | `src_addr` (64) | MM2S/MM2MM source |
| 0x08 | `dst_addr` (64) | S2MM/MM2MM destination |
| 0x10 | `length` (32) | bytes, or RX buffer capacity |
| 0x14 | `cookie` (32) | opaque, returned in CQ |
| 0x18 | `control` (32) | opcode, TX SOP/EOP, notify request; reserved bits must be 0 (rejected otherwise) |
| 0x1C | `metadata` (32) | packet-constant TUSER[15:0], TID[7:0], TDEST[7:0] |

CQ entry (32 B):

| Off | Field | Meaning |
|---:|---|---|
| 0x00 | `cookie` | from SQ |
| 0x04 | `sq_seq` | consumed SQ sequence |
| 0x08 | `actual_bytes` | bytes in this buffer |
| 0x0C | `packet_bytes` | total packet length (valid at EOF) |
| 0x10 | `metadata` | captured packet metadata |
| 0x14 | `epoch` | queue incarnation |
| 0x18 | `status` | SOF/EOF, BAD_FRAME (`terror`), TRUNCATED, ABORTED, error class |
| 0x1C | `cq_seq` | wrap/stale detection |

Ownership: 32-bit modulo counters, occupancy always below 2^31 and bounded
by ring size; producer = next slot to publish, consumer = next slot to
consume. SW writes the SQ producer doorbell; HW reports the SQ fetch
consumer (not permission to reuse a buffer); HW publishes the CQ producer
in the status record; SW returns the CQ consumer. Exactly one CQ entry per
consumed packet SQ entry, retired exactly once; SOF/EOF describe packet
aggregation. Zero length is invalid.

A buffer may be reused only after (a) its CQ entry is published, or (b)
the queue is confirmed memory-quiescent, has been reset (an accepted
queue `RESET`, or a global reset: in `QUIESCENT` the pending
submissions stay and `ENABLE` resumes them, abi.md section 12) **and**
software cancels and accounts for every outstanding entry (published-unfetched, fetched-
unstarted, partly transferred, completed-unpublished, or lost behind a
failed CQ/status write). An epoch change alone is not enough.

Publication order (hardware): payload writes complete with the documented
visibility attributes -> CQ entries written and their BRESPs received ->
status-record producer write **completed** -> IRQ. Decided (stage 0):
payload, CQ and status writes are always issued non-bufferable
(`AWCACHE[0] = 0`, forced), so a BRESP comes from the final destination;
cacheable write attributes only on an I/O-coherent port whose responses
come from the point of coherency (docs/abi.md section 11).

CPU recipe: fill payload and SQ -> cache clean -> release barrier ->
doorbell write (platform MMIO accessor). Polling: invalidate and read the
status record (or map it uncached) -> acquire barrier -> invalidate/read
CQ entries -> invalidate/read payload. Coherent memory removes cache
maintenance, not ordering.

IRQ moderation per queue: packet count (counted at EOF), idle timer and
maximum notification age (age of the oldest unnotified completion), in
1 us units; fault notification bypasses moderation. `IRQ_ARM` carries the
expected CQ consumer: hardware arms and notifies immediately if committed
work already differs, so nothing is lost at NAPI exit. v1 needs correct
publication and bounded notification latency; CQ burst batching is a later
optimisation.

Independent per-queue reset/halt/recover. Optional non-halting mode: a
payload error is reported in the CQ and the queue continues.

Metadata scope: only packet-constant sidebands and aggregated error flags.
Arbitrary per-beat TUSER is not preserved across memory (it would need its
own storage format).

## 8. Datapath

- MM data width 32..512 (power of two), stream width 8..512 (power of two),
  independent. A 512-bit MM bus supports 32-byte SQ and CQ entries
  (movers.md section 10).
- Byte-granular unaligned source and destination is a **discoverable build
  capability** (CAPS bit), built as three registered stages: stream
  pack/unpack -> byte reservoir/aligner at MM width -> burst planner.
  Aligned-only builds (the stage 1 profile) specialise away the shifter and
  reject unsupported alignment before any payload access.
- Reads: no over-fetch outside the transfer by default (narrow edge beats);
  an over-fetch fast path only for regions declared as plain RAM.
- Writes: exact WSTRB, never read-modify-write.
- Bursts: INCR, 4 KiB boundary split, configurable max length (default
  16-32 beats; up to 256 allowed). Outstanding reads/writes with credits;
  read data space reserved before AR is issued. The number of AXI IDs is
  a parameter; with several, the mover reorders responses so its results
  stay in order (movers.md section 7).
- S2MM: AW issued only once enough bytes are buffered to know the burst
  length; short burst flushed at TLAST (an issued AW cannot be cancelled).
- RX buffer overflow policy, per queue: Ethernet single-buffer (truncate,
  drain to TLAST, report TRUNCATED), generic SG (spill to next buffer with
  SOF/EOF). Exactly-capacity + TLAST
  completes without consuming an extra descriptor.
- Stream contract v1: contiguous valid bytes, partial final beat allowed,
  no sparse TKEEP, zero-length TLAST policy documented.
- The frontend/mover interface (commands, results, data beats, burst
  split, retirement, flush) is specified in [movers.md](movers.md). Byte
  shifting lives only in the DRE aligner. Gathered TX segments are joined
  inside the read mover (`JOIN`), and RX spill continues source bytes
  inside the write mover. Line and buffer writes on a shared write mover
  are split into bounded pieces, so no FIFO has to hold a whole line. Aligned-only builds therefore require whole-word
  lengths for continued TX segments and for RX spill buffers (abi.md
  section 9).

### Build parameters

Every width and size is a top-level Verilog parameter, set per instance
for synthesis and per test for simulation; nothing is a `define` or an
edited source. The reference model takes the same set
(`model/axidmazero_model/build.py`), the RTL rejects an illegal set at
elaboration (`$error`, plus `$fatal` for simulators that skip
elaboration tasks), and the regression elaborates and simulates every
reference profile and checks that each illegal case is refused by both.

| Parameter | Range | Software sees it in |
|---|---|---|
| `NUM_QUEUES` | 1..16 | `QUEUE_INFO` |
| `NUM_VECTORS` | 1..16 (4-bit `IRQ_ROUTE` fields) | `QUEUE_INFO` |
| `MAX_GATHER` | 1..255; above 1 if and only if `CAPS0.TX_GATHER` | `QUEUE_INFO` |
| `NUM_WINDOWS` | 0..16, above 0 if and only if `CAPS0.ADDR_WINDOWS` (the window block ends below the queue registers) | `QUEUE_INFO` |
| `Q_ADDR_BITS`, `P_ADDR_BITS` | 32..64 | `BUS_INFO` |
| `MM_BYTES_LOG2` | 2..6 (32..512-bit payload bus) | `BUS_INFO` |
| `ST_BYTES_LOG2` | 0..6 (8..512-bit packet stream) | `BUS_INFO` |
| `RING_LOG2_MAX` | 4..16 (sets the ring index widths) | `RING_INFO` |
| `MAX_LEN` | 1..2^32-1 | `MAX_LEN` |
| `COUNTER_BITS` | 0, or 32..64 with `CAPS0.COUNTERS` | `COUNTER_INFO` |
| `CAPS0` | defined bits only, consistent with the above | `CAPS0` |
| `HAS_FRAME`, `FORMATS`, `FRAME_MAX_LINE_BYTES`, `FRAME_MAX_LINES` | frame queues if and only if `CAPS0.FRAME_WRITE` or `FRAME_READ`; `FORMATS` only defined formats, at least one; `FRAME_MAX_LINES` 1..65,536 (16-bit mover line tag) | `DESC_INFO`, `FORMATS`, `FRAME_MAX_*` |
| `CLK_HZ`, `TS_FREQ` | unsigned 32-bit; `CLK_HZ` non-zero; `TS_FREQ` non-zero if and only if `CAPS0.TIMESTAMP` | `CLK_HZ`, `TS_FREQ` |
| `MAX_BURST` | 1..256 beats, at most 4 KiB | not visible |
| `RD_OUTSTANDING`, `WR_OUTSTANDING` | 1..64, per master | not visible |
| `AXI_IDS` | at least 1 | not visible |
| `TX_BUF_PACKETS` | 1..4 maximum packets per TX packet buffer, at most 65,536 beats | not visible |

The implementation-only parameters are used by the datapath RTL from
stage 1. Further ones (queue-master data width in split builds, video
stream width, FIFO and elastic buffer depths) are added with the blocks
that use them, under the same rules. The mover command and result words
have fixed widths sized for the largest build; a build drops the bits it
can prove constant (movers.md, packed words), so a narrow build pays
nothing for them.

### Build profiles

Reference builds, checked by the regression (`PROFILES` in
`build.py`). Resource and throughput figures are to be measured, not
promised.

| | Minimal | Ethernet (1G) | Performance | Video |
|---|---|---|---|---|
| Payload bus | 32-bit | 64-bit | 256-bit | 128-bit |
| Packet stream | 8-bit | 8-bit | 64-bit | 32-bit |
| Addresses (queue, payload) | 32, 32 | 32, 32 | 64, 64 | 40, 40 |
| Queues, vectors | 2, 1 | 2, 1 | 8, 8 | 4, 2 |
| Largest ring | 16 | 1,024 | 65,536 | 64 |
| Max packet | 1,518 | 1,518 | 9,018 | 9,018 |
| Burst, outstanding (rd/wr), AXI IDs | 16 beats, 1/1, 1 | 32 beats, 4/4, 1 | 4 KiB, 16/16, 4 | 1 KiB, 8/8, 1 |
| `CAPS0` (all but Minimal also have the ABI 0.5 optional facilities: `WATCHDOG`, `FAULT_DETAIL`, `AXI_ATTR_RW`, `MAX_PACKET_RW`, `TX_METADATA`, `EPOCH_ECHO`) | none | `TX_GATHER` (16), `RX_OFFSET`, `TX_SAF`, `MODERATION`, `COUNTERS` | `DRE`, `TX_GATHER` (32), `RX_SPILL`, `SPLIT_MASTER`, `IRQ_ROUTING`, `NONHALT`, `MODERATION`, `TX_SAF`, `COUNTERS` | `DRE`, `FRAME_WRITE`, `FRAME_READ`, `FRAME_REPEAT`, `TIMESTAMP`, `MODERATION`, `COUNTERS` |
| Counters | none | 64-bit, 1,280 FF per queue | 64-bit, 1,280 FF per queue | 32-bit, 640 FF per queue |
| TX packet buffer | 512 beats (1 packet) | 256 beats (1) | 1,024 beats (2) | 1,024 beats (1) |

- **Minimal** has no optional block, not even the facilities ABI 0.5
  made optional (abi.md section 4). Without `CAPS0.COUNTERS` it loses
  the starvation diagnosis (`DROP_NORES`, `NORES_CYCLES`) that the
  Ethernet build relies on, and without `CAPS0.WATCHDOG` software must
  bound its own waits and recover a stalled stream with
  `GLOBAL_CTRL.RESET`; that is the trade it makes.
- **Ethernet** is the emacZero 1G build. Stage 1 is this build without
  gather and moderation, with one transaction outstanding per
  direction. `RX_OFFSET` word-aligns the IP header with no shifter.
- **Performance** is the design centre (section 3): bursts fill the
  4 KiB AXI limit, 16 bursts are in flight per direction, queue traffic
  has its own master. Its 64-bit stream rules out `RX_OFFSET`, so it
  gets `NET_IP_ALIGN` from `DRE` by posting buffers 2 bytes past a word
  boundary (section 9).
- **Video** captures and displays 4K-class frames (lines up to 16 KiB,
  4,320 lines) with timestamps.

### Bandwidth

The performance profile sets the rules; the smaller builds keep them with
smaller parameters. Two exceptions, both in the TX packet buffer
(section 9): a build whose buffer holds a single maximum packet leaves
a gap of one read latency between full-size packets, and every build
leaves one idle clock between packets on the TX stream, inside the
MAC's inter-frame gap.

- Every stage moves one full-width beat per clock. There is no bubble
  between beats, bursts, commands or packets, and long paths get
  register slices rather than a lower clock.
- Payload bursts are as long as `MAX_BURST` allows and split only at
  4 KiB boundaries and buffer ends. Aligned buffers use full-width beats
  throughout; with DRE, an unaligned buffer is full width after its
  first beat.
- The read and write sides run concurrently. Reads are issued ahead up to
  `RD_OUTSTANDING`, with data space reserved. A write burst is issued once
  its length is known, which needs its bytes buffered; with several
  bursts in flight that costs latency, not throughput.
- Descriptor traffic is batched. SQ entries are fetched several per burst
  when published, CQ entries completed together are written as one burst,
  and one status write covers every CQ entry published before it. The
  publication order allows all three (abi.md section 11). In split-master
  builds queue traffic never waits behind payload bursts.
- The publication order serialises one entry's payload, CQ and status
  writes, not successive entries: entries are pipelined, so throughput is
  set by the outstanding counts, not by write-response latency.
- Small packets are the hard case: 64-byte frames at 1G need 1.488 Mpps
  per direction, and 10G needs ten times that. Descriptor traffic per
  packet is about the size of the payload (below), so batching matters
  as much as bus width.

Descriptor traffic is a first-class bandwidth consumer: 60-byte payload +
32 B SQ + 32 B CQ per packet, full duplex at 1.488 Mpps per direction is
about 369 MB/s at 1G (3.69 GB/s at 10G), before publication writes.

## 9. Packet layer and emacZero integration

- **TX packet buffer** (every build, decided 2026-11-03): a buffer in
  front of the TX stream adapter. The TX scheduler reads a packet (one
  `MOVE` per segment, `JOIN` between, issued whole: movers.md section 4)
  only once the buffer has room for all of it, so the read mover's
  output never waits for the MAC. It is the data space that lets reads
  run ahead (section 8), and in a merged build it keeps SQ fetches on
  the shared read mover from stalling behind a slow sink. Its size is a
  build parameter of at least the maximum packet: with exactly one, the
  next full-size packet is read only once the previous one has left, a
  gap of one read latency between packets; the performance profile
  doubles it. With `TX_SAF` a packet waits until it is all stored, so
  packets follow without a gap only while the buffer holds two maximum
  packets plus one read latency of beats (the performance build's
  power-of-two rounding leaves 460 beats over), and the reads run faster
  than the stream drains, as with a stream narrower than the payload bus
  (every reference profile); at equal rates a packet longer than the one
  before it waits for its own tail. The [measured cost](performance.md) comes from beats that
  round up to a power of two and carry 9 sideband bits each, 1 to 1.5
  block RAM tiles at 1,518 bytes, 4 at 9,018 on a 128-bit bus, 7.5
  doubled on a 256-bit bus. A packet already on the stream finishes on
  STOP and FAULT (abi.md section 12). A packet starts only once the
  previous one's TLAST has left the stream adapter, so a packet is
  committed only as it goes onto the stream itself, never while it
  waits inside the adapter (one idle clock between packets). On FAULT
  the packets not yet offered to the stream are dropped from the buffer
  (`flush`) and complete with `ABORTED`, their issued reads still
  finishing; the youngest reservation, if none of its reads were issued,
  is withdrawn (`rsv_undo`), as no payload work is issued for it; a queue
  `RESET` never discards bytes of a packet already offered;
  `GLOBAL_CTRL.RESET` discards the buffer.
- **TX store-and-forward** (`CAPS0.TX_SAF`): decides only when the stream
  starts, using the packet buffer above (no second store). With it, a
  packet starts once it is fully buffered, so GMII/RGMII cut-through TX
  never underruns, and a read error drops the packet before any byte
  reaches the MAC. The failing segment comes from the command results:
  a beat that ends a chain may carry an earlier segment's `TAG`
  (movers.md section 4). Without it, the stream starts at the first
  beat and a read error reaches the MAC as the beat's error flag.
  Not needed when emacZero's
  `TX_CSUM_OFFLOAD` is on: `rtl/net/tx_csum_off.v` stores each frame whole
  and commits it before sending, ahead of the framer on every PHY path
  (checked); the DMA's packet buffer then stays at its minimum size. Also
  not needed on the MII path
  (`mii_tx_saf` is already store-and-forward); GMII/RGMII without checksum
  offload is the case that needs it.
- **RX payload path** (decided 2026-11-03): RX payload writes share the
  write mover (with the CQ publishers in a merged build, with the other
  RX queues in every build) under the `CHUNK` rule of movers.md
  section 10. A byte FIFO between the RX stream adapter and the write
  mover holds each packet's bytes; the scheduler issues a piece of at
  most `CHUNK` bytes only once the FIFO holds it or the packet's `END`.
  Its state is per RX queue (ownership and reset isolation, section 4);
  the RAM may be shared.
  - Admission stays at the packet's first offered beat (abi.md
    section 9; the model's `RxInput`): the SQ entry and CQ credit are
    taken before the first beat enters the FIFO, an admitted packet
    keeps flowing and a dropped one stays dropped. `NORES_CYCLES`
    counts at the input; a full FIFO after admission is backpressure,
    not starvation.
  - Single-buffer truncation, STOP and FAULT act at the FIFO input (revised
    2026-11-06, replacing drop reports and `TRUNC` pieces). At the
    packet's budget, `min(LENGTH, RX_OFFSET + min(MAX_LEN, MAX_PACKET))`,
    the beat that reaches it (exactly or beyond) goes into the FIFO with
    `TKEEP` trimmed and `TLAST` forced, and the port discards the tail
    up to the stream's `TLAST`, counting it into `PACKET_BYTES`
    (`TRUNCATED` if the tail held bytes); the entry waits for that
    `TLAST`. A packet dropped for want of buffers that is still on the
    input when the queue leaves `RUNNING` becomes resynchronisation. On leaving
    `RUNNING` (STOP, FAULT) or on a global reset, a packet still on the
    input is cut: an empty `TLAST` beat ends it in the FIFO, the port
    resynchronises, and the entry completes `ABORTED` and `TRUNCATED`.
    So the FIFO holds whole packets, every byte taken is written (the
    RX offset included), no piece carries `TRUNC`, and a packet that
    ended on the input before a STOP or fault still completes normally.
    An owed entry whose payload write failed (first fault or later) has
    the rest of its packet popped up to its `END` once its issued pieces
    are back, without waiting for the `END` to reach the FIFO (a FIFO
    full of the packet must drain for it to arrive); if its last piece
    already took the `END`, only the `END` position is retired. The
    owed entries after it go on.
    Packets after the fault boundary are drained at the FIFO output,
    never bulk-cleared, once nothing is owed. Fetched entries that
    have no packet are retired `ABORTED` on STOP. Resynchronisation
    survives a queue `RESET`; `GLOBAL_CTRL.RESET` clears it and the
    FIFO.
  - Pieces: a piece of `CHUNK` bytes goes once the FIFO holds them;
    once the packet's `END` is in the FIFO, `CHUNK` pieces while more
    than `CHUNK` bytes remain, then a last piece of
    `min(CHUNK, budget - planned)` bytes, which the `END` ends. An empty
    packet still gets one piece. An `END` beat without bytes (a cut, or
    a null `TLAST` beat, after a full word left the packer) must be
    consumed too: the last piece then goes only with fewer than `CHUNK`
    bytes left, possibly none. An entry's CQ write waits for the
    results of all its pieces (movers.md section 7).
  - With `RX_POLICY=SPILL`, the input packs through the packet limit and
    the scheduler assigns one buffer and CQ credit at a time. Each buffer
    publishes independently after its writes retire. Another data byte
    establishes a continuation, so an exact fit followed by `TLAST`
    still uses a single buffer. Offset zeros belong to the first buffer.
    Only the EOF completion carries the packet byte count and frame
    status. A payload error belongs to the buffer it affected.
  - A continuation waiting for its SQ entry or CQ credit can backpressure
    the already-admitted packet. Intermediate completions return credits
    even while the tail is waiting. On STOP or FAULT with no assigned
    successor, the queue discards the tail through END. Software drops
    the incomplete chain when the queue stops or faults. Previously
    published completions stay valid. A new packet starts after
    resynchronisation through the old packet's `TLAST`.
  - Sizing: FIFO bytes >= `CHUNK` + input rate x G + margin, where G is
    the longest time the write mover may leave the queue unserved. On a
    shared write mover a CQ write can wait behind the mover's
    2^`CMD_LOG2` outstanding commands and the arbiter's two held ones
    (RX pieces of at most `CHUNK` bytes, other queues' CQ batches and
    status writes), then behind the other high-class requesters'
    commands the round robin serves first (at most one each), plus
    write-response time.
- **RX `terror`**: recorded as BAD_FRAME in the CQ; the driver drops the
  frame (data was already in memory) and never delivers a packet before
  its EOF completion. This removes the external pre-DMA drop buffer the
  current systems need; it stays available as an optional block. The error
  flag must survive packing and any CDC. With emacZero's RX checksum
  checker on, a frame without BAD_FRAME passed only the checks the checker
  covers (it skips fragments, IPv6 extension headers, tunnels, ...); the
  driver keeps its restricted parse before marking a checksum verified.
- **BAD_FRAME and TRUNCATED are not faults**: the driver drops and counts
  the frame and the queue keeps running - no reset (both current clients
  reset the DMA on any completion error; that must not carry over).
  Descriptor, bounds, AXI read/write, CQ/status-publication and watchdog
  faults each get their own recovery policy.
- **TX read error after bytes reached the MAC**: emacZero's TX input has no
  abort signal, and its checksum frame store has no cancel. Omitting TLAST
  leaves an incomplete frame; forcing TLAST sends corrupt data. Decided
  (2026-10-29): the DMA's own TX store-and-forward, which drops the frame
  before any byte leaves, is required wherever read errors must be
  contained; no emacZero change. A sufficient TX
  frame store must exist in every stage whose acceptance uses a cut-through
  MAC path (GMII/1000BASE-X); stage 7 "integrated packet buffers" is only an
  optimisation.
- RX accounting moves with the drop location: MAC rejection, DMA
  starvation/drain, BAD_FRAME, truncation and stack drops are counted
  separately (the old external gate counters go away). The DMA's share
  needs `CAPS0.COUNTERS`, which the Ethernet profile includes.
- **RX alignment**: the IP header should be word-aligned so the stack's
  copy runs word-wise (emacz_zephyr measured about twice the RX rate on
  uncached buffers). The emacZero backends set `Q_CFG.RX_OFFSET = 2` if
  the build has `CAPS0.RX_OFFSET` (8- or 16-bit streams, no shifter, so
  it fits the aligned-only stage 1 profile); otherwise, with `CAPS0.DRE`,
  they post RX buffers 2 bytes past a word boundary; otherwise they run
  unaligned.
- `tsof` is redundant with SOF tracking; used for checking only.
- DMA completion means "left the DMA", not "left the wire".
- An `axidmazero_emaczero` wrapper wires the DMA, the packet layer and
  `eth_mac_sys` with the right options.

## 10. Video frame-buffer channels

Consumers checked in this workspace: vtpgZero (AXIS video, `tuser` = SOF,
`tlast` = EOL, 1/2/4/8 pixels per clock, BPC 8-16, RGB / YUV444 / YUV422 /
RAW, interlaced fields with FID, external frame sync); ArduIMX477_KV260
(IMX477 -> CSI-2 -> CSC -> scaler -> `v_frmbuf_wr`; its DT requests
`xbgr8888`, `y8` and `nv12`); KV260_DP (vtpgZero -> custom DDR writer ->
PS DPDMA -> DP TX). KV260_DP's reader is the hardened PS DPDMA, so the PL
**writer** is the first replacement there; a PL frame reader serves other
display pipelines and other FPGA vendors.

### Frame write (capture)

```
 AXIS video -> video adapter -> plane FIFOs -> 2D/plane scheduler -> line cmds -> shared write engine
              (SOF/EOL check,   (Y, UV, ...)  (raster order,        (tagged:        (same as packet path)
               layout decode,                  frame admission)      chan, epoch,
               gearbox)                                              plane, line)
```

- **Ownership = the native SQ/CQ model.** Maps directly onto V4L2 vb2:
  queued buffer -> frame SQ -> capture -> all planes retired -> frame CQ
  -> `vb2_buffer_done()`.
- **Admission at SOF**: a frame starts only with a valid descriptor, a frame
  context and a reserved CQ credit; otherwise the whole frame is drained and
  dropped (counted; sequence number still increments; no CQ entry per drop).
  A buffer posted mid-frame waits for the next SOF.
- **Malformed frames** (early/late/missing EOL, unexpected SOF, overflow,
  source gone): drain accepted AXI operations, complete with ERROR (first
  error position recorded), resynchronise ([movers.md](movers.md)
  section 9, frame abort). A late EOL never writes past the
  configured geometry. An unexpected SOF ends the old frame with ERROR.
- **Lines are tagged commands**, scheduled in raster arrival order (NV12
  produces Y and UV in the same frame time - Y-plane-then-UV would need a
  frame of buffering). Retirement is aggregated internally; no descriptor
  or CQ entry per line.
- **The source cannot be backpressured.** Plane FIFOs are sized from a
  service-gap contract: `elasticity >= peak active-line rate x max
  service gap + margin`. 1080p60 YUV422 peaks at about 297 MB/s during
  active lines (14.9 KB per 50 us gap). Starting point to prototype:
  32 KiB per YUV422 capture channel (about eight RAMB36), double for
  RGBx. A finite FIFO cannot promise zero loss under unbounded DDR stalls;
  it promises counted frame drops, bounded writes and recovery.
- Configuration is latched per admitted frame; a format change never
  reinterprets an active frame.
- SOF timestamp (documented clock and epoch), frame sequence, per-plane
  bytes/lines, FID sampled at SOF (separate-field buffers in v1; weaving
  later).

### Frame read (display)

Same SQ/CQ, different retirement rule: "hold last" keeps the current
buffer device-owned while it repeats. A buffer is released only after its
replacement is committed and its accepted reads have retired; all planes
switch atomically at a frame boundary; configured black before the first
frame; repetitions are counted, not completed. PRESENTED/vblank events are
separate from buffer release and never travel as ownership-returning CQ
entries: they use a distinct event mechanism (event counter + IRQ cause,
defined in stage 0) or are left to the display integration. Native repeat
is not general cyclic DMA.

### Descriptors

| Ring | Entry | Contents |
|---|---|---|
| Packet SQ / CQ | 32 B / 32 B | unchanged (section 7) |
| Frame SQ | 128 B | up to 3 planes x (64-bit base, line bytes, lines, stride, 64-bit capacity bound), format, flags, cookie, versioned extension pointer (page lists later) |
| Frame CQ | 128 B | cookie, sequence, timestamp, per-plane 64-bit bytes and lines, FID, status, first-error position, drops; reserved space |

Same publication order, epochs and credits as the packet rings. At frame
rates, descriptor size costs nothing measurable.

### Video adapter (layout, not image processing)

Three different jobs, kept apart:

| Job | Where |
|---|---|
| Packing/layout: component order, padding, bit placement, planar split | Video adapter, beside the DMA |
| Sampling conversion: 4:4:4 -> 4:2:2 -> 4:2:0, chroma siting | Optional separate block |
| CSC, scaling, debayer | Upstream/downstream, not in this project |

- The memory path keeps power-of-two widths. A **gearbox** turns
  non-power-of-two video beats into full internal beats (RGB888 at 2 PPC:
  four 6-byte beats -> three 8-byte beats); only the last beat of a line
  may be partial; packing state resets at every line.
- The adapter must decode the **source** layout: vtpgZero pads each pixel
  slot before multiplying by PPC, PG278 packs multi-pixel beats differently.
  Same width does not mean same layout.
- v1 formats: RGB888/BGR888, XRGB/XBGR8888 (explicitly mapped), YUYV/UYVY,
  NV16/NV12 (8-bit), packed YUV444, GREY8 and RAW/mono in 16-bit
  little-endian containers (IMX477 RAW12, vtpgZero RAW). Dense packed
  formats (MIPI RAW10, XV15, P010, RGB1010102) later - each has its own
  layout. Every advertised format gets a byte-exact pattern test (the
  workspace already needed an RGBX FourCC fix for `xilinx_frmbuf`).
- NV12 W x H: Y plane W bytes x H lines; UV plane W bytes x H/2 lines;
  independent bases and strides.

### Scatter-gather levels

| Level | Packet channels | Frame channels |
|---|---|---|
| Descriptor-driven (no simple/register mode in v1) | Yes: SQ/CQ rings | Yes: frame SQ/CQ |
| One transfer over several buffers | TX gather: SOP/EOP across SQ entries (skb fragments mapped directly, no linearising copy); RX: spill mode with per-buffer lengths, or single-buffer truncate | Planes are separate buffers; one frame = 1-3 plane records |
| Page-scattered buffer | n/a (each SQ entry is already one buffer) | v1: each plane contiguous **in the device's DMA address space** (CMA / `vb2-dma-contig`, or an IOMMU mapping where present). Later: per-plane **page list** |

Page-list frame mode (implemented in stage 8; extension mechanism reserved
in v1). Translation sits **above** the mover, which keeps working on
contiguous DMA-address commands. Fixed 4 KiB pages:

```
span        = (lines - 1) x stride + line_bytes
u           = first_page_offset + y x stride + x
page_index  = u >> 12
dma_address = page_list[page_index] + (u & 4095)
```

- Reserved in v1: a versioned **extension pointer** in the frame
  descriptor that carries, per plane, page-list mode/version, first-page
  offset (0..4095), entry count/table bound and flags. v1 hardware rejects
  a non-zero extension before any access; later hardware advertises page
  lists without changing the descriptor stride.
- Entries are DMA addresses (not physical). Bursts stop at line ends,
  logical page ends and AXI boundaries. All arithmetic and bounds are
  overflow-checked; prefetch never reads past the table; table reads and
  every translated access are checked against the windows.
- The page index is derived from the logical offset (strides above 4 KiB
  skip entries; short lines can share a page, so the current translation is
  kept, not refetched per line). Positive, non-overlapping strides only.
- Isochronous capture: table fetches get guaranteed service and reserved
  credits and are prefetched before SOF admission; a translation miss
  during capture means bounded writes, a counted frame error and recovery.
  FIFO depth = peak rate of new pages consumed x worst table-fetch latency
  + margin (16 entries per plane = 128 B as a starting point).
- Overhead: 0.2 % only for densely used pages (8 B per 4096 B); a 64-byte
  line on a fresh page each row costs 12.5 %.
- Pages, mappings and the table stay owned until all payload and table
  accesses retire; prefetch responses carry frame/queue/epoch tags.
- Software: `vb2-dma-sg` gives mapped DMA-address segments that the driver
  expands into the table; `USERPTR` (pinning, mapping, lifetime) is a
  separate software feature.

### Sharing a master with Ethernet

Arithmetic (decimal MB/s, payload + descriptors): 1G full duplex small
frames about 369; 1080p60 YUV422 capture 249; 1080p60 YUV422 read 249
(RGBx32 read 498). Combined about 867 (about 1,116 with RGBx read). A
64-bit master at 150 MHz has 1.2 GB/s per read and per write channel;
the real limit is the interconnect and DDR mixed service, and PS DPDMA
consumes DDR bandwidth too.

- Burst-level arbitration (16-32 beats), never a whole-line grant.
- Urgency from FIFO level (capture: free space, display: occupancy),
  weighted/deficit scheduling with bounded urgent service; guaranteed
  progress for Ethernet and SQ/CQ traffic (no unlimited strict video
  priority - descriptor starvation would kill packet service).
- Per-class reserved contexts and credits; per-class AxQOS.
- Admitted load below 80 % of measured reserved service (initial rule).
- Separate masters when head-of-line blocking breaks the bounds, when PS
  ports give useful isolation, or when the buffering exceeds the BRAM
  budget.
- 4K60 is a separate, wider-bus configuration: per direction NV12 0.75,
  YUV422 1.00, RGB888 1.49, RGBx32 1.99 GB/s.

### Video compatibility

Native only (section 6). For reference: `xilinx_frmbuf` (PG278 driver)
exists only in linux-xlnx, not mainline; mainline `xilinx_dma.c` supports
AXI VDMA (PG020), but VDMA has no format-aware packing. Existing vendor
clients use the private `xilinx_xdma_v4l2_config()` API and would need
adapting anyway. PG278's autorestart can keep using a completed buffer -
the opposite of the native ownership guarantee.

## 11. Reset, quiescence and faults

- Per-queue state machine: `DISABLED -> CONFIGURED -> RUNNING -> STOPPING
  -> QUIESCENT`, plus `FAULT`, which keeps outstanding-transaction tracking
  until quiescence. Each transition has an observable acknowledgement.
- Separately observable conditions: memory-quiescent, stream-boundary /
  stream-quiescent, buffer-empty. MAC-drained belongs to the integration
  (the DMA cannot infer it from its own completions). The contract states
  exactly when payload, rings, status records and frame stores may be
  freed or reconfigured.
- Cancellation ledger: the contract defines what happens to entries that
  are published-unfetched, fetched-unstarted, partly transferred,
  completed-unpublished, or lost behind a failed CQ/status write (see the
  reclamation rule in section 7).
- Error classes (frozen in stage 0, with severity and continuation
  policy): BAD_FRAME / TRUNCATED (not faults), descriptor malformed,
  bounds, AXI read, AXI write, CQ write, status-publication, watchdog.
- Epoch: 32-bit, installed only after quiescence, never reused while a
  stale access or publication could survive; stale IRQs are defined.
- A reset never abandons AXI obligations: stop issuing; finish accepted
  AW/W; drain accepted reads; keep transaction tracking until retirement;
  never drop TVALID mid-handshake.
- Watchdogs report a stuck target; they do not pretend to cancel AXI
  transactions (AXI has no cancel). Recovery from a dead slave needs
  system-level reset.
- Fault records in the management aperture (queue, sequence, address,
  operation class, response) for errors the CQ cannot carry (e.g. a failed
  CQ write).
- Resources (response space, completion credits, contexts) reserved before
  work is accepted; CQ full stalls new work, never overwrites.

## 12. Protection, attributes, observability

- Optional address windows checked on every access class (descriptor read,
  payload read, payload write, completion write), with overflow-safe
  `base + length` and per-burst footprint checks. Not an IOMMU.
- AxCACHE/AxPROT/AxQOS configurable per port with validated defaults;
  AxCACHE does not create coherency.
- Optional snapshot counters per queue (`CAPS0.COUNTERS`; the list is
  in abi.md section 7): packets, bytes, descriptor fetches, starvation
  (`DROP_NORES` and the time without a buffer, `NORES_CYCLES`, which
  tells a starved RX queue from a slow one in either `DRAIN` mode),
  packet results, faults, notifications. Each is 64 bits in the register
  map with `COUNTER_BITS` (32..64) implemented, advertised in
  `COUNTER_INFO`; a queue's counters cost about 2 x 10 x `COUNTER_BITS`
  flip-flops (live and snapshot copies), the largest optional cost of a
  small build. Snapshot/latch semantics, no read-to-clear races. FIFO
  high-water marks and longest stalls are implementation debug counters
  outside the ABI.
- AXI4-Lite slave: independent AW/W, WSTRB honoured, always responds.

## 13. Software

All in-repo, all sharing one register/ABI header. Structure, per OS:

- **One queue service** owns the MMIO, IRQs, rings, publication, cache
  operations and recovery of an axidmaZero instance.
- **Clients claim queues exclusively** (one owner per queue, never two):
  either a native client (the emacZero backend) or a generic DMA-API
  adapter (Zephyr DMA API, Linux dmaengine) for peripherals whose
  transfers fit that API.
- Both emacZero backends use **native rings directly**. The generic Zephyr
  DMA API cannot carry per-completion results (buffer, length,
  BAD_FRAME, metadata), batches, or SOP/EOP gather, and the current Zephyr
  emacZero driver already depends on a Xilinx-private call
  (`dma_xilinx_axi_dma_last_received_frame_length()`).
- The generic adapters reject unsupported cyclic, chaining,
  address-adjustment and reload combinations explicitly; no hidden packet
  flags in unrelated config fields. Linux dmaengine termination suppresses
  normal callbacks for terminated transfers and synchronises outstanding
  accesses.
- Linux emacZero backend selection by device tree: native queue references
  select the native backend; existing `dmas`/`dma-names` select the current
  dmaengine backend, which stays for the existing AMD AXI DMA shells.
  Ambiguous descriptions are rejected; `-EPROBE_DEFER` is propagated; no
  silent fallback.
- DMA mapping against the real bus-master device; DMA masks from the
  implemented address width.
- Zero-copy TX needs a software checksum fallback before mapping
  unsupported packets, mapping rollback, and skb retention until every
  fragment retires.
- Licensing (decided): Apache-2.0 for the project; Linux kernel sources
  (and any code shared into kernel builds) dual `GPL-2.0-only OR
  Apache-2.0`, as the existing emacZero Linux driver already does.
- "Same drivers on every vendor" means one implementation with platform
  hooks (cache, IRQ, DMA mapping, board integration), not identical code
  paths.
- Lessons from the AMD AXI DMA under Zephyr
  (emacz_zephyr `docs/xilinx_axi_dma_issues.md`) that are the queue
  service's job, not the hardware's:
  - enable a queue's interrupt only after it is configured, and handle
    an interrupt for a queue that is not running;
  - place rings and status records in a devicetree memory region (an
    uncached window where the CPU cannot do cache maintenance), never
    in a small default heap, and check every allocation;
  - one writer per doorbell: refill from the ISR and from threads under
    one lock, so a doorbell never moves backwards (hardware faults it
    with `SEQ_ILLEGAL` rather than reopen owned buffers);
  - a TX buffer is reused only after its CQ entry is published; burst
    senders do not share a slot buffer;
  - recovery is per queue: on `FAULT`, consume the CQ to
    `MEM_QUIESCENT`, `RESET`, reconfigure and refill that queue only,
    and test it with a zero-length descriptor (`DESC_MALFORMED`, no
    memory write).

| Component | Channel type | Purpose |
|---|---|---|
| Bare-metal C reference driver | Packet + frame | Defines/validates the ABI, used in C co-simulation and first board tests |
| Zephyr queue service + emacZero Zephyr backend | Packet | Replaces the Xilinx AXI DMA path in emacz_zephyr |
| Zephyr DMA API adapter (`bard0,axidmazero`) | Packet | Generic peripherals on claimed queues |
| Linux queue service + emacZero netdev native-ring backend | Packet | Driver owns SQ/CQ directly, NAPI polls the CQ (axienet-style); targets the small-frame gap |
| Linux dmaengine adapter | Packet | Generic peripherals on claimed queues |
| Bare-metal frame API (`configure`/`queue`/`poll`/`release`) | Frame | Simple capture/display without an OS |
| Linux V4L2/vb2 capture bridge over the native queue driver | Frame | Replaces `v_frmbuf_wr` + `xilinx_frmbuf` in camera pipelines |
| Linux display path (DRM plane or dmaengine with `DMA_PREP_REPEAT`/`LOAD_EOT`) | Frame | PL display pipelines |

`dmaengine_prep_interleaved_dma()` is used only where a transfer really
fits it: its `frame_size` is chunks per template, not image planes, and it
carries no pixel format.

Small native drivers are written alongside the RTL, not after: they are
part of designing a usable ABI. There are three platform families but
several independent providers/backends (plus later video integrations);
each is budgeted and staged separately.

## 14. Verification and hardware acceptance

- Lint: Verilator `--lint-only -Wall`, before every build and in CI.
- Unit/integration: cocotb (+ cocotbext-axi) on Icarus and Verilator,
  random latency, backpressure, error injection and independent channel
  progress; sim heartbeat.
- Scoreboards beyond protocol: byte conservation, exact lengths, no
  completion before payload visibility, no duplicate retirement, bounds,
  reset epochs; missing TLAST, malformed flags, ring wrap, >4 GB addresses,
  CQ-write faults.
- Formal: SymbiYosys AXI4/AXI4-Lite/AXIS properties on the engines and CSR.
- Reuse axiZero's synthesizable AXI4 protocol checker and traffic generator
  (sim and on-board).
- **C driver co-simulation**: a Verilator C++ harness links the real
  bare-metal C driver. The driver gets platform hooks (MMIO, barriers,
  cache maintenance, DMA allocation/address translation, time); MMIO drives
  an AXI-Lite bus model, polling and time hooks advance simulation;
  synthetic DMA addresses (including above 4 GiB) map to model memory,
  never host pointers; delayed responses and separate CPU/device memory
  views test cache handling; interrupts are dispatched outside RTL
  evaluation. cocotb stays an independent lane (protocol, randomisation,
  scoreboards); a Python model of the driver is a reference model, not
  C-driver co-simulation.
- Publication-order tests: no CQ before payload visibility, no status
  producer before CQ, no IRQ before status, under random write-response
  delays.
- CI (as built): four Linux runners split the RTL tests
  (`run_tests.py --shard K/4`); the first also runs the tools check,
  the generated-docs check, lint (Verilator 5.020), the model tests,
  the C checks and the C driver co-simulation. Windows runs the
  `--no-rtl` subset. Formal checking is not in CI yet.
  Everything is driven by Python entry points, tools found on PATH,
  relative paths, ignored build directories, heartbeat/watchdog output,
  clean-checkout runs.
- emacZero loopback integration sim (DMA -> MAC TX -> loopback -> MAC RX ->
  DMA).
- Hardware:
  - Arty A7-100T (emacz_zephyr, 100 MHz, 100M MII): bare-metal bring-up,
    then the emacz_zephyr suite (RX accounting, DMA error recovery, TX,
    RX+TX) on our Zephyr driver. Cannot validate 1G.
  - ZCU106 (Linux A53 + Zephyr R5/Vex, 1000BASE-X, 150 MHz): same block
    design with the AMD AXI DMA replaced by axidmaZero; the same
    application workloads, traffic and reported numbers as
    `emacZero/sw/linux/README.md`, so throughput compares directly
    (vendor-specific recovery injection, register inspection and gate
    counters are replaced by native equivalents); RAM above 4 GB.
  - A non-AMD board (e.g. Agilex 5 DE25-Nano used by axiZero) to prove
    vendor neutrality.
  - KV260 (video): vtpgZero byte/layout tests; IMX477 capture replacing
    `v_frmbuf_wr`; KV260_DP writer replacement; mid-frame STREAMOFF and the
    existing 150-transition mode-switch regression adapted to the new
    driver.
- Video sim: vtpgZero -> writer -> memory -> reader byte-exact loopback
  for every advertised format, framing faults (early/late EOL, glitched
  `tuser`, held sidebands under backpressure), starvation, display
  underflow and ownership/release ordering.
- Every reported number states board, clocks, widths, frontend, buffering,
  software revision and traffic pattern.

## 15. Staging

Order decided 2026-10-29: Ethernet first, video after; the shared core is
designed with video in mind from stage 0 (frame descriptor format, tagged
line commands, per-core/per-queue reset domains) so video plugs in
without rework.

| Stage | Deliverable | Acceptance |
|---|---|---|
| 0 Foundations and contracts | Repo, lint, cocotb, C-harness skeleton, CI (PROJECTS.md checklist below); normative contracts: internal command/completion, packet and frame ring ABI, tagged line commands, plane bounds, page-list extension reservation, display release and event rules, ownership, publication order, cancellation, reset/quiescence state machine, error classes, register map with offsets/access/reset values, CAPS bits; Ethernet integration contract (BAD_FRAME vs faults, starvation, missing TLAST, TX read-error containment, mode-change draining) | Executable contract / reference-model tests (malformed descriptors and geometry, frame events, sequence wrap); optional CSR skeleton |
| 1 Minimal native Ethernet, bare-metal on Arty | 2 queues (TX=0, RX=1); 8-bit streams; 64-bit MM; merged master; aligned buffer bases (unsupported alignment rejected); any valid packet length; one outstanding transaction per direction, one AXI ID; 4 KiB split, exact WSTRB, bounded reads; 32 B SQ/CQ, 16 entries; status publication; single-buffer packets, 1518-byte limit, BAD_FRAME / truncate / drain; per-queue stop/reset with AXI obligation tracking; polling plus one level IRQ; existing MII store-and-forward path; real bare-metal C driver in the C harness and on the board | Board: ID/version/CAPS read, CSR strobes; varied lengths, repeated ring wrap, 4 KiB crossing; data and guard regions, lengths, ownership checked; bad-frame drop; RX starvation recovery; RX stop/reset under traffic while TX continues; with the intended cache policy. Sim: full regression, protocol checker, formal, lint |
| 2 Full packet features + Zephyr | Unaligned (DRE) build, TX gather, RX spill, deeper outstanding, multiple IDs only if useful, moderation (count/idle/max-age) and rearm, split masters, jumbo (9018), TX frame store integration for cut-through paths, continue-after-payload-fault mode; Zephyr queue service, emacZero Zephyr backend, Zephyr DMA API adapter; native recovery test replacing `run_dma_recovery_test.py` | emacz_zephyr Arty suite on our driver (with the native recovery test and new RX accounting); ZCU106 Zephyr shells (1000BASE-X, TX frame store present) |
| 3 Linux | Linux queue service, emacZero netdev native-ring backend (device-tree selected; existing dmaengine backend kept), dmaengine adapter | ZCU106 throughput vs the AMD AXI DMA numbers in `emacZero/sw/linux/README.md` under the same workloads; >4 GB addresses; ifup/ifdown, rmmod, soak |
| 4 Frame write v1 | 2D/multi-plane capture, video adapter + gearbox, v1 formats, stream-clock CDC, timestamps, separate fields, bare-metal API, V4L2 bridge | vtpgZero byte/layout tests; KV260_DP writer replacement; IMX477 capture; starvation/error recovery; mode-switch regression |
| 5 Frame read v1 | Reader, unpacking, SOF/EOL generation, external sync, hold-last/release | Byte-exact writer/reader loopback; ownership and underflow tests; PL display on hardware where available |
| 6 Mixed-channel qualification | Combined wrapper, shared-master QoS arbiter, credit isolation | 1G minimum frames full duplex + declared video load concurrently; measured service gaps, FIFO margins, reset isolation |
| 7 Throughput scaling | Wider buses, CQ burst batching, more contexts, integrated packet buffers (optimisation only), more AXI IDs only if measured useful | 10G-class and selected 4K60 configurations, each with stated formats and DDR contention |
| 8 Consumer-driven extensions | MM2MM, general cyclic, page-list frame SG, hardware genlock pools, weaving, dense formats | Per-feature contracts with a named consumer |

Hardware targets (to be measured): full-duplex 1.488 Mpps per direction
**hardware service rate** with 64-byte frames at 1G, stated DDR contention;
Fmax >= 150 MHz on UltraScale+ -2 and >= 125 MHz on Artix-7 -1 for the 1G
configuration. OS-stack throughput is reported separately: a 1.2 GHz A53
has about 806 cycles per minimum frame in one direction.

### Stage 0 freeze list

Frozen with ABI 0.2 (2026-10-31), except the items still open below
(see "Stage 0 status"):

| Contract | Proposal |
|---|---|
| Queues | First packet core 2 queues (TX=0, RX=1); ABI up to 16 per instance; direction/type fixed at elaboration, discoverable per queue |
| Queue CSR stride | `0x400`, queue `q` at `0x1000 + q x 0x400` |
| Rings | Separate SQ/CQ, 16..65,536 entries, power of two, full capacity usable; base alignment and entry strides frozen |
| Counters | 32-bit modulo, occupancy < 2^31; exact producer/consumer/sequence definitions |
| Status record | 64 B: CQ producer, SQ fetch consumer, epoch, state/fault summary |
| Addresses | 64-bit LE in the ABI; implemented width 32..64 per port, advertised; non-zero unsupported upper bits rejected |
| Lengths | 32-bit, zero invalid; first profile 1518 stream bytes (no FCS), jumbo profile 9018; `packet_bytes` on truncation defined (observed vs stored) |
| TX gather | Max segments (start: 32, advertised), whole-packet publication, total-length and metadata checks, malformed / missing SOP/EOP behaviour |
| Frame geometry | All 128 B SQ / 128 B CQ offsets; positive stride >= line bytes; non-zero dimensions; overflow-safe 64-bit span/capacity checks; extension pointer for page lists |
| Internal commands | Queue, epoch, transaction id; address, length, direction; packet/frame/plane/line tags; result and retirement rules; no Ethernet-only TLAST assumption in the movers |
| Counters / time | Optional statistics (`CAPS0.COUNTERS`), 64 bits in the map with 32..64 implemented, snapshot; moderation in 1 us; timestamp clock and epoch discoverable |
| IRQs | One aggregated level IRQ first; mask / pending / W1C / rearm races defined; vector routing in the ABI |
| Reset | State machine and quiescence conditions of section 11; cancellation ledger |
| Errors | Flag bits and class codes, severity, continuation policy |
| CAPS | Bits for DRE, TX gather, RX spill, frame write/read, page lists, repeat, MM2MM, status writeback; numeric limits registers |

Provisional (only their capability/limit reporting is frozen): FIFO,
prefetch and burst depths, outstanding counts, arbitration weights,
default moderation thresholds, RAM implementations, number of physical
masters, extra AXI IDs, non-AMD board, later formats.

### Stage 0 tooling and documentation

`main` branch; Python-only tooling with PATH discovery (missing tool ->
immediate report); GitHub Actions; lint before every build and in the
regression; `.gitignore` for build artifacts, root-level build directories
(`vivado/`, `quartus/`, ...); author + year + SPDX headers; README with
what/index/features/how to use and test/author/license/resources and Fmax
with conditions; measured build-loop times; one-off
scripts never tracked; clean-checkout run tested.

### Stage 0 status (2026-10-29)

Done:

- **Freeze (ABI 0.2, 2026-10-31).** The queue ABI ([abi.md](abi.md)) and
  the internal mover contract ([movers.md](movers.md)) are frozen after
  repeated external reviews, except the items listed under "Still open"
  below. A compatible addition raises `ABI_MINOR`; an incompatible change
  raises `ABI_MAJOR`. ABI 0.3 (2026-11-03) adds what clears the queue
  counters (abi.md section 7); ABI 0.4 (2026-11-06) bounds `CQ_CONSUMER`
  and the armed `CQ` comparison by the latest status write issued
  (abi.md sections 5 and 11, BUG-094). ABI 0.5 (2026-11-07) puts the
  watchdog, the fault record, programmable AXI attributes, the runtime
  packet limit, TX metadata and the epoch echo behind `CAPS0` bits, so
  the minimal build can leave them out (abi.md section 4); a driver
  accepts only the 0.x minors it supports.
- **ABI definition.**
  - `abi/axidmazero_abi.toml` is the single source.
  - `scripts/gen_abi.py` generates the C99 header with layout static
    asserts, the Verilog constants header and the `docs/abi.md` tables.
    CI runs it with `--check`.
  - `docs/abi.md` holds the normative semantics.
- **Internal mover contract** ([movers.md](movers.md),
  `abi/axidmazero_mover.toml`): command, result and beat layouts with a
  generated Verilog header; read/write semantics, `JOIN` for gather
  (read only after `EOP` is fetched), `TRUNC` with tail drops in the port
  so no command waits for a missing `TLAST`, per-queue write flush for
  STOP and frame abort, window checks in the movers (overfetch included),
  results in order with `TID`/`GEN` checks, and publication order gated
  on results in every master topology.

- **Reference model** (`model/axidmazero_model`):
  - ring arithmetic;
  - packet and frame descriptor validation, with overflow-safe geometry;
  - queue state machine;
  - reclamation ledger;
  - publication-order checker;
  - build parameters, their CAPS0 consistency rules and the reference
    profiles;
  - `PKT_RX` input admission (place, drop or hold), RX offset accounting
    and the starvation counters;
  - mover contract: command legality, deterministic burst split, read
    and write mover executors, result and beat checkers;
  - TX completion (`txcpl.py`): each segment's CQ entry from the TX
    packet buffer's `done`/`done_drop` and the read results, through the
    CQ reservations and the FAULT boundary, with a publication trace for
    `pubcheck`, which also checks that a status update publishes whole
    groups (a packet's owed entries; the FAULT boundary ends one).
    Conventions abi.md leaves open: `ACTUAL_BYTES` from the read results
    (0 with no reads issued), `PACKET_BYTES` 0 for a dropped packet; a
    read error faults at its segment without `NONHALT`, and always for
    `BOUNDS` (a window violation); a packet not sent that completes in
    FAULT has its other owed segments `ABORTED` (its error result may
    follow its drop), the faulting one `ERROR` only; with `NONHALT` a SAF
    error drop is a packet result. STOP sends admitted packets, pending
    open decision 4 (section 19).
  - 466 conformance tests.
- **`rtl/axidmaz_mgmt_csr.v`.**
  - Implements ID, VERSION, CAPS, limits, `COUNTER_INFO`,
    `GLOBAL_CTRL`, `GLOBAL_STATUS`, `IRQ_PENDING`, optional `IRQ_ROUTE0/1`, `WATCHDOG_US`,
    `SNAPSHOT` and the fault record (one record for the core, fed by
    every queue's fault events: lowest queue first, `OVERFLOW` for the
    rest of a clock), and refuses an illegal build parameter set at
    elaboration (2026-11-06: stage 1 core-top block).
  - Forwards queue `q` at `0x1000 + q*0x400` (`q < NUM_QUEUES`) to the
    queue blocks: a registered write clock, and a read sampled one clock
    after the AR handshake. A queue write waits while `RESET_BUSY` is
    set. The management registers keep their values across a global
    reset. Builds with `CAPS0.ADDR_WINDOWS` expose up to 16 windows.
    Configuration is writable when all queues are disabled and persists
    across software reset. Both movers apply it during command setup.
  - Lint is clean under Verilator `-Wall`.
  - 11 cocotb tests, run on each reference profile, cover AW/W ordering,
    the full-word command rule, reserved offsets, the discovery
    registers, the queue apertures, writes held during a reset, status,
    IRQ and watchdog registers, and the fault record (overflow, same-clock
    ties, W1C, snapshot); 42 Verilator elaborations check the profiles,
    the boundary values and every parameter rule.
- **On hardware (Arty A7-100T, 2026-10-31).**
  - `fpga/arty_a7/` builds one CSR block per reference profile behind an
    AXI4-Lite decoder, reached over USB-JTAG through the fcapz
    JTAG-to-AXI bridge.
  - The register checks (discovery registers against the model, reserved
    offsets, the full-word command rule, `irq_en`, the `soft_reset`
    pulse, decoder errors) pass on the board and in a 50-loop soak, and
    run in simulation in the regression.
  - See [resources and Fmax by profile](performance.md).
- **Bare-metal API headers.**
  - The platform hooks refuse to compile without an explicit cache
    policy; a C/C++ link check guards the C linkage of the hooks.
- **Regression, CI and clean checkout.**
  - `scripts/run_tests.py` runs the regression; the full local run takes
    about 5 min, most of it the mover simulations.
  - GitHub Actions: Ubuntu runs everything, Windows runs `--no-rtl`.
  - The clean-checkout run is tested.

Resolved after the review of the first commit (docs/abi.md): buffer
reclamation needs RESET for unpublished entries; write visibility via
forced non-bufferable writes; TX SOF/EOF follow SOP/EOP, gather admission
at EOP, packet-constant metadata, segments bounded by the SQ size; input
queues do not wait for TLAST on STOP and resynchronise; watchdog ignores
discarded beats; frame CQ is 128 B with 64-bit plane byte counts; status
record invalidate in the polling recipe; only the CQ cause is armed;
address-window update and matching rules; per-format frame geometry with
FORMATS / FRAME_MAX_* discovery; strict STOP.

Still open before ABI 1.0:

- moderation timer and IRQ mask/pending race semantics in the model (only
  arming and publication order are modelled);
- fault-record and epoch-reuse rules in executable form;
- framing-error semantics (frame CQ layout is now fixed; behaviour can
  stay provisional until stage 4);
- sign-off of this list.

CI runs on GitHub Actions (above, section 14).

### Stage 1 status (2026-11-01)

In progress. Done:

- **Read mover** (`rtl/axidmaz_rd_mover.v`, with `rtl/axidmaz_fifo.v`).
  - Implements the movers.md read contract for aligned builds: window
    checks with overfetch, the deterministic burst split (4 KiB,
    `MAX_BURST`, narrow pieces at the ends), `JOIN` chains, per-port
    beats with `NBYTES`/`END`/`ERR`, and results in order on the last
    beat.
  - AR is issued only with buffer credits for the whole burst, so R is
    never back-pressured by a stalled sink.
  - One burst or narrow piece is planned per clock. With two bursts in
    flight and a buffer for both (the profile sizing), it sustains one
    beat per clock across bursts and commands at every bus width.
  - Built for Fmax: two setup stages (sums, then window checks and the
    head/words/tail split), a planner whose loop runs on small registered
    values, and a separate AR issue stage holding the credit checks.
    150 to 166 MHz out of context on the Artix-7 -1 across the profiles
    (requirement: 125 MHz for the 1G configuration).
  - Stage 2 adds optional DRE for byte offsets and partial `JOIN` beats.
    The packet core serializes each TX chain to share one partial beat.
    The mover uses one AXI ID.
  - The cocotb tests (the four profiles, address windows, a
    512-bit bus with 48-bit addresses, a starved buffer) check every AR,
    beat and result against the model's read mover, under random
    ARREADY, R gaps, latency, sink stalls and error responses (on whole
    bursts or on their last transfer). 27
    Verilator elaborations check the profile mappings, the boundary
    values and every parameter rule.
  - See [resources and Fmax by profile](performance.md).
- **Write mover** (`rtl/axidmaz_wr_mover.v`).
  - Implements the movers.md write contract for aligned builds: a
    command ends at `LEN`, at the end of an `END` beat or on its queue's
    flush (`STREAM` only); exact capacity, empty `END` beats, `TRUNC`
    with `DROP`, `IN_ERR`, window checks on `LEN` (the source is still
    consumed and nothing is written), and results in acceptance order
    after every B response, with `RESP` and `ERR_OFFSET` of the first
    failing burst.
  - Full-width bursts only, greedy within `MAX_BURST` and 4 KiB, exact
    `WSTRB`, `AWCACHE[0] = 0`. A burst closes at its limit, at the page
    boundary or at the command's end, and its AW issues only once all its
    W beats are buffered, so W never waits for the source.
  - One source input for every port: the mover drives the selected
    `PORT`/`QUEUE` and the integration muxes that port's beats in.
    `src_drop` on the last handshake tells the port to drop the rest of
    the segment after a `TRUNC` end; the port owns the drop, the
    resynchronisation and the drop report (movers.md section 11). A
    command that ends at `LEN` inside a beat takes that beat, since
    without DRE no command starts mid-beat (section 10). The `CHUNK`
    rule for a shared mover is the frontend's: it issues a `STREAM`
    command only once its source can finish it.
  - One source beat and one W beat per clock with no bubble between
    bursts or commands; with two bursts in flight and a W buffer of two
    bursts it sustains one beat per clock at every bus width.
    155 to 182 MHz out of context on the Artix-7 -1 across the profiles.
  - B responses are attributed to commands by a per-command burst count
    known at the command's end; a parity bit on each burst holds back the
    next command's responses until that count is in, a few clocks, never
    waiting for a port.
  - Stage 2 adds optional DRE for byte offsets and source beats shared
    by multiple commands. The mover uses one AXI ID. A cocotb port model
    exercises drops, resynchronisation, and drop reports. A paired RTL
    test exercises flush with a real input adapter.
  - The cocotb tests (the same variants as the read mover)
    check every AW, W strobe, written byte, result and drop report
    against the model's write mover, under random AWREADY, WREADY, B
    latency, source gaps, result stalls, burst errors, address windows,
    flush with resynchronisation and early drop reports. 27 Verilator
    elaborations check the parameter rules as for the read mover.
- **Packet input port** (`rtl/axidmaz_pkt_in.v`, one per `PKT_RX` queue).
  - The input side of the packet stream adapter (movers.md section 11):
    packs a contiguous-`TKEEP` AXI4-Stream (`TUSER` = input error) of any
    width up to `DW` into dense mover beats with `END` and `ERR`, folds a
    `TLAST` beat with no bytes onto the held word, turns an empty segment
    into one empty `END` beat and puts the RX offset zero bytes at the
    start of every segment.
  - Owns the drops: the `TRUNC` drop after `src_drop`, resynchronisation
    when flush finds the mover inside a segment, the drop report
    (`SEG_BYTES` without the offset, saturating; `ERR`; early with
    `FLUSHED`), and the accept-or-hold input for dropped beats (`RUNNING`
    or `DRAIN`). Resynchronisation is cleared only by its `END` or by
    reset.
  - One stream beat per clock; a segment's last word waits one clock
    when it follows a held word. 201 to 208 MHz out of context.
  - Not built in this block: the whole-packet admission drops of the
    model's `rxin.py` (no buffer, queue idle), since built in the RX
    input port (`rtl/axidmaz_rx_port.v`, below), and the frame port.
  - 8 cocotb tests per variant (the four profiles, a 16-bit stream with
    RX offset, equal widths, 8 to 512 bits with RX offset, 512 to 512
    bits) compare every beat with a Python packer and every drop report
    with its segment, under random gaps, stalls, `TRUNC` drops, flushes
    and held drops, and check that a beat is offered without `READY` and
    held until taken, that two waiting drop reports hold the port, that
    `SEG_BYTES` saturates at the top and only there (the count set near
    it inside the RTL), that `RESYNC` is low out of reset and after the
    last `END` and up while a flush holds a dropped tail; 12
    Verilator elaborations check the parameter rules.
  - 4 more cocotb tests per profile (and a starved write mover with a
    16-bit stream) run the port on the real write mover, selected by its
    `PORT`/`QUEUE` beside the bench's other ports, and check the AW and
    W sequences, memory, results and drop reports against the model's
    write mover (`tests/rtl/axidmaz_tb_pkt_wr.v`). One raises the
    queue's flush at a random point of each command (before it starts,
    while it waits or takes beats, inside a `TRUNC` drop, after it is
    done); the bench counts the beats the mover took and gives the model
    those, the flush, then the rest. Both benches check an early drop
    report exactly against the words of its segment that had left the
    packer, taken or dropped, when it was cut; for that they read the
    port's output-register take and report push (`o_take`, `rep_push`,
    `rep_early`) inside the RTL, so renaming those breaks the tests.
- **Packet output port** (`rtl/axidmaz_pkt_out.v`, one per `PKT_TX` queue).
  - The output side of the packet stream adapter (movers.md section 11):
    each dense read mover beat leaves as stream beats from lane 0 with
    contiguous `TKEEP`; `TLAST` on the last stream beat of an `END` beat
    (`TAG` is not looked at, gathered segments arrive joined); `TUSER` =
    the beat's `ERR`.
  - One stream beat per clock, and no gap between mover beats: a skid
    slot keeps `snk_ready` registered. 256 to 316 MHz out of context.
  - `discard` (global reset, movers.md section 9 step 1) takes and drops
    every mover beat, the one being sent included, whatever the sink
    does, and offers nothing.
  - Not built in this block: TX store-and-forward (`CAPS0.TX_SAF`,
    section 9), since built in the TX packet buffer
    (`rtl/axidmaz_tx_buf.v`, below), ahead of this port. Without it the
    data of a failed read still goes out, marked on `TUSER`.
  - 5 cocotb tests on 7 variants (the four profiles, equal widths, 512
    to 8 bits, 512 to 512 bits) compare every stream beat with a Python
    unpacker under source gaps and sink stalls, check both handshakes
    hold and `TVALID` comes without `TREADY`, the rate at full speed,
    discard with the sink stalled, and the global reset order with beats
    buffered; 11 Verilator elaborations check the parameter rules.
- **Queue register block** (`rtl/axidmaz_queue_csr.v`, one per queue),
  the first piece of the queue frontend.
  - The registers of a queue block (abi.md section 7) behind a plain
    register port, one access per clock; the CSR decoder will drive it.
  - With the serial 32-bit descriptor master, the management block uses
    one byte-writable LUTRAM for both queues' address readback. It clears
    the RAM after hard reset before accepting AXI-Lite transfers. Each
    queue keeps its live base registers and CONFIGURE checks. One shared
    doorbell checker samples the addressed queue's pointers and limits at
    the write. The selected queue commits the doorbell or records its
    fault on the following clock.
  - The queue state machine of abi.md section 12: commands, the
    `CONFIGURE` check of the model's `config_valid`, `STOPPING` to
    `QUIESCENT` on memory quiescence (and stream quiescence for an output
    queue), the first fault from the frontend setting `FAULT_CLASS`.
  - Shadow registers writable only in `DISABLED`, with byte strobes; they
    are the configuration `CONFIGURE` latches, since nothing can change
    them in any other state.
  - Doorbells as counters: an illegal advance is ignored and faults the
    queue with `SEQ_ILLEGAL` (in `FAULT` it only reaches the fault record).
    Every sequence restarts at 0 when the queue enters `DISABLED`.
  - Interrupt causes and arming (abi.md section 11). `MOD_*` are stored
    but not acted on yet: the `CQ` notification is raised at once, which
    moderation is allowed to delay but never needs to.
  - Built for Fmax: a doorbell is checked over two clocks and the
    `CONFIGURE` check is registered, which the register port's rule of
    at most one write every other clock (an AXI4-Lite write takes two)
    makes exact; the ring range check uses masks, no adders. 147 to 159
    MHz out of context.
  - Not built yet: the moderation timers. The queue counters are their
    own block (below), not yet read through this one.
  - 3 cocotb tests on 7 variants (a queue of each type on the build that
    has it, and an RX queue with RX offset on a 32-bit bus) compare every output and a register read at a random offset
    every clock with a reference built on the model's `QueueFsm`,
    `config_valid` and doorbell rules, through random commands, legal and
    illegal doorbells, arming, strobes, frontend progress, faults and
    global resets; 28 Verilator elaborations check each queue type on
    each profile, the boundary values and every parameter rule.
- **Descriptor check** (`rtl/axidmaz_desc_check.v`).
  - The validation of abi.md section 9 in rule order, as the model's
    `desc.validate_pkt_sq`: rules 1 to 4 from the entry alone in the
    first clock, the gather rules against the open packet in the second;
    one entry per clock, no backpressure.
  - `DRE` tracks the mover configuration. The packet core accepts
    byte-aligned buffer addresses and unaligned gather lengths when it
    advertises `CAPS0.DRE`.
  - A packet cut by STOP is forgotten once the queue leaves `RUNNING`,
    `STOPPING` and `FAULT`: a later continuation is `DESC_MALFORMED`, so
    no partial packet reaches the stream (abi.md section 9, BUG-055).
  - 184 to 195 MHz out of context.
  - 1 cocotb test on 7 variants (TX and RX on three profiles, and TX
    with a byte shifter) compares 6,000 entries per variant with
    `validate_pkt_sq`: legal packets with one field broken at a time,
    addresses and lengths at every limit, long packets of one-word
    segments for the segment limit, small rings and packet limits; 21
    Verilator elaborations check the parameter rules.
  - On the serial 32-bit descriptor master with 32-bit payload addresses,
    `axidmaz_sq_serial.v` assembles the accepted AXI beats and sends both
    queues' entries through one checker. It retains the read-command owner
    through validation and keeps TX gather state across RX work and RX reset.
    Other configurations instantiate the checker in each SQ fetcher.
- **SQ fetch** (`rtl/axidmaz_sq_fetch.v`, one per packet queue).
  - Reads published entries through the read mover's `CONTROL` port
    (movers.md section 12 queue `TAG`), at most `2^FETCH_LOG2` entries
    per command and never across the ring end, only while `RUNNING`.
  - A command is issued only when the entry buffer has room for all of
    it, counting entries already requested. A `CONTROL` beat takes one
    clock, or two clocks when a 512-bit beat holds two entries.
  - `SQ_CONSUMER` advances as each entry leaves validation into the
    buffer, after its bytes arrived, so software never rewrites a slot
    still being read.
  - The shared checker writes `axidmaz_sq_store.v`. One BRAM holds the
    validated addresses and cookies, with the remaining fields in LUTRAM.
    Each queue has its own partition, head register and credits. The
    refill port alternates between queues when both need it. A returning
    entry can go straight to the scheduler or stay in its own head until
    consumed. RX DRAIN treats a buffered entry awaiting refill as present.
    In this build, one outstanding bit per queue covers the descriptor
    read from command acceptance through the result. The serial mover
    returns a result after all descriptor beats, including on AXI errors.
  - A rejected entry is buffered with its class and is the last: the
    fetch halts and reports the fault with the entry's sequence; older
    buffered entries stay, they are owed completions. A failed fetch
    (`RESP` or `WINDOW`) is a fault without an SQ entry (`AXI_RD_SQ` or
    `BOUNDS`): nothing from its first `ERR` entry on is buffered and the
    buffer is discarded, as for `cancel`, a fault elsewhere whose
    boundary is older than the buffer. After a rejection a failed fetch
    discards nothing: the first fault decided, the buffered entries are
    owed. Every failed fetch is reported, first or later, for the fault
    record, and `busy` holds until the queue has seen the fault.
  - A TX queue also buffers the segment count of each complete unit (up
    to `EOP` or a rejected entry), which the scheduler needs to reserve
    CQ slots before it reads a packet; the buffer holds `MAX_GATHER`
    entries. The scheduler takes a unit no later than its first entry, so
    room counted in entries also bounds the units.
  - `tail_open` is `busy` without the buffered entries. Outside
    `RUNNING` no fetch is issued, so a low `tail_open` seals the buffer:
    `SQ_CONSUMER` is final and no entry, unit or fault follows. The
    scheduler retires the entries of a packet cut by STOP (no unit) as
    `ABORTED` only then, up to `SQ_CONSUMER - 1`; an empty entry output
    cannot tell, the FIFO shows an entry two clocks after it is pushed.
  - Up to 256 bits, the assembler sustains full bus rate. The original
    variants measured 161 to 171 MHz out of context. On a 512-bit bus
    the assembler validates one entry per clock from each one- or two-entry
    beat. A fetch can batch from an odd or even slot.
  - 5 cocotb tests on 8 variants (TX and RX on three profiles, TX on a
    128-bit bus, and a two-entry buffer) play software, the read mover
    and the scheduler: every command field and slot, no slot read after
    software could rewrite it, every entry and class against
    `validate_pkt_sq`, unit counts, the fetch consumer across the 32-bit
    sequence wrap, faults with and without an SQ entry (per-beat `ERR`,
    failed results back to back, a failure after a rejection, on the
    rejection's clock on 256-bit buses), the queue's one-clock fault
    latency against `busy`, STOP and ENABLE, cancel and RESET, every
    published entry fetched, and the full rate; 18 Verilator
    elaborations check the parameter rules.
- **CQ publisher** (`rtl/axidmaz_cq_pub.v`, one per packet queue).
  - Takes completions in SQ order from the scheduler, only when the CQ
    slot is free (accepted entries minus `CQ_CONSUMER` within the ring);
    the scheduler keeps the TX slot reservations against `cq_accepted`.
  - Writes contiguous entries through the write mover's `CONTROL` port,
    at most `2^BATCH_LOG2` per command and never across the ring end,
    several outstanding; then the 64-byte status record, whose
    `CQ_PRODUCER` is the latest end of a publication group whose CQ
    writes all returned `OKAY`. The scheduler marks each group's last
    completion (a TX packet's `EOF` entry, the end of a rejected or
    aborted packet, every RX entry), so one status update publishes a
    packet whole even when its entries take several CQ writes (abi.md
    section 9). One status write is outstanding at a time, so the record
    never moves back; the `CQ_PRODUCER` register follows the record when
    its write returns `OKAY`.
  - The serial descriptor master shares one CQ/status word formatter
    between queues. The active write command selects the owner, and the
    mover supplies the beat position. Each publisher keeps its own
    command, group boundaries and write-acknowledgment state.
  - Fault boundary: the scheduler gives the first sequence no longer
    owed, since only it knows what has completed: the entry after the
    faulting one, or, without an SQ entry, the end of the completed
    entries contiguous with the published ones, a completion still
    waiting for `cpl_ready` included. Later completions are dropped.
    A failed CQ or status write is a fault (`AXI_WR_CQ`,
    `AXI_WR_STATUS`), every one reported, and ends publication as
    `cancel` does: nothing more issued, not even on that clock,
    completions dropped, commands already taken still get their bytes
    and results.
  - `busy` covers commands and results outstanding, a fault not yet
    seen, completions buffered (one accepted last clock included) and
    entries owed but unpublished.
  - Publication lags by the writes ahead of each status write (up to
    `2^OUT_LOG2`); CQ entries take 88 to 89 % of the bus on the
    default builds, 96 % with 64-entry batches. 152 to 162 MHz out of context.
  - 4 cocotb tests on 7 variants (four profiles, two-entry buffers with
    one entry per write, a 64-entry batch on a 256-bit bus, every limit
    at its top on a 32-bit bus) play the scheduler, software and the
    write mover: every command field, slot and address, every CQ entry
    and status record byte, no slot rewritten before it is consumed, the
    producer against the record, status records only at group ends
    (groups of up to 64 entries across CQ writes and the ring end), faults
    with and without an SQ entry (with a completion accepted on the
    fault's clock, or held under backpressure), failed writes of both
    kinds (alone, so `busy` rests on the fault), cancel with a command on
    offer, RESET, the 32-bit wrap, `busy` against owed work, buffered
    completions and faults, and the bus rate; 17 Verilator elaborations
    check the parameter rules.
- **Queue counters** (`rtl/axidmaz_counters.v`, one per queue with
  `CAPS0.COUNTERS`).
  - The ten counters of abi.md section 7, `COUNTER_BITS` wide (32 to 64,
    wrapping), a snapshot copy that `CNT_SNAPSHOT` latches all at once,
    and the read side of queue offsets `0x100` to `0x14F` (LO, HI, bits
    above `COUNTER_BITS` read 0). One increment input per counter, a
    byte amount for `BYTES`; which core events drive them is the packet
    core top's choice.
  - A snapshot takes the values before that clock's increments, so each
    event lands in exactly one of two consecutive snapshots.
  - `clear` zeroes both copies. The packet core top drives it on an
    accepted queue `RESET` and on global reset (abi.md section 7,
    ABI 0.3); the queue CSR's `q_reset` is registered, so the core top
    also keeps a counter read in that clock from returning old values.
  - With `COUNTER_BITS = 0` nothing is built and every read is 0.
  - 267 MHz at 64 bits, 357 MHz at 32 bits out of context, flip-flops only.
  - 1 cocotb test on 4 variants (no counters, 32, 48 with 14-bit byte
    amounts, 64) against the model's `CounterSnapshot`: random
    increments and amounts, snapshots, clears, a read at a random offset
    every clock and the whole map after each snapshot, counters set just
    below the wrap; 15 Verilator elaborations check the parameter rules.
- **Command arbiter** (`rtl/axidmaz_cmd_arb.v`, one in front of each
  shared mover).
  - Lets N frontends (1 to 32) share one mover's command and result
    ports. In a merged build: the SQ fetchers and TX payload reads on
    the read mover, the CQ publishers and RX payload writes (in `CHUNK`
    pieces, movers.md section 10) on the write mover. The merged master
    needs nothing more: the read mover owns AR/R and the write mover
    AW/W/B. A split build gives queue traffic its own master and movers.
  - Per command: the high class (`PRIO`, queue traffic, which is bounded
    by the payload work it serves) wins; round robin inside each class
    with one mask per class, so a waiting requester is granted within
    its class size minus one commands of its class.
  - A chain of a `CHAIN` requester stays together: after its command
    with `JOIN`, only it is granted, whatever its class, until its
    command without `JOIN`. With DRE, a `JOIN` command's result waits
    for the beat it shares with the next command, and every later result
    waits behind it (movers.md section 7); commands of other requesters
    taken in between could fill the mover's credits and leave the chain
    no room to finish. A frontend issues a chain whole (movers.md
    section 4), so the others wait one chain at most, and a chain counts
    as one grant in the bound above. `BuildParams` sets `CHAIN` for the
    payload requester of a DRE read mover only: without DRE a `JOIN`
    command never waits for the next one, queue traffic never chains,
    and with `CHAIN` 0 the lock is not built.
  - A two-entry skid register keeps the frontends' `cmd_ready` off the
    mover's: one command per clock while the mover takes them.
  - Results return in command order (movers.md section 7): a queue of
    requesters, one entry per command the mover can hold (`CMD_LOG2` is
    the mover's), sends each result to its requester and passes that
    requester's `READY` through. Commands and results pass unchanged.
    With `ADDR_BITS`, it keeps each command's address beside the
    requester queue and returns the first failing byte's address
    (`ADDR + ERR_OFFSET`) with the result, for `FAULT_ADDR`.
  - 3 cocotb tests on 13 variants (the profiles, one requester, one
    class, all high, several per class with two commands outstanding,
    17 requesters with 128, 32 in alternating classes, 32 in one class;
    `CHAIN` on none, one, several or all requesters) against a mover model with credits and 0 to 8 clock results, a
    `JOIN` command's result held until its requester's next command:
    order, data, skid occupancy, class priority, the round-robin order
    and bound, chains kept together over the high class, result routing,
    `idle`, resets with `JOIN` commands offered, one command per clock at
    saturation; 22 Verilator elaborations check the parameter rules, and
    a model test pins the `CHAIN` masks `BuildParams` gives each profile.
  - 138 MHz with 9 requesters and the chain lock (performance), 172 MHz
    with 5 (video), 252 MHz with 3 and no lock, out of context.
- **TX packet buffer** (`rtl/axidmaz_tx_buf.v`, one per PKT_TX queue,
  section 9).
  - The TX scheduler reserves a packet's beats (dense mover beats) and
    its metadata before issuing its reads, so the read mover's output is
    always taken; a beat's room returns the clock after it leaves. Up to
    2^`PKT_LOG2` packets held, at most 32. `rsv_undo` withdraws the
    youngest reservation while none of its reads were issued (FAULT
    before the first command).
  - Packets leave in reservation order with their metadata. With
    `SAF` (`CAPS0.TX_SAF`) a packet starts once its `END` beat is stored,
    and one with an `ERR` beat is dropped once every earlier packet has
    left the stream; without it beats go out as they arrive, `ERR` on
    them.
  - A packet starts when its first beat is offered; an offered beat
    stays offered until taken. `flush` (held by the core on a queue
    FAULT) starts no packet and drops each packet not yet offered, in
    order, once it is stored and every earlier packet has left the
    stream; an offered packet finishes. A reservation commits the
    scheduler to issuing the packet's reads, so a flushed packet's
    beats always arrive.
  - `done` reports each packet once, in order: its TLAST handshake on
    the stream, or its drop (`done_drop`: SAF error or flush). A packet
    starts only after the previous packet's TLAST (`out_last`), one idle
    clock between packets.
  - Global reset: `discard` offers nothing, reports nothing and takes
    no reservation; started reads still land in reserved room; the
    core reset empties the buffer.
  - 4 cocotb tests on 8 variants (the profiles, 8 beats with 4 packets
    with and without SAF, 2 beats, a 512-bit bus) against a reservation,
    mover and stream-adapter model: data, sideband and metadata beat
    for beat, an offered beat held until taken, the SAF start and drop
    order, `done` order, `rsv_ready` against room and packets held, no
    start before the previous TLAST, `idle`; flush mid-traffic, also on
    an offered first beat not yet taken, with an unissued reservation
    withdrawn, and ending in the middle of a drop, then traffic again;
    discard with reservations
    offered, then reset; the stream never kept waiting, with no read
    latency and with a latency of an eighth of the buffer at the SAF
    sizing rule; 16 Verilator elaborations check the parameter rules;
    28 mutations all fail the bench.
  - 204 to 226 MHz out of context; 1 to 7.5 block RAM tiles.
- **TX scheduler** (`rtl/axidmaz_tx_sched.v`, one per PKT_TX queue,
  between the SQ fetch, the TX buffer, the read mover and the CQ
  publisher).
  - Takes sq_fetch's units (a packet, or a unit ended by a rejected
    entry) into a packet ring (2^`PKT_LOG2`, the TAG CTX) and a segment
    ring (2^`SEG_LOG2`). In STOPPING, once `tail_open` seals the fetch
    buffer, the entries of a packet cut by STOP are an ORPHAN packet.
  - Admission reserves each packet's CQ slots in order (`cq_accepted` +
    reserved + n - `cq_consumer` within the ring); REJECT and ORPHAN
    packets, and every packet after a fault, need none.
  - Issue: one TX buffer reservation (beats and metadata), then one MOVE
    per segment, JOIN on all but the EOP one, issued whole once its first
    command is taken. A fault before that withdraws the command and
    undoes the reservation (at most one is unissued). STOPPING drains:
    complete fetched packets are still sent (section 19, decision 4).
    Gather commands tag the segment slot. The scheduler reconstructs the
    returned result's full SQ sequence from that slot and the take pointer.
    A result can refer to any of the retained segment slots, including
    across sequence wrap.
  - Retire in order, ABORTED decided once: REJECT and ORPHAN packets,
    and a packet not sent while the queue is faulted. Completions go to
    cq_pub one per clock, `cpl_last` at each packet's last entry and at
    the last owed entry after a fault.
  - The first fault decides the boundary (`flt_end`): with an entry (a
    rejection, a halting read result) the entry after it, without (a
    failed fetch, `x_fault`, the queue's own FAULT) the end of the
    retired packets. It is reported to the queue once; except after a
    rejection, sq_fetch's buffer is discarded. BOUNDS results always
    halt, AXI_RD_PAYLOAD unless `cfg_nonhalt`.
  - Global reset (`cancel`): nothing more taken, reserved or published;
    started chains finish and every result is taken.
  - 1 cocotb test on 6 variants (the profiles, a 4-entry segment ring
    with 2 packets, a single-entry build on a 256-bit bus) against
    `txcpl.TxCompleter` fed in the scheduler's retire order: queue
    lifetimes with gathers, STOP/ENABLE (also cutting packets, the rest
    then rejected or rewritten), read errors, rejections, failed
    fetches, `x_fault`, the queue's own FAULT, global resets, some
    lifetimes with the sequences and CQ counters just below their wrap;
    every
    command, reservation, fault boundary, CQ entry and `cpl_last`
    checked, the CQ never overcommitted (also against the bench's own
    count), every started chain finished.
    16 mutations caught; 4 more are equivalent under the block's own
    invariants.
  - 134 to 140 MHz out of context; 1.5 to 2 block RAM tiles.
- **TX queue block** (`rtl/axidmaz_txq.v`, one per PKT_TX queue): the
  queue CSR, SQ fetch, TX scheduler, TX buffer, packet output adapter
  and CQ publisher wired together, with four requester ports (SQ fetch
  and payload on the read arbiter, CQ/status on the write arbiter, and
  the CONTROL source) and the stream output.
  - One first fault for every part: a doorbell fault (`bell_fault`,
    `SEQ_ILLEGAL`) reaches the scheduler with CQ/status write faults as
    a fault without an entry, so a payload fault on the same clock
    cannot set a different boundary. The TX buffer is flushed from the
    clock the scheduler faults (`FAULT` or `s_fault`).
  - GEN counts queue resets and goes on every command of the queue
    (movers.md section 2); a queue reset is accepted only when
    memory-quiescent, so no result outlives it and nothing checks GEN.
  - A command offered to an arbiter counts as issued: the arbiter's
    skid registers may already hold it, so cancel (global reset) never
    withdraws an offered command, and `g_quiet` waits for the offered
    ones to be taken.
  - Global reset: `g_cancel` cancels unissued work and discards the
    stream output; `g_quiet` reports the queue has nothing offered, no
    chain open, and the SQ fetch buffer and CQ publisher drained (their
    FIFOs restart on `q_reset` only by being empty); the core then
    pulses `g_done`, which resets the
    datapath and forces the queue to `DISABLED` (`q_reset` one clock
    later).
  - Fault record outputs (`rec_*`, one clock late): every fault of the
    queue, first or later (a rejection with its entry, a halting payload
    result with its entry, failed SQ fetch, CQ or status writes with
    RESP, a doorbell fault), with the count seen that clock, for the
    core's `FAULT_INFO`/`FAULT_SEQ`, and `rec_addr` for `FAULT_ADDR`
    (a failed command's first failing burst from the arbiter's address
    sideband, a rejected entry's SQ slot, 0 for a doorbell fault or the
    watchdog).
  - Watchdog (`rtl/axidmaz_watchdog.v`): microsecond ticks counted
    while `RUNNING` or `STOPPING` with work in hand (entries posted or
    presented, commands or results owed, a packet in the buffer or on
    `m_axis`); a completion, a TLAST sent or any result of the queue's
    commands restarts it; held clear under `g_cancel`. It faults the
    queue like a failed CQ write. A packet that takes longer than
    `WATCHDOG_US` to stream out faults: the limit must cover one
    maximum packet at the slowest sink.
  - Counters (`rtl/axidmaz_counters.v`, `CAPS0.COUNTERS`): completions
    by status, their bytes, entries fetched, faults, notifications; they
    clear on `q_reset`.
  - 1 cocotb test on 3 variants (minimal, ethernet, performance) with
    the real read and write movers and arbiters, a random-latency AXI
    memory and a random-ready sink: 20 queue lifetimes per run, each
    with one event (none, STOP/ENABLE cutting packets, payload read
    error, rejected entry, failed SQ fetch, failed CQ and status writes,
    an illegal doorbell, a global reset), checking every packet on the
    stream, every CQ entry and status record, the fault class and
    boundary, and the fault records. Seeds 1 to 4 pass on all three.
- **RX queue block** (`rtl/axidmaz_rxq.v`, one per PKT_RX queue): the
  queue CSR, SQ fetch (one entry per packet), RX input port
  (`rtl/axidmaz_rx_port.v`: admission, budget cut, packer, beat and
  packet FIFOs) and RX scheduler (`rtl/axidmaz_rx_sched.v`: entry ring,
  `CHUNK` pieces, retirement) and CQ publisher, with the SQ fetch on the
  read arbiter and the payload (`STREAM`) and CQ/status (`CONTROL`)
  sources on the write arbiter. It follows the RX payload path above
  and the TX block's rules (first fault, GEN, offered = issued, global
  reset, fault record with `FAULT_ADDR`, watchdog, counters). The
  scheduler tracks the number of outstanding payload pieces per entry
  with one count updated on command and result handshakes. The
  watchdog's work is an admitted packet not yet published, a piece
  offered or outstanding, the input inside a packet (placed, dropped or
  resynchronising), a fetch in flight or a CQ command owed; buffers
  posted or fetched without a packet are not work, so an idle queue
  never faults. Progress is a completion, a TLAST taken on `s_axis` or
  a result; other discarded beats are not, so an endless packet faults
  even under `DRAIN`. Reference:
  `model/axidmazero_model/rxcpl.py`.
  - STOP: the packet on the input is cut (`ABORTED`, `TRUNCATED`, its
    bytes written); fetched entries without a packet complete
    `ABORTED` with no bytes (this stays until STOP drains fetched
    entries).
  - 4 cocotb tests on 6 variants (minimal, ethernet with RX offset,
    performance, minimal and ethernet with `CHUNK` = 2 beats and a
    16-beat FIFO, minimal with `CHUNK` = 1 beat) with the real movers and arbiters: 22 lifetimes per
    run (none, DRAIN, STOP/ENABLE, payload write error, rejected entry,
    failed SQ fetch, CQ and status writes, illegal doorbell, global
    reset, starvation with DRAIN). Each entry is matched to its packet
    by an id in its first bytes: SQ order, no packet lost where the ABI
    forbids it, `ACTUAL_BYTES`, `PACKET_BYTES`, contents, offset zeros
    and untouched bytes after them, `BAD_FRAME`, `TRUNCATED`,
    `ABORTED`, fault class and boundary, fault records, `DROP_NORES`
    against the dropped packets; the run must see placed, truncated,
    bad, empty, retired and error entries and a drop. Directed: a
    rejection behind two placed packets, then the first packet's write
    fails with its later pieces held back (the write mover's commands
    and results held, as on a shared mover): the second entry must
    still be written, also when the first packet is exactly four pieces
    and its last piece took its `END` before the `END` was known (hangs
    without the Astra 66 fix); STOP at every clock across a packet of
    `CHUNK` + 1 bytes: QUIESCENT with the port empty (both fail without
    the Astra 64 fixes); the first piece of a packet longer than the
    FIFO fails while the packet streams in, early or late: FAULT,
    the entry published, port empty.
- **Core** (`rtl/axidmaz_core.v`, stage 1: queue 0 PKT_TX, queue 1
  PKT_RX, `BuildParams.core_parameters`, `STAGE1`): the management CSR
  block, both queue blocks and one merged AXI4 master. The read arbiter
  takes the two SQ fetches (high class) and the TX payload reads, and
  routes the read mover's beats by `QUEUE` and `PORT`; the write arbiter
  takes the two CQ publishers (high class) and the RX pieces, and picks
  the write mover's source the same way. Both arbiters keep each
  command's address for `FAULT_ADDR`. Global reset: `GLOBAL_CTRL.RESET`
  sets `RESET_BUSY`, `g_cancel` and `stream_rst` (the stream peers'
  reset); once both queues report `g_quiet` and the arbiters and movers
  are idle, `g_done` pulses (movers and arbiters restart, the queues go
  `DISABLED`), `g_cancel` stays one more clock through `q_reset`, then
  `RESET_BUSY` clears; a RESET written while `RESET_BUSY` is set is
  part of it (no second reset). The SQ fetchers stop issuing on
  `g_cancel`'s first clock, so one clock of `g_quiet` with idle movers
  is final. Queue writes wait while `RESET_BUSY`. A `CLK_HZ`
  accumulator gives the watchdogs one tick per microsecond (`CLK_HZ` at
  least 1 MHz). `irq` is `IRQ_EN` and any queue's
  enabled cause (one vector, no moderation).
  - 5 cocotb tests on 2 variants (stage 1 at 10 MHz, minimal at 3.3 MHz,
    a fractional tick) against an AXI
    memory with error regions, a random-ready sink and a source, all
    through the AXI4-Lite slave: TX and RX traffic at once (every packet
    and buffer, CQ entries, status records, counters, `GLOBAL_STATUS`);
    interrupts (an armed CQ notification, a FAULT cause, `IRQ_EN`, W1C);
    a global reset mid-traffic four times, after a doorbell at the
    master's tightest spacing, and with RESET rewritten at every clock
    of a reset (exactly one reset when written while busy); no queue
    write under `g_cancel`; both queues `DISABLED` with indices,
    counters and `RESYNC` cleared, `stream_rst`, no fault recorded, a
    clean lifetime after; the watchdog (idle queues with a full RX ring never fault, a
    stalled sink and a packet without TLAST fault with `WATCHDOG` and
    `FAULT_ADDR` 0 within a quarter over the limit, also under `DRAIN`
    without buffers; `SQ_FETCHES` equals `SQ_CONSUMER` with buffers
    fetched but not taken; the full-ring and `DRAIN` cases fail without
    the Astra 67 fixes); the fault record (a rejected RX
    entry with its SQ slot, a TX read error while it is held sets
    `OVERFLOW`, W1C, a recorded read error with its failing burst).
- **Bare-metal driver** (`sw/baremetal/src/axidmazero.c`, API in
  `axidmazero.h`): probe (ID, ABI major, CAPS0, queue and ring limits),
  queue init/configure/enable/stop/reset with bounded waits, submit,
  doorbell (SQ clean, release barrier), poll (status-record invalidate,
  acquire barrier, CQ invalidate), CQ release, IRQ arm/mask/acknowledge,
  global IRQ enable and pending, global reset. Everything platform
  specific goes through `axidmazero_platform.h`; it is the same code in
  the co-simulation and on the board.
- **C driver co-simulation** (`tests/cosim`, `python scripts/run_cosim.py`,
  also a regression step): the driver, built as strict C99, against
  `axidmaz_core` Verilated with the stage-1 build at 40-bit addresses
  (DMA memory above 4 GiB). Verilator's makefile is bypassed (the C++
  compiler builds the model directly), so it runs on Windows and Linux
  alike. MMIO is an AXI4-Lite master; the delay hook advances the
  clock; DMA memory sits behind an AXI4 slave with random ready, data
  and response delays, written at the write response; the CPU and
  device views are separate (clean and invalidate copy 64-byte lines),
  so missing cache maintenance shows as stale data; protocol checks on
  the master (burst sizes, 4 KiB, non-bufferable writes, WLAST). 8
  tests: probe and configuration refusals; 400 TX packets of every
  length class across 4 KiB boundaries and ring wraps, CQ after the
  packet left the stream, counters; 302 RX packets with offset 2,
  truncation, BAD_FRAME, empty packets, data and guard bytes; DRAIN
  starvation (`DROP_NORES`) and recovery; interrupts (armed CQ, one per
  arm, arming behind the producer); per-queue fault recovery (a
  zero-length descriptor, `DESC_MALFORMED`, RESET, reconfigure, fault
  record); RX stopped, reset and reconfigured twice under traffic while
  600 TX packets complete; a global reset with both queues busy. It
  found BUG-094: `CQ_CONSUMER` checked against the producer confirmed
  by the status write's result, which trails the record in memory
  (the check is now against the latest status write issued; abi.md
  sections 5 and 11 clarified).
- **emacZero loopback co-simulation** (the same harness built with
  `COSIM_EMAC`, `tests/cosim/cosim_emac_top.v`; `run_cosim.py` builds
  and runs both variants): the core's streams go through emacZero's
  `eth_mac_sys` (the `emacZero` submodule) in MII mode with the MII TX
  pins looped back to RX at 25 MHz; the MAC's `terror` is the core's
  `s_axis_tuser`, TKEEP is 1. 150 frames of 14..1514 bytes leave
  queue 0 and come back on queue 1 padded to 60 bytes with the FCS
  stripped, compared byte for byte; MII `rx_er` is forced in every
  ninth frame and, with the MAC in passthrough, arrives as `BAD_FRAME`;
  the MAC's frame and error counters agree. The interrupt test runs on
  this top too. Not covered here: a global reset with a frame inside
  the MAC (the Arty wrapper has to flush the MAC's TX store-and-forward
  on `stream_rst`).

## 16. Lite personality

[Lite datapath block diagram](diagrams/lite.svg)

**Status (2026-11-14): runs on hardware.** The bare-metal driver
passes the Arty A7-100T board test on both tiers; Zephyr runs on the
Arty's VexRiscv and on the ZCU106's Cortex-R5, and Linux (arm64) on the
ZCU106 over 1000BASE-X, each with emacZero and with fault recovery
tested ([lite_os_drivers.md](lite_os_drivers.md) section 4). The
normative reference for both stream widths is [abi_lite.md](abi_lite.md).

### Why a second core

The resource work of 2026-11-07/08 brought the full core's minimal build
to about 4,400 LUT without changing its ABI, still about 2.7 times the
AMD AXI DMA that emacZero uses today (section 2). Most of the remaining
logic is ABI that the full personality promises in every build: separate
completion queues, per-entry error results, the status record, 64-bit
addresses in the descriptors (gather and the watchdog are already
optional, `CAPS0`). Making those build options would have
turned one ABI into many partial ones. The small build is a separate top
instead, `rtl/axidmaz_lite_core.v`, with its own register aperture,
descriptor format and version (`CAPS0.LITE`, `LITE_INFO`). The full
personality, its profiles and ABI 0.5 are unchanged. The full driver
refuses a lite core and the lite driver refuses a full one.

Decisions (2026-11-08):

- **Two tiers, one top.** The ring tier keeps one ring of 16-byte
  descriptors per channel. Each descriptor is one packet in one
  contiguous buffer; the hardware reads 8 bytes and writes a 4-byte
  `RESULT` in place, and the `PROD` and `DONE` indexes are the only
  ownership. The direct tier is the equivalent of AMD's simple mode:
  writing `ADDR` and then `LEN` submits one transfer, and the result is
  read from registers. The tier is chosen at elaboration
  (`DESCRIPTOR_RING`).
- **RX is cut-through, as in the AMD core.** The core buffers RX at
  burst level. A stream error (`terror` on `TUSER`) is flagged in the
  packet's result rather than dropped. A packet longer than its buffer
  is truncated and flagged. The alternative, whole-packet RX buffering,
  costs a packet buffer per channel.
- **Simplified faults.** A fault halts the channel and records the
  first error in `ERROR_INFO`/`ERROR_SEQ`; there are no per-entry error
  results. Software resets the channel and reclaims the entries.
- **Kept:** TX whole-packet buffering (the full core's TX read-error
  containment, section 9), independent per-channel reset, and
  completion interrupt coalescing (by count and by first-completion
  age).

### What it keeps and what it drops

| | Full personality (abi.md) | Lite personality (abi_lite.md) |
|---|---|---|
| Channels | build parameter, TX and RX queues | one TX, one RX |
| Software interface | SQ + separate CQ | ring of 16-byte descriptors, or registers (direct tier) |
| Addresses / memory data | up to 64-bit / wide | 32-bit / 32-bit |
| Streams | wide, TKEEP, metadata | 8-bit or 32-bit, with packed TKEEP at 32 bits |
| Gather, RX offset, spill, metadata | per profile | no |
| Status record, counter bank, watchdog, address windows, AXI attributes | per profile | no |
| Fault reporting | per-entry error results, queue halts | first error in registers, channel halts |
| TX packet buffer | yes | yes (1 or 2 slots of `MAX_LEN`) |
| RX | packet layer, section 9 | cut-through, `BAD`/`TRUNCATED`/`ABORTED` per packet, optional drop of packets that find no buffer (`RX_DROP`) |
| Stream reset | `stream_rst` | none |

### Resources against the AMD AXI DMA

All builds are out of context on xc7a100t-1 with Vivado 2025.2, the
resources with an 8.0 ns constraint; see the [performance guide](performance.md) for
exact conditions. The AMD row is
the IP as the emacz_zephyr ZCU106 design builds it: scatter-gather, no
status/control stream, 16-bit length, 32-bit addresses and data, 8-bit
streams, no DRE, bursts of 16, one clock (built 2026-11-09). Logic LUT
and LUTRAM are separate columns.

| Build | LUT | LUTRAM | FF | BRAM tiles | Fmax |
|---|---|---|---|---|---|
| Lite, ring tier (256-entry rings, 2 TX slots) | 1,261 | 46 | 1,050 | 1 | 181 MHz |
| Lite, ring tier, 4 AXI bursts in flight | 1,500 | 52 | 1,136 | 1 | 180 MHz |
| Lite, direct tier (1 TX slot) | 1,067 | 40 | 1,046 | 0.5 | 183 MHz |
| AMD AXI DMA 7.1, emacZero's configuration | 1,655 | 119 | 3,427 | 2 | 173 MHz |
| AMD AXI DMA 7.1, the same in direct mode (`c_include_sg = 0`) | 1,131 | 98 | 1,773 | 2 | 176 MHz |

The Fmax figures are the best of three routed out-of-context builds
constrained at 5.0, 5.5 and 6.0 ns, for both cores (an 8.0 ns run
understates them, since Vivado stops optimising once timing is met); one
build moves by 5 to 15 MHz with placement alone, so the two cores are
level. Both are well above emacZero's 125 MHz. Against the AMD core in
direct mode, the direct tier uses about 6% fewer logic LUTs, 60% less
LUTRAM, 41% fewer flip-flops and one and a half BRAM tiles fewer; the larger saving
against scatter-gather mode is mostly the AMD descriptor engine.

### Against the AMD AXI DMA: what is missing

The lite core covers what emacZero's drivers use: one packet per buffer,
completion interrupts with coalescing, a received length per packet, and
a channel halt on a fatal error. It is **not** a general feature
equivalent of the AMD AXI DMA:

- No packet spread over several buffers (AMD chains descriptors with
  SOF and EOF). emacZero does not need this.
- No status/control stream and no APP words in descriptors. emacZero
  does not use them.
- No data realignment (DRE): buffers must be 4-byte aligned.
- 32-bit memory data. Addresses are 32-bit by default; `ADDR_BITS` up to
  64 adds a per-channel `ADDR_HI` register, so each channel works in one
  4 GiB window (AMD's 64-bit build carries full addresses in its
  descriptors). Both stream widths omit TID and TDEST. TX TUSER is optional (`TX_USER`, one bit on the TLAST beat).
- Lengths up to 65,535 bytes (AMD supports up to 26 bits; emacZero's
  instance uses 16).
- No multichannel mode, cyclic descriptor mode or keyhole bursts, and
  one clock for everything: the AMD core can clock MM2S, S2MM,
  scatter-gather and the register interface independently (each
  channel's stream shares its memory clock there too).
- No register compatibility (section 6): the register map and descriptor
  format differ, so AMD drivers do not run on it.
- Lower Fmax (above).
- The default build has one AXI read and one write burst in flight, so
  memory latency costs throughput ([Lite benchmarks](performance.md#lite-core)). `OUTSTANDING` 4
  (191 more LUTs) beats the AMD core in co-simulation with 64 clocks
  of memory latency (60-byte TX 0.821 bytes per clock against 0.712,
  above line rate; ahead with both directions running).

What it does that the AMD core does not:

- Independent per-channel reset. The AMD core also stops each channel on
  its own, but its reset takes the whole core.
- TX whole-packet buffering: a packet is offered on the stream only after
  all of its reads succeed, so a read error never reaches the MAC as a
  partial frame.
- A stream error flag and a truncation flag on every RX packet, with
  defined truncation of an oversize packet.
- Completion interrupts with a measured first-completion age, a rearm by
  consumer sequence, and thresholds that can change while the channel
  runs.
- Zero length is a fault in both tiers. The AMD core ignores a zero
  `LENGTH` write in direct mode and faults on a zero-length descriptor in
  scatter-gather mode.

### Software

The bare-metal driver is `sw/baremetal/include/axidmazero_lite.h` with
`src/axidmazero_lite.c`. It has one API for both tiers; the direct tier
is a ring of one entry. It covers:

- probe, and `axdz_lite_detect()` to tell the two personalities apart;
- configure, enable, stop and reset;
- submit, doorbell and poll;
- reclaim after a reset, with a flag saying whether the hardware had the
  entry (if so, a TX packet may have been sent);
- interrupt mask, ack, arm and coalescing.

Buffer cache maintenance is the caller's job, as in the full driver. The
driver cleans and invalidates its own ring slots.

Porting notes for emacZero's operating-system drivers (the full list,
as applied in this repository's Zephyr copy of the driver, is
[lite_os_drivers.md](lite_os_drivers.md) section 3; that copy still
recovers by stopping and resetting both channels, so the single-channel
recovery below is not implemented there):

- Linux: the AXI Ethernet driver needs the RX residue, which is the
  submitted capacity minus `RESULT.BYTES`.
- Zephyr: `dma_xilinx_axi_dma_last_received_frame_length()` maps to
  `RESULT.BYTES` of the last completion.
- Keep the channel-halt notification. A fault halts one channel; the
  driver must report it and reset only that channel.
- Discard `BAD`, `TRUNCATED` and `ABORTED` packets without resetting the
  DMA. They are packet results, not faults.
- The emacZero wrappers' TX frame buffer and RX error gate exist because
  of the AMD core and can go: the lite core buffers TX packets and
  reports RX errors per packet.

### Verification

- **RTL:** cocotb benches (`tests/rtl`, `-k lite_core`) against the
  Python model (`model/axidmazero_model/lite.py`), with AXI protocol
  checks and random backpressure. They cover seven builds: ring, a small
  ring with `RX_DROP`, direct, direct with `RX_DROP`, ring with 2 and with
  4 AXI bursts in flight (`OUTSTANDING`), and direct with 4. Further builds
  cover 32-bit streams, `PACKET_PREFETCH` and `TX_USER`. Four more use
  `ADDR_BITS` 40 or 64 in both tiers. Their TX and RX windows differ, and
  every AXI address is checked against its channel's window.
- **C driver co-simulation:** `scripts/run_cosim.py` with variants
  `lite`, `lite_direct` and `lite_emac`, and `tests/cosim/cosim_lite.cpp`.
  `lite_a40` (ring tier, `ADDR_BITS` 40) and `lite_direct_a64` (direct
  tier, 64) put DMA memory above 4 GiB, so every access depends on the
  `ADDR_HI` window the driver programs.
  The driver source, as it would run on a board, drives the Verilated
  core. The tests cover:
  - probe, and TX and RX traffic with random backpressure;
  - RX truncation and error boundaries;
  - starvation with and without drops;
  - STOP in the middle of a packet;
  - a 16-bit sequence wrap on both channels, with a COUNT interrupt armed
    across it under random backpressure (neither early nor late);
  - RX buffers straddling a 4 KiB boundary;
  - long stalls (hundreds to thousands of cycles) on every AXI channel,
    and an RX STOP with a write response held back: no quiet status, and
    RESET refused, until the response is in;
  - steady-state throughput (always-ready memory and stream), with
    floors on the ring tier;
  - interrupts;
  - faults with reset and reclaim: TX descriptor and RX payload faults,
    plus result-write and descriptor-read faults on the ring tier;
  - RX resets under TX traffic.
- **Throughput (co-simulation, 2026-11-09; direct tier 2026-11-13):** stream bytes per clock,
  always-ready memory and stream. Gigabit Ethernet at 125 MHz needs
  len / (len + 24): 0.984 at 1,514 bytes, 0.714 at 60.

  | Build | 1,514 B TX | 1,514 B RX | 60 B TX | 60 B RX |
  |---|---|---|---|---|
  | Ring, RX_FIFO_WORDS 32 (default) | 0.997 | 0.990 | 0.923 | 0.759 |
  | Ring, RX_FIFO_WORDS 16 | 0.997 | 0.947 | 0.923 | 0.759 |
  | Direct | 0.695 | 0.970 | 0.270 | 0.504 |

  With a FIFO of one burst, RX capture stalls at each burst start and
  long frames fall short of gigabit line rate; on the ring tier the
  default FIFO of two bursts reaches it. It became the default on 2026-11-13, once the RX
  byte count left the TREADY path and it met 125 MHz ([Lite benchmarks](performance.md#lite-core)). Both channels at once stay above line rate at 1,514 bytes
  (0.991 TX, 0.990 RX); at 60 bytes TX drops to 0.760 with RX running, still above
  line rate. The
  direct tier, one slot and a software round trip per packet, is not a
  gigabit configuration.
- **emacZero loopback:** `lite_emac` runs the ring tier behind emacZero's
  MAC in MII loopback, as section 15 describes for the full core. MII
  loopback at 25 MHz does not show 1 Gb/s throughput.
- **Board test:** `fpga/arty_a7/host/hwtest_lite.c` is
  the Arty A7 test ([Lite hardware tests](testing.md#lite-core-on-the-board)). It runs the
  driver from a host over the fcapz JTAG bridge against a harness:
  - DMA memory in block RAM;
  - an internal loopback with error injection;
  - an error window for bus faults;
  - counters;
  - emacZero on the DP83848.

  Variants `lite_arty` and `lite_arty_direct` run the same test against
  the Verilated harness. The PHY is modeled as MDIO registers, with MII
  looped back while BMCR.LOOPBACK is set.

  Both tiers pass:
  - loopback, injection, truncation;
  - TX and RX SLVERR with reset and reclaim;
  - interrupt;
  - throughput: 0.93 bytes per clock on the ring tier, 32 back-to-back
    1,514-byte packets;
  - the MAC/PHY loopback.

  The harness found that emacZero's register slave raises RVALID in the
  same cycle as ARREADY. The harness takes it then.

  On an Arty A7-100T (2026-11-09) both tiers pass all eight tests. The
  first board run failed only the MAC test: emacZero leaves reset with
  RX on, so with a cable on a live network a broadcast waited in its RX
  FIFO and reached the DMA ahead of the test frames. The test now
  disables RX (which makes emacZero discard what it holds) before setting
  PHY loopback, and drains the RX path before the checked run.

  The board build also runs at 125 and 135 MHz (an MMCM makes the
  system clock and the PHY's 25 MHz reference): both tiers pass all
  eight tests at both, 0.93 to 0.94 bytes per clock through the internal
  loopback; at 135 MHz 1,006 Mb/s (ring, 32 back-to-back 1,514-byte
  packets) and 1,018 Mb/s (direct, one packet). Routed slack: 0.126 ns
  (ring) and 0.182 ns (direct) at 125 MHz, 0.008 and 0.009 ns at
  135 MHz, the limit of that RTL on the -1 part. Its near-critical
  paths were the RX capture's byte count, the CSR write decode into the
  TX channel's interrupt state, and the PROD enables. These runs predate
  the byte-count and moderation restructure and the 32-word RX FIFO
  default (2026-11-12/13); the current RTL at 125 MHz routes with
  +0.382 ns (ring) and +0.276 ns (direct) and reaches 0.98 and 1.00
  bytes per clock on the board ([Lite hardware tests](testing.md#lite-core-on-the-board)).

  The harness memory can also hold back read data and write responses
  and take up to four bursts in flight (2026-11-19). With a 64-clock
  round trip, `OUTSTANDING` 4 sends 60-byte packets at 0.828 bytes per
  clock on the board against 0.397 for the default build, with the same
  clock counts as the Verilated harness.
- **Static review:** Findings from the ABI, RTL, and driver review were
  fixed.

- **Operating-system drivers:** a Zephyr DMA API driver and a Linux
  dmaengine provider wrap the same C driver ([lite_os_drivers.md](lite_os_drivers.md),
  which also lists the changes emacZero's two drivers need). Both run
  on hardware with cached DDR and real network traffic: Zephyr on the
  Arty's VexRiscv (100 Mb/s MII) and on the ZCU106's Cortex-R5, Linux
  on the ZCU106's A53s, both at 1 Gb/s over 1000BASE-X. Descriptor and
  DECERR fault recovery is tested on both channels on the ZCU106 (Linux
  and Zephyr) and on RX on the Arty.

Not done yet: emacZero's own drivers patched upstream (the Linux runs
use emacZero's unmodified driver), Linux on a 32-bit ARM board, and the
Arty Zephyr suite rerun with the TX fault injection (lite_os_drivers.md
section 4).

## 17. Out of scope (deliberate cuts)

Any vendor DMA register compatibility (PG021 AXI DMA, MCDMA, PG020 VDMA,
PG278 frame buffer); TDEST multichannel scheduling (initially); per-beat
sideband preservation; hardware genlock buffer
pools, weaving/deinterlacing, tiled/compressed layouts, negative stride
(later); CSC/scaling/debayer (never in this project); keyhole/FIXED bursts (initially);
VHDL port of the Full core until its Verilog is stable (Lite has one,
`rtl/vhdl/`); RSS/TSO/checksum inside the DMA
(checksum stays in emacZero); one frequency promise for every
width/frontend/CDC combination.

## 18. Top risks

1. Late hardware feedback (native only): mitigated by the reduced stage 1
   (bare-metal on the Arty) and the C driver co-simulation.
2. Completion visible before payload -> intermittent corruption.
3. Cache maintenance on non-coherent systems overwrites hardware state.
4. Soft reset abandons in-flight AXI transactions.
5. Native hardware still driven through per-packet dmaengine -> no gain.
6. Descriptor/CQ bandwidth and pointer chasing cap small packets.
7. A driver delivers a frame before its EOF completion, admitting a late
   `terror`.
8. Frame buffering duplicated (DMA + MAC) or deadlocking.
9. Hardware line-rate targets mistaken for OS-stack guarantees.
10. Driver scope: three platform families, several providers/backends
    (plus video integrations) to write and maintain.
11. A buffer returned while capture or a repeating display can still
    access it.
12. Bandwidth qualified on averages while service deadlines are missed.
13. Silent layout corruption (PPC padding, component order, chroma phase,
    FourCC mapping).
14. A queue reset or video mode change disrupting unrelated channels.
15. Video format scope swamping the packet milestones.

## 19. Open decisions

Decided: Apache-2.0; native only, no vendor compatibility (section 6);
Ethernet first, video after (section 15); separate SQ/CQ (section 7);
merged master in stage 1, split qualified in stage 2 (section 4); Linux
kernel sources dual-licensed `GPL-2.0-only OR Apache-2.0` (section 13);
TX read errors contained by the DMA's TX store-and-forward, no emacZero
change (section 9); a TX packet buffer in every build, and RX payload
writes sharing the write mover in `CHUNK` pieces (section 9); queue
counters cleared by an accepted queue `RESET` and global reset (abi.md
section 7, ABI 0.3); a separate lite core with its own ABI for builds
near the AMD AXI DMA's size, with ring and direct tiers, cut-through RX
and simplified faults (section 16).

Open:

1. First non-AMD hardware target for the vendor-neutrality proof.
2. First video target: KV260_DP writer (simplest, no V4L2) or the IMX477
   V4L2 pipeline.
3. Page-list frame SG: stage 8 (proposed), or into frame write v1 if a
   target without an IOMMU or CMA needs it early.
4. TX packets on STOP: abi.md finishes a packet already on the stream
   and completes the fetched segments of a packet without `EOP` with
   `ABORTED`, but does not say whether a complete packet that is fetched
   or admitted (CQ slots reserved, maybe read into the packet buffer)
   but not yet on the stream is sent or aborted. The model sends it
   (STOP drains admitted work; its reads may be done already).
