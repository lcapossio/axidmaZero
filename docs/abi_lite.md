<!--
axidmaZero - lite personality ABI reference
Author: Leonardo Capossio - bard0 design - hello@bard0.com
Copyright (c) 2026 Leonardo Capossio
SPDX-License-Identifier: Apache-2.0
-->

# axidmaZero Lite ABI (0.6 to 0.9)

The lite personality is a separate, small core (`rtl/axidmaz_lite_core.v`)
for builds that need to come close to the AMD AXI DMA in size. It is not
a profile of the full core: it has its own register map and descriptor
format. The full personality ([abi.md](abi.md), ABI 0.5) is unchanged
by it. The **numbers** come from
[`abi/axidmazero_lite.toml`](../abi/axidmazero_lite.toml); the tables
between `BEGIN GENERATED` / `END GENERATED` markers are produced by
`python scripts/gen_abi.py` and checked with `--check`. The **semantics**
below are normative.

**Status.** Implemented (2026-11-09): the RTL, the C driver and the
Zephyr and Linux adapters use these numbers, verified in simulation and
on an Arty A7-100T. **Frozen at 0.6 (2026-11-24):** the register map,
descriptor format, codes and the semantics below do not change within
ABI 0.6. A compatible addition bumps ABI_MINOR; an incompatible change
bumps ABI_MAJOR. Clarifications that describe existing behaviour change
no number. ABI 0.7 adds the optional 32-bit packet stream. Byte-wide
builds continue to use ABI 0.6. ABI 0.8 adds the optional TX TUSER
output (`TX_USER`, section 11), at either stream width; builds without
it keep reporting 0.6 or 0.7. All three revisions use the same
registers, descriptors, result codes, and driver operations; 0.8 only
gives the `TLAST_TUSER` control bit a meaning on TX. ABI 0.9 adds
memory addresses wider than 32 bits (`ADDR_BITS`, section 10): a
per-channel `ADDR_HI` register, the only new register. A 0.9 build
reports 0.9 whatever else it has, and a driver reads the stream width
and `TX_USER` from `BUS_INFO` and `LITE_INFO`; builds with 32-bit
addresses keep reporting 0.6, 0.7 or 0.8.

## Index

- [1. Overview](#1-overview)
- [2. Discovery](#2-discovery)
- [3. Constants and enumerations](#3-constants-and-enumerations)
- [4. Register access rules](#4-register-access-rules)
- [5. Management registers](#5-management-registers)
- [6. Channel registers](#6-channel-registers)
- [7. Channel states and commands](#7-channel-states-and-commands)
- [8. Ring tier: descriptors and ownership](#8-ring-tier-descriptors-and-ownership)
- [9. Direct tier](#9-direct-tier)
- [10. Publication and interrupts](#10-publication-and-interrupts)
- [11. TX](#11-tx)
- [12. RX](#12-rx)
- [13. STOP, RESET and faults](#13-stop-reset-and-faults)
- [14. Build parameters](#14-build-parameters)

## 1. Overview

One TX channel and one RX channel use 8-bit or 32-bit AXI4-Stream,
chosen at elaboration. RX takes `TUSER[0]` as a per-packet error flag;
TX drives `TUSER[0]` only in a `TX_USER` build (section 11). The core has one merged AXI4 memory master with
32-bit data and 32-bit addresses (up to 64 with `ADDR_BITS`, each
channel in a 4 GiB window set by its `ADDR_HI`), one AXI4-Lite CSR
slave, and one interrupt.
A build has one of two tiers, chosen at elaboration:

- **Ring tier** (`LITE_INFO.DESCRIPTOR_RING = 1`): each channel owns a
  ring of 16-byte descriptors in memory. A descriptor is one packet in
  one contiguous buffer. Hardware reads the first 8 bytes of a
  descriptor and writes its 4-byte `RESULT` in place. Two indexes,
  `PROD` (software) and `DONE` (hardware), are the only ownership
  mechanism; there is no ownership bit in memory.
- **Direct tier** (`DESCRIPTOR_RING = 0`): no memory structures. Software
  writes `ADDR`, then `LEN`, which submits one transfer; the result is
  read from registers. One transfer per channel at a time.

Both tiers share the channel state machine, the interrupt rules and the
fault rules. Compared with the full personality the lite one has no
completion queue, status record, gather, spill, RX offset, metadata,
counters bank, watchdog, address windows or programmable AXI
attributes, and a fault halts the channel without per-entry error
results (section 13). Compared with the AMD AXI DMA (which already stops
each channel on its own) it adds an independent per-channel reset (AMD's
reset takes the whole core), whole-packet TX buffering in which a packet
is offered on the stream only after all of its reads succeed, an RX
stream error flag reported per packet, defined truncation of RX packets
longer than their buffer, and completion interrupts with a measured
first-completion age, a rearm by consumer sequence and thresholds that
can change while the channel runs.

## 2. Discovery

`ID`, `VERSION` and `CAPS0` sit at the offsets of the full personality.
A driver reads `ID`, then `VERSION`. Lite reports ABI 0.6 for 8-bit
streams and ABI 0.7 for 32-bit streams, or ABI 0.8 for either width
when `TX_USER` is built (`LITE_INFO.TX_USER`), or ABI 0.9 for any
build with addresses wider than 32 bits (`LITE_INFO.ADDR_HI`).
`CAPS0.LITE` identifies the core.
`BUS_INFO.ST_BYTES_LOG2` reports the configured stream width and
`BUS_INFO.Q_ADDR_BITS` the memory address width.
`LITE_INFO` then gives the tier and the build: ring size and slot
stride, TX slots, and whether the optional RX drop facility is built.
`QUEUE_INFO`, `BUS_INFO`, `MAX_LEN` and `CLK_HZ` keep their full field
positions with lite values. Offsets the lite core does not implement read
0. The full queue registers at `0x1000` and above are absent (read 0).

## 3. Constants and enumerations

<!-- BEGIN GENERATED: lite_meta -->
| Constant | Value |
|---|---|
| prefix | `AXDZ_LITE` |
| id | `0x4158445A` |
| abi_major | `0x00000000` |
| abi_minor | `0x00000006` |
| abi_minor_stream32 | `0x00000007` |
| abi_minor_tx_user | `0x00000008` |
| abi_minor_addr_hi | `0x00000009` |
| impl_rev | `0x00000000` |
| csr_window_bytes | `0x00010000` |
| mgmt_base | `0x00000000` |
| chan_base | `0x00008000` |
| chan_stride | `0x00000040` |
| num_chans | `0x00000002` |
| seq_bits | `0x00000010` |
| ring_log2_min | `0x00000004` |
| ring_log2_max | `0x0000000E` |
| desc_rev | `0x00000001` |
| moderation_unit_ns | `0x000003E8` |
| addr_bits | `0x00000020` |
| addr_bits_max | `0x00000040` |
| mm_bytes_log2 | `0x00000002` |
| st_bytes_log2 | `0x00000000` |
<!-- END GENERATED: lite_meta -->

<!-- BEGIN GENERATED: lite_enums -->
#### chan

Channel index (channel aperture chan_base + index * chan_stride).

| Value | Name | Description |
|---|---|---|
| `0x00` | TX | memory -> AXI4-Stream |
| `0x01` | RX | AXI4-Stream -> memory |

#### qstate

Channel state (STATUS.STATE).

| Value | Name | Description |
|---|---|---|
| `0x00` | DISABLED | reset state; RING_BASE and CFG writable |
| `0x01` | CONFIGURED | configuration latched by CONFIGURE; submissions accepted, none executed |
| `0x02` | RUNNING | executing submissions |
| `0x03` | STOPPING | no new admissions; admitted work finishing |
| `0x04` | QUIESCENT | stopped; admitted work and result publication retired |
| `0x05` | FAULT | halted by a fatal error; outstanding AXI work retires until MEM_QUIET |

#### qcmd

Channel command (CMD write value).

| Value | Name | Description |
|---|---|---|
| `0x00` | NOP | no operation |
| `0x01` | CONFIGURE | DISABLED -> CONFIGURED: validate and latch RING_BASE / CFG |
| `0x02` | ENABLE | CONFIGURED or QUIESCENT -> RUNNING |
| `0x03` | STOP | RUNNING -> STOPPING -> QUIESCENT |
| `0x04` | RESET | CONFIGURED, QUIESCENT, or FAULT with MEM_QUIET (TX also STREAM_QUIET) -> DISABLED |

#### errclass

Result and fault classes (RESULT.CLASS, STATUS.RESULT_CLASS, ERROR_INFO.CLASS); codes shared with the full personality.

| Value | Name | fault | Description |
|---|---|---|---|
| `0x00` | NONE | False | success |
| `0x01` | BAD_FRAME | False | RX: the stream error flag (TUSER[0]) was set on a byte of the packet; the bytes were still written |
| `0x02` | TRUNCATED | False | RX: the packet was longer than the buffer capacity; capacity bytes written, the rest discarded |
| `0x03` | ABORTED | False | RX: packet cut by STOP; the prefix taken before STOP was written |
| `0x10` | DESC_MALFORMED | True | zero length / capacity, reserved CONTROL (LEN) bits set, or TLAST_TUSER set where it is not built (RX, or no TX_USER) |
| `0x11` | DESC_UNSUPPORTED | True | misaligned address, TX length above MAX_LEN, RX capacity not a multiple of 4 or above RX_CAP_MAX |
| `0x12` | BOUNDS | True | the buffer (rounded up to whole words) passes the end of the 32-bit address space (with ADDR_HI: of the channel's 4 GiB window) |
| `0x13` | SEQ_ILLEGAL | True | ring: PROD advanced past the ring capacity or upper bits set |
| `0x20` | AXI_RD_PAYLOAD | True | TX payload read returned SLVERR/DECERR |
| `0x21` | AXI_WR_PAYLOAD | True | RX payload write returned SLVERR/DECERR |
| `0x22` | AXI_RD_DESC | True | ring: descriptor fetch returned SLVERR/DECERR |
| `0x23` | AXI_WR_RESULT | True | ring: RESULT write returned SLVERR/DECERR |
<!-- END GENERATED: lite_enums -->

Capability bits the lite core sets (`CAPS0`; every other bit reads 0,
including `MODERATION`, `COUNTERS` and `FAULT_DETAIL`, whose full
register contracts the lite core does not offer):

<!-- BEGIN GENERATED: lite_caps -->
| Bit | Name | Description |
|---|---|---|
| 13 | TX_SAF | TX store-and-forward: a packet is read completely before its first stream byte (always set by the lite core) |
| 24 | LITE | lite personality: LITE_INFO and the channel registers of docs/abi_lite.md replace the full queue registers |
<!-- END GENERATED: lite_caps -->

## 4. Register access rules

- The CSR window is 64 KiB of 32-bit AXI4-Lite registers, with
  independent AW and W acceptance. Reserved offsets, registers of the
  other tier, registers whose `needs` bit is absent, and writes to
  read-only registers all return `OKAY`: reads give 0 and writes have no
  effect.
- **Command registers** (marked "command": `CMD`, `PROD`, `LEN`,
  `IRQ_ARM`, `GLOBAL_CTRL`) act only on a full-word write
  (`WSTRB = 0xF`). A partial write is ignored and has no side effect.
  Storage and `W1C` registers honour byte strobes.
- `W1C` bits are cleared by writing 1; a cause raised on the clock of its
  clear stays set.
- `RWS` registers (`RING_BASE`, `CFG`) are writable in `DISABLED` only
  and are latched by `CONFIGURE`; writes in other states are ignored.
- Reserved bits of storage registers read 0 and ignore writes.
- An accepted channel `RESET` returns every register of that channel to
  its reset value, except `STATUS.RESYNC` (section 12). Global registers
  are unaffected.

## 5. Management registers

<!-- BEGIN GENERATED: lite_mgmt_regs -->
| Offset | Name | Tier | Access | Reset | Description |
|---|---|---|---|---|---|
| `0x000` | ID | both | RO | 0x4158445A | core identifier, ASCII AXDZ |
| `0x004` | VERSION | both | RO | version | ABI and implementation version (0.6 for 8-bit streams, 0.7 for 32-bit streams, 0.8 for either width with TX_USER, 0.9 for any build with ADDR_BITS above 32) |
| | `[15:0]` IMPL_REV | | | | implementation revision |
| | `[23:16]` ABI_MINOR | | | | ABI minor |
| | `[31:24]` ABI_MAJOR | | | | ABI major |
| `0x008` | CAPS0 | both | RO | 0x01002000 | capability bits: LITE and TX_SAF, all others 0 |
| `0x00C` | CAPS1 | both | RO | 0x00000000 | reads 0 |
| `0x010` | QUEUE_INFO | both | RO | 0x00010102 | channel and vector counts (full field positions) |
| | `[7:0]` NUM_QUEUES | | | | 2 channels |
| | `[15:8]` NUM_VECTORS | | | | 1 interrupt output |
| | `[23:16]` MAX_GATHER | | | | 1: one buffer per packet |
| | `[31:24]` NUM_WINDOWS | | | | 0 |
| `0x014` | BUS_INFO | both | RO | 0x00022020 | address and data widths (full field positions); the reset value is the default build's (32-bit addresses, 8-bit streams), and each field follows the build |
| | `[7:0]` Q_ADDR_BITS | | | | AXI address width, 32 to 64 (build parameter ADDR_BITS) |
| | `[15:8]` P_ADDR_BITS | | | | the same as Q_ADDR_BITS |
| | `[23:16]` MM_BYTES_LOG2 | | | | 2: 32-bit memory-mapped data |
| | `[31:24]` ST_BYTES_LOG2 | | | | 0: 8-bit streams (ABI 0.6, or 0.8 with TX_USER); 2: 32-bit streams (ABI 0.7, or 0.8 with TX_USER); either is ABI 0.9 with ADDR_BITS above 32 |
| `0x01C` | MAX_LEN | both | RO | param | maximum TX packet bytes (build parameter MAX_LEN) |
| `0x024` | CLK_HZ | both | RO | param | core clock frequency in Hz (IRQ_COAL.AGE_US is derived from it) |
| `0x03C` | LITE_INFO | both | RO | param | lite build description |
| | `[0]` DESCRIPTOR_RING | | | | 1 ring tier, 0 direct tier |
| | `[1]` RX_CUT_THROUGH | | | | 1: RX payload is written burst by burst while the packet arrives |
| | `[2]` COUNT_AGE_IRQ | | | | 1: IRQ_COAL count / age moderation |
| | `[3]` RX_DROP | | | | 1: CFG.DROP_NORES and DROP_NORES are built (build parameter RX_DROP) |
| | `[7:4]` DESC_REV | | | | ring descriptor revision (1); 0 in the direct tier |
| | `[12:8]` RING_LOG2 | | | | log2 of the ring entries; 0 in the direct tier |
| | `[15:13]` STRIDE_LOG2 | | | | log2 of the descriptor slot bytes (4 or 6); 0 in the direct tier |
| | `[20:16]` SEQ_BITS | | | | sequence width (16) |
| | `[22:21]` TX_SLOTS | | | | TX packet buffer slots (1 or 2) |
| | `[24:23]` DIRECT_DEPTH | | | | direct tier: transfers per channel (1); 0 in the ring tier |
| | `[25]` TX_USER | | | | 1: TX CONTROL (LEN) bit TLAST_TUSER drives TUSER[0] on the TLAST beat (build parameter TX_USER) |
| | `[26]` ADDR_HI | | | | 1: each channel has ADDR_HI, the address bits above 31 (build parameter ADDR_BITS above 32) |
| `0x040` | GLOBAL_CTRL | both | RW | 0x00000000 | global control (command) |
| | `[0]` IRQ_EN | | | | global interrupt enable |
| `0x044` | GLOBAL_STATUS | both | RO | 0x00000004 | global status |
| | `[1]` ANY_FAULT | | | | a channel is in FAULT |
| | `[2]` ALL_DISABLED | | | | both channels are DISABLED |
| `0x048` | IRQ_PENDING | both | RO | 0x00000000 | per channel: a cause is set in IRQ_STATUS and enabled in IRQ_MASK (independent of IRQ_EN) |
| | `[0]` TX | | | | TX channel |
| | `[1]` RX | | | | RX channel |
| `0x058` | LITE_LIMITS | both | RO | param | lite build limits |
| | `[7:0]` MAX_BURST | | | | maximum AXI burst, in 32-bit beats |
| | `[15:8]` RX_FIFO_WORDS | | | | RX burst buffer, in 32-bit words |
| | `[31:16]` RX_CAP_MAX | | | | maximum RX buffer capacity in bytes |
<!-- END GENERATED: lite_mgmt_regs -->

The interrupt output is `GLOBAL_CTRL.IRQ_EN` and the OR over both
channels of `IRQ_STATUS & IRQ_MASK`. There is no global reset bit; each
channel resets on its own (section 13).

## 6. Channel registers

Channel `c` (`chan`: TX = 0, RX = 1) at `chan_base + c * chan_stride`.

<!-- BEGIN GENERATED: lite_chan_regs -->
| Offset | Name | Tier | Access | Reset | Description |
|---|---|---|---|---|---|
| `0x000` | CMD | both | WO | 0x00000000 | channel command (qcmd); an unknown or illegal command is ignored and sets IRQ_STATUS.CMD_ERR (command) |
| `0x004` | STATUS | both | RO | 0x00000030 | channel state, quiescence and the direct result |
| | `[2:0]` STATE | | | | qstate |
| | `[4]` MEM_QUIET | | | | no AXI transaction of this channel offered or outstanding, and no admitted work still needing memory |
| | `[5]` STREAM_QUIET | | | | no packet being transmitted, received or drained |
| | `[7]` ARMED | | | | COMPLETE notification armed (IRQ_ARM) |
| | `[8]` CMD_ERR | | | | mirror of IRQ_STATUS.CMD_ERR |
| | `[9]` RESYNC | | | | RX: discarding a packet tail up to TLAST; TX: 0 |
| | `[10]` BUSY | | | | direct: a submitted transfer has not completed or been reclaimed by RESET |
| | `[11]` DONE_VALID | | | | direct: RESULT_BYTES and the result fields hold a completed transfer |
| | `[12]` BAD | | | | direct result: stream error flag seen |
| | `[13]` TRUNCATED | | | | direct result: tail beyond the capacity discarded |
| | `[14]` ABORTED | | | | direct result: packet cut by STOP |
| | `[23:16]` FAULT_CLASS | | | | class of the first fatal error (0 before a fault) |
| | `[31:24]` RESULT_CLASS | | | | direct result class (0 while DONE_VALID = 0) |
| `0x008` | RING_BASE | ring | RWS | 0x00000000 | ring base address; aligned to the ring span (entries x slot bytes) |
| `0x008` | ADDR | direct | RW | 0x00000000 | buffer address of the next transfer; 4-byte aligned; snapshotted by an accepted LEN write |
| `0x00C` | PROD | ring | RW | 0x00000000 | producer: sequence of the next descriptor software will post (doorbell) (command) |
| | `[15:0]` SEQ | | | | producer sequence; bits 31:16 must be 0 |
| `0x00C` | LEN | direct | RW | 0x00000000 | writing it submits a transfer of ADDR (TX length / RX capacity); reads the implemented fields of the last accepted value (reserved bits, and TLAST_TUSER where it is not built, read 0) (command) |
| | `[15:0]` LEN | | | | TX length (1..MAX_LEN) / RX capacity (multiple of 4, 4..RX_CAP_MAX) |
| | `[16]` FORCE_IRQ | | | | raise COMPLETE on this completion, bypassing moderation (if armed) |
| | `[17]` TLAST_TUSER | | | | TX with LITE_INFO.TX_USER: TUSER[0] high on the packet's TLAST beat, its meaning the stream peer's (e.g. SpaceWire EEP, Ethernet bad frame); must be 0 otherwise (RX, or no TX_USER), else DESC_MALFORMED |
| `0x010` | DONE | both | RO | 0x00000000 | sequence after the last confirmed completion |
| | `[15:0]` SEQ | | | | completion sequence |
| `0x014` | IRQ_STATUS | both | W1C | 0x00000000 | interrupt causes; a cause set on the same clock as its clear stays set |
| | `[0]` COMPLETE | | | | armed completion notification (moderated) |
| | `[1]` FAULT | | | | the channel entered FAULT |
| | `[2]` CMD_ERR | | | | a command or submission was rejected |
| | `[3]` STOPPED | | | | the channel reached QUIESCENT after STOP |
| | `[4]` NORES | | | | RX: a starvation episode started (a packet found no submission while RUNNING; section 12) |
| `0x018` | IRQ_MASK | both | RW | 0x00000000 | interrupt cause enables (IRQ_STATUS layout); masking keeps causes pending |
| `0x01C` | IRQ_ARM | both | WO | 0x00000000 | arm COMPLETE with the DONE value software has consumed up to (its first unconsumed sequence); notifies at once if DONE differs (command) |
| | `[15:0]` SEQ | | | | first unconsumed sequence; bits 31:16 must be 0 |
| `0x020` | IRQ_COAL | both | RW | 0x00000001 | COMPLETE moderation, compared live against the accumulated count and age (docs/abi_lite.md section 10) |
| | `[7:0]` COUNT | | | | notify after this many completions (0 acts as 1) |
| | `[15:8]` AGE_US | | | | or this many microseconds after the first completion (0: at the first completion) |
| `0x024` | ERROR_INFO | both | RO | 0x00000000 | first fatal error; cleared by an accepted RESET |
| | `[0]` VALID | | | | a fatal error is recorded |
| | `[1]` SEQ_VALID | | | | ERROR_SEQ names the operation |
| | `[9:8]` RESP | | | | AXI response of an AXI fault, else 0 |
| | `[23:16]` CLASS | | | | errclass |
| `0x028` | ERROR_SEQ | both | RO | 0x00000000 | sequence of the operation of the first fatal error (when SEQ_VALID) |
| | `[15:0]` SEQ | | | | operation sequence |
| `0x02C` | DROP_NORES | both | RO | 0x00000000 | RX: packets dropped whole for want of a submission (saturating); TX reads 0; cleared by an accepted RESET; reads 0 and ignores writes without LITE_INFO.RX_DROP |
| `0x030` | CFG | both | RWS | 0x00000000 | channel configuration; reads 0 and ignores writes without LITE_INFO.RX_DROP |
| | `[0]` DROP_NORES | | | | RX: drop whole packets that find no submission (else backpressure); TX: reads 0 |
| `0x038` | ADDR_HI | both | RWS | 0x00000000 | address bits ADDR_BITS-1:32 of every AXI access of the channel (ring, descriptors, buffers, RESULT); bits at and above ADDR_BITS - 32 read 0 and ignore writes; 0 after rst_n or an accepted RESET, kept by a RESET refused in DISABLED, so a driver taking over a channel writes it; reads 0 and ignores writes without LITE_INFO.ADDR_HI |
| `0x034` | RESULT_BYTES | direct | RO | 0x00000000 | bytes of the completed transfer (TX: sent; RX: written) |
| | `[15:0]` BYTES | | | | bytes |
<!-- END GENERATED: lite_chan_regs -->

## 7. Channel states and commands

States and command numbers are those of the full personality.

| State | Command / event | Next | Notes |
|---|---|---|---|
| any | NOP | same | no effect |
| DISABLED | CONFIGURE, valid | CONFIGURED | ring tier: `RING_BASE` aligned to the ring span and the span inside 32 bits |
| CONFIGURED, QUIESCENT | ENABLE | RUNNING | |
| RUNNING | STOP | STOPPING | no new admissions |
| STOPPING | admitted work and its publication retired, `MEM_QUIET` (no descriptor fetch or other AXI transaction of the channel offered or outstanding), TX also at a packet boundary on the stream | QUIESCENT | raises `STOPPED` |
| CONFIGURED, QUIESCENT | RESET | DISABLED | pending submissions reclaimed |
| FAULT | RESET with `MEM_QUIET` (TX: also `STREAM_QUIET`) | DISABLED | |
| CONFIGURED, RUNNING, STOPPING, QUIESCENT | fatal error | FAULT | first error recorded |
| FAULT | further error | FAULT | first error kept |

`CMD_ERR` (the command is ignored) is raised by: an unknown command or a
transition not in the table (including `STOP` outside `RUNNING` and
`RESET` from `RUNNING` or `STOPPING`); an invalid `CONFIGURE`; a `PROD`
or `LEN` write in `DISABLED`, `STOPPING` or `FAULT`; a `LEN` write while
`BUSY`; `IRQ_ARM` with bits 31:16 set. A `PROD` advance that breaks the
ring rule is a fault, not a `CMD_ERR` (section 8).

Submissions (`PROD`, `LEN`) are accepted in `CONFIGURED`, `RUNNING` and
`QUIESCENT`; only `RUNNING` executes them.

**Admission.** A TX submission is admitted when its first payload read
is requested from the shared memory master, which offers it on AR as
soon as the other channel's burst ends; a STOP after that point does not
withdraw it. An RX submission is admitted when the first byte of its
packet is taken from the stream.

## 8. Ring tier: descriptors and ownership

<!-- BEGIN GENERATED: lite_desc -->
16 bytes, revision 1. Unlisted bytes are reserved (written 0 by hardware, ignored on read; must be 0 when written by software).

| Offset | Bits | Name | Description |
|---|---|---|---|
| `0x00` | 32 | BUFFER_ADDR | TX source / RX destination, 4-byte aligned |
| `0x04` | 32 | CONTROL | length and flags |
| `0x08` | 32 | SW_COOKIE | software's; hardware neither reads nor writes it |
| `0x0C` | 32 | RESULT | written by hardware before DONE passes the entry |
<!-- END GENERATED: lite_desc -->

`CONTROL`:

<!-- BEGIN GENERATED: lite_control -->
| Bits | Name | Description |
|---|---|---|
| `[15:0]` | LEN | TX length (1..MAX_LEN) / RX capacity (multiple of 4, 4..RX_CAP_MAX) |
| `[16]` | FORCE_IRQ | raise COMPLETE on this completion, bypassing moderation (if armed) |
| `[17]` | TLAST_TUSER | TX with LITE_INFO.TX_USER: TUSER[0] high on the packet's TLAST beat, its meaning the stream peer's (e.g. SpaceWire EEP, Ethernet bad frame); must be 0 otherwise (RX, or no TX_USER), else DESC_MALFORMED |
| other | reserved | must be 0 (mask `0xFFFC0000`); non-zero is DESC_MALFORMED |
<!-- END GENERATED: lite_control -->

`RESULT` (written by hardware; it ignores the previous contents):

<!-- BEGIN GENERATED: lite_result -->
| Bits | Name | Description |
|---|---|---|
| `[15:0]` | BYTES | TX: bytes sent; RX: bytes written |
| `[23:16]` | CLASS | errclass: ABORTED, else TRUNCATED, else BAD_FRAME, else NONE |
| `[24]` | BAD | RX: stream error flag seen on a byte of the packet |
| `[25]` | TRUNCATED | RX: bytes beyond the capacity were discarded |
| `[26]` | ABORTED | RX: cut by STOP |
<!-- END GENERATED: lite_result -->

Let `N = 2^RING_LOG2`, `S = 2^STRIDE_LOG2` and
`delta(a, b) = (a - b) mod 65536`.

- Descriptor `seq` lives in slot `seq mod N` at `RING_BASE + slot * S`.
  Hardware reads bytes 0..7 and writes bytes 12..15 of the slot; slot
  padding is never accessed. `RING_BASE` is aligned to `N * S`.
- **Slot stride.** The default 64-byte slot keeps descriptors that
  software and hardware own at the same time in different 64-byte cache
  lines, so cache maintenance on a non-coherent system cannot overwrite
  a neighbour. The 16-byte stride (build option) requires uncached or
  coherent ring memory. A platform with cache lines above 64 bytes needs
  uncached or coherent ring memory in either case.
- Occupancy is `delta(PROD, DONE)`. Writing `PROD = p` is legal when
  `delta(p, PROD) <= N - delta(PROD, DONE)` and bits 31:16 are 0;
  rewriting the current value is a no-op. An illegal value is ignored
  and the channel enters `FAULT` with `SEQ_ILLEGAL` (`SEQ_VALID = 0`).
- Software writes the descriptor, makes it visible to the device
  (clean / barrier), then writes `PROD`. From then until `DONE` passes
  it, the whole slot and its buffer belong to hardware: software must
  not modify any byte of the slot, including `SW_COOKIE`.
- `DONE` passes an entry only after its `RESULT` write has completed
  with `OKAY` (section 10). A `RESULT` visible in memory earlier conveys
  nothing.
- After `DONE` passes an entry software reads `RESULT` (after an acquire
  barrier and, on non-coherent systems, an invalidate). Software must
  have consumed the previous result in a slot before it posts that slot
  again; the occupancy rule alone does not ensure that.

## 9. Direct tier

- `ADDR` is a staging register. An accepted `LEN` write snapshots `ADDR`
  and `LEN`, sets `BUSY`, clears `DONE_VALID` and the result fields, and
  submits the transfer with sequence `DONE`. Later `ADDR` writes do not
  affect it.
- On completion, in one clock: `RESULT_BYTES`, `STATUS.BAD`,
  `TRUNCATED`, `ABORTED` and `RESULT_CLASS` are set, `DONE_VALID` = 1,
  `BUSY` = 0, and `DONE` increments. The result describes sequence
  `DONE - 1` and stays until the next accepted `LEN` or a channel
  `RESET`.
- A `LEN` write while `BUSY`, or in `DISABLED`, `STOPPING` or `FAULT`,
  is ignored with `CMD_ERR` and does not touch the previous result. The
  contents of an accepted `LEN` and `ADDR` are validated like a ring
  descriptor; an invalid transfer faults the channel with `SEQ_VALID = 1`
  and `ERROR_SEQ` = its sequence, and produces no result.
- Direct mode cannot sustain minimum-size packets at line rate: every
  packet costs a register round trip, and RX takes no packet while no
  transfer is submitted.

## 10. Publication and interrupts

**Order.** For each entry, in sequence order:

- RX: every payload write completed with `OKAY`, then (ring) the
  `RESULT` write completed with `OKAY`, then `DONE` increments.
- TX: every payload read completed with `OKAY` and the last byte
  handshaken on the stream, then (ring) the `RESULT` write completed
  with `OKAY`, then `DONE` increments.

TX completion means the packet left the DMA, not that it left the MAC.
Memory traffic uses `INCR` bursts of 4-byte beats, ID 0, `AxCACHE =
0b0010` (normal non-cacheable non-bufferable), `AxPROT = 0`,
`AxQOS = 0`, `AxLOCK = 0`; a write response therefore means the data is
visible to other masters (abi.md section 11).

**Addresses.** Ring bases, descriptor `BUFFER_ADDR` and direct-tier
`ADDR` are 32-bit. With `ADDR_BITS` above 32 (`LITE_INFO.ADDR_HI`) the
AXI addresses are `ADDR_BITS` wide, and each channel's `ADDR_HI`
supplies bits `ADDR_BITS-1:32` of every access it makes: ring
descriptors, payload and `RESULT`. A channel's ring and buffers
therefore lie in one 4 GiB window, which software picks by writing
`ADDR_HI` while the channel is `DISABLED` (it is `RWS` in both tiers, so
the window cannot move under admitted work; an accepted `RESET` clears
it to 0). TX and RX can use different windows. `BOUNDS` applies within
the window: no access crosses into the next one. Bits at and above
`ADDR_BITS - 32` read 0 and ignore writes. `ADDR_HI` is 0 after `rst_n`
and after an accepted `RESET`; a `RESET` refused in `DISABLED` leaves it
alone, so a value an earlier owner wrote there stays. A driver that takes
over a channel writes `ADDR_HI` before `CONFIGURE`, 0 included, as the C
driver does on every configure.

Software submits after preparing buffers and descriptors for the device
(on non-coherent systems: clean TX buffers and descriptors, invalidate
or clean RX buffers so no dirty line is written back over DMA data
later), with a release barrier before the doorbell. It completes after
reading `DONE` (or `DONE_VALID`), with an acquire barrier, then
invalidating the completed descriptors and RX buffers before reading
them.

**Interrupt causes** (`IRQ_STATUS`): `COMPLETE`, `FAULT`, `CMD_ERR`,
`STOPPED` and, on RX, `NORES`. Only `COMPLETE` is armed and moderated.

- `IRQ_ARM(x)` takes `x` = the `DONE` value software has consumed up to,
  that is the sequence of the first entry it has **not** consumed (not
  the last one it has). It compares `x` with `DONE` (including a
  completion on that clock). If they differ, `COMPLETE` is raised at
  once and the channel stays disarmed. If equal, the channel arms and
  clears its moderation state.
- **Moderation state.** While armed the channel keeps `n`, the
  completions since arming, and `t`, the 1 us ticks since the first of
  them (`t` starts at 0 on the first completion). Both are 8-bit and
  saturate at 255. A tick is a shared 1 us strobe derived from
  `CLK_HZ`.
- While armed, `COMPLETE` is raised on any clock where `n >= 1` and
  (`n >= max(COUNT, 1)` or `t >= AGE_US`), with the `IRQ_COAL` values of
  that clock. So `AGE_US = 0` notifies at the first completion, and
  writing a value at or below the accumulated `n` or `t` notifies at
  once; raising a value never loses accumulated state. The age delay
  is at most `AGE_US` microseconds after the first completion. An entry
  with `FORCE_IRQ` raises `COMPLETE` when it completes. Raising
  `COMPLETE` disarms; completions while disarmed still advance `DONE`.
- `FAULT`, `CMD_ERR`, `STOPPED` and `NORES` are raised when their event
  happens, unmoderated.
- `W1C` clears causes, never arming or results. Masking a cause keeps it
  pending.

Race-free service order: read `DONE` (= `d`), consume the entries before
`d`, clear the handled causes, then write `IRQ_ARM(d)`. A completion
between the read of `DONE` and the arm is caught by the arm comparison.
Do not clear `COMPLETE` after arming.

## 11. TX

- TX is store-and-forward: a packet is read completely, with every read
  response `OKAY`, into a packet buffer slot before its first byte is
  offered on the stream. `LITE_INFO.TX_SLOTS` reports the guaranteed
  buffer capacity in `MAX_LEN` packets rounded up to whole words.
  With two, the next packet can be read while the previous one streams.
  `PACKET_PREFETCH` shares that capacity across up to 16 packets when
  their lengths allow it.
- `LEN` is 1..`MAX_LEN`; 0 is `DESC_MALFORMED` in both tiers (the AMD
  core ignores a zero LENGTH write in direct mode but faults on a
  zero-length descriptor in scatter-gather mode). `BUFFER_ADDR` is 4-byte aligned. Hardware reads whole words:
  the buffer, as mapped for the device, must cover `LEN` rounded up to a
  multiple of 4. The padding bytes are read and never sent. The rounded
  buffer must not pass the end of the 32-bit address space (`BOUNDS`);
  with `ADDR_HI`, the end of the channel's 4 GiB window.
- Exactly `LEN` bytes are sent, TLAST on the last. The DMA adds no
  Ethernet padding or FCS (emacZero does).
- A descriptor is validated before any payload read; an invalid one
  faults the channel and is not admitted.
- `TX_USER` builds (`LITE_INFO.TX_USER = 1`; ABI 0.8, or 0.9 with
  `ADDR_BITS` above 32) have a TX
  `TUSER[0]` output. It is high only on the TLAST beat of a packet whose
  `CONTROL` (ring) or `LEN` (direct) has `TLAST_TUSER` set, and low on every
  other beat. The core gives it no meaning: that is the stream peer's.
  Packet peers usually read it as an error end, for example a SpaceWire
  EEP instead of EOP or an Ethernet frame sent with a bad FCS.
  `TLAST_TUSER` changes nothing else: the bytes sent, `RESULT` and the
  completion are those of the same packet without it. The direct tier's `LEN` reads `TLAST_TUSER` back.
  Without `TX_USER` the core's `m_axis_tuser` port is tied low and
  `TLAST_TUSER` is reserved: set, it is `DESC_MALFORMED`, as it is on RX in
  every build.

## 12. RX

The 8-bit TX and RX streams carry one byte per handshake. TX drives
TKEEP high and byte-wide RX treats each beat as valid for compatibility
with integrations that omit TKEEP.

On the 32-bit streams, byte 0 is in TDATA[7:0]. Every nonfinal beat
carries four bytes with TKEEP `0xf`. TLAST marks a final beat with one
to four consecutive valid bytes starting in the low lane, encoded as
`0x1`, `0x3`, `0x7`, or `0xf`. This packed-beat rule applies to both
TX and RX. RX `TUSER[0]` flags an error on the beat.

**Cut-through.** The burst buffer holds `LITE_LIMITS.RX_FIFO_WORDS`
32-bit words. RX packs byte-wide beats little-endian or enqueues 32-bit
beats directly, and writes while the packet arrives. A burst is at most `MAX_BURST` beats and never crosses a
4 KiB boundary, the buffer capacity or the packet end. AW and W of a
burst are offered only once all of its data is buffered (or TLAST or a
STOP cut ends it shorter), so W never waits for the stream. The last
word's `WSTRB` covers only the packet's bytes.

**Capacity and flags.**

- The RX capacity is a multiple of 4, from 4 to `RX_CAP_MAX`. `MAX_LEN`
  does not limit RX.
- At most capacity bytes are written. Further bytes are taken and
  discarded through TLAST and set `TRUNCATED`; a packet of exactly
  capacity bytes is not truncated.
- `BAD` is the OR of `TUSER[0]` over every beat taken for the packet,
  including a discarded tail. It does not stop the writes: the frame is
  in memory and software discards it.
- `BYTES` is the number of bytes written (capacity for a truncated
  packet). Completion waits for TLAST and every payload write.

**No submission.** A packet that starts while the channel has no
submission, or is not `RUNNING`:

- is held off with TREADY low (default). emacZero's RX FIFO keeps
  framing intact under backpressure: a frame that arrives with the FIFO
  above its high-water mark is dropped whole, but in one already
  started, bytes that arrive while the FIFO has no room are lost and the
  frame arrives short, with `terror` (a `BAD` packet). Dropping
  (below) removes the backpressure of having no submission, the usual
  cause; backpressure from an admitted packet or internal buffer
  pressure remains;
- or, with `CFG.DROP_NORES = 1` (build option `RX_DROP`), is taken and
  dropped whole through TLAST; `DROP_NORES` counts it at its first byte.
  Dropping applies in every state except `DISABLED` and `FAULT`.
  A submission posted but not yet fetched, or internal buffer pressure,
  still backpressures; a drop once started finishes even if a submission
  arrives. No sequence is consumed.

**Starvation episodes.** An episode starts when a `RUNNING` channel
holds off or drops a packet for want of a submission (not for a
submission still being fetched, nor for buffer pressure); `NORES` is
raised then. It ends when a packet is admitted to a submission or the
channel leaves `RUNNING`. While it lasts no further `NORES` is raised,
even if software clears the cause; the next starvation after its end
raises it again.

**Resynchronisation.** A packet tail being discarded (after a STOP cut,
a fault or a reset during a packet) sets `RESYNC`. While it is set the
channel takes and discards bytes through TLAST in every state,
including `DISABLED`; an accepted channel `RESET` does not clear it, so
an old tail never becomes a new packet.

## 13. STOP, RESET and faults

| Event | Ring tier | Direct tier |
|---|---|---|
| STOP, nothing admitted | prefetched descriptors discarded; entries stay pending between `DONE` and `PROD` | the submitted transfer stays pending, `BUSY` = 1 |
| STOP during TX | every admitted packet finishes and completes normally | the same |
| STOP during RX | the bytes taken up to the STOP clock are written and the entry completes with `ABORTED` (normally if TLAST arrived on that clock); the tail is discarded under `RESYNC` | the same, in the result registers |
| ENABLE after STOP | pending entries resume in order | the pending transfer resumes |
| accepted RESET | indexes return to 0; pending entries are reclaimed without results | the transfer and result are reclaimed |

`QUIESCENT` and `RESET` do not wait for a discarded RX tail to reach
TLAST. A STOP-cut RX result carries the flags seen up to the cut.
With `PACKET_PREFETCH`, RX defers faults in prefetched descriptors until
earlier admitted packets retire. STOP discards prefetched validation
results. An AXI error from an offered descriptor read still faults with
that descriptor's sequence after the admitted packets retire.

**Fatal errors** (`fault = true` classes):

- The first one sets `FAULT`, `ERROR_INFO` and `ERROR_SEQ` (cleared only
  by an accepted `RESET`) and raises the `FAULT` cause. Priority between
  simultaneous first errors: write response, read response, descriptor
  validation, illegal `PROD`.
- No new admission, descriptor fetch or result write starts. AXI
  transactions already offered complete (VALID is never withdrawn); a
  TX packet already offered on the stream finishes. RX capture stops
  and the packet's tail is discarded under `RESYNC`.
- A result write already offered may still complete and advance `DONE`.
  No error result is written for the failing entry or later ones, and a
  failed result write never advances `DONE`.
- Software waits for `MEM_QUIET` (TX: also `STREAM_QUIET`), consumes up
  to `DONE`, then issues `RESET` and reclaims every entry from `DONE` to
  `PROD`. An unfinished TX entry may already have been sent; recovery
  must not assume a resend is safe.
- The other channel is not affected.

A channel `RESET` never resets the shared memory master or cancels an
AXI transaction. An unresponsive memory target, or a stream sink that
never takes the rest of an offered TX packet, needs a system reset.

## 14. Build parameters

| Parameter | Default | Legal | Notes |
|---|---|---|---|
| `DESCRIPTOR_RING` | 1 | 0, 1 | tier |
| `RING_LOG2` | 8 | 4..14 | ring tier |
| `DESC_STRIDE_LOG2` | 6 | 4, 6 | ring tier; 4 needs uncached/coherent rings |
| `TX_SLOTS` | 0: 2 (ring), 1 (direct) | 0 (automatic), 1, 2 (ring); 0, 1 (direct) | two are needed for minimum-size TX at line rate; the direct tier has one transfer at a time |
| `MAX_LEN` | 1518 | 1..65535 | TX packet limit |
| `RX_CAP_MAX` | 2048 | multiple of 4, 4..65532 | |
| `MAX_BURST` | 16 | 4, 8, 16, 32 | beats |
| `RX_FIFO_WORDS` | 0: `2 * MAX_BURST` | 0 (automatic), `MAX_BURST`, `2 * MAX_BURST` | `MAX_BURST` saves 3 FFs and 0 to 8 LUTs (synthesis varies) but stalls RX capture at each burst start, below gigabit for long frames in co-simulation (measured at `MAX_BURST` 16; [Lite performance tables](performance.md#other-lite-profiles)) |
| `RX_DROP` | 0 | 0, 1 | `CFG.DROP_NORES` and `DROP_NORES` |
| `OUTSTANDING` | 1 | 1, 2, 4 | AXI read bursts and write bursts in flight on the merged master. Above 1 the engines overlap memory round trips (next payload burst before the previous completes; ring tier: TX descriptor fetched during the previous payload read, RESULT writes awaiting their responses, the next RX packet admitted while the previous one's writes complete). Ordering and completion rules are unchanged (sections 8, 10, 13). Not visible to software |
| `ST_BYTES_LOG2` | 0 | 0, 2 | 8-bit or 32-bit AXI4-Stream in both directions |
| `TX_USER` | 0 | 0, 1 | TX `TUSER[0]` output driven by `CONTROL.TLAST_TUSER` on the TLAST beat (section 11); reports ABI 0.8 (0.9 with `ADDR_BITS` above 32). 1: within a few LUTs and FFs of the same build without it (one control bit per TX packet slot). 0: post-synthesis cell counts identical to the core before `TX_USER` |
| `ADDR_BITS` | 32 | 32..64 | AXI address width. Above 32, each channel's `ADDR_HI` (section 10) supplies bits `ADDR_BITS-1:32` of all its accesses, and the build reports ABI 0.9 and `LITE_INFO.ADDR_HI`. Above 32: up to 2 × (`ADDR_BITS` − 32) FFs (one `ADDR_HI` per channel) and, at 64 bits, 84 LUTs (direct tier) or 103 (ring tier) more, Fmax unchanged within placement noise (Arty A7-100T out of context, 2026-12-22). 32: post-route LUT, FF and timing identical to the core before `ADDR_BITS` |
| `PACKET_PREFETCH` | 0 | 0, 1 | Packs TX data in the existing packet RAM and stages up to eight RX descriptors. Requires 32-bit streams, the ring tier, two TX slots, and `OUTSTANDING` greater than one. |
| `CLK_HZ` | 125000000 | a multiple of 1000000, up to 10^9 | |
| `IMPL_REV` | 0 | 16 bits | `VERSION.IMPL_REV` |

Fixed: two channels, 32-bit memory data, one
merged AXI master (arbitrated at burst boundaries, one ID, so responses
return in request order), fixed AXI attributes, TX store-and-forward. With emacZero at 1 Gb/s the core runs at 125 MHz or
more.
