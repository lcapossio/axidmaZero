<!--
axidmaZero - software/hardware ABI reference
Author: Leonardo Capossio - bard0 design - hello@bard0.com
Copyright (c) 2026 Leonardo Capossio
SPDX-License-Identifier: Apache-2.0
-->

# axidmaZero ABI (0.5, queue ABI frozen)

This document is the normative contract between the hardware, the drivers and
the reference model. The **numbers** (offsets, widths, codes) come from
[`abi/axidmazero_abi.toml`](../abi/axidmazero_abi.toml); the tables between
`BEGIN GENERATED` / `END GENERATED` markers are produced by
`python scripts/gen_abi.py` and checked in CI with `--check`. Do not edit them
by hand. The **semantics** below are hand-written and normative. The Python
reference model (`model/axidmazero_model`) is the executable form of these
rules, and its tests (`tests/model`) are the conformance checks.

**Freeze.** ABI 0.2 (2026-10-31) freezes this document, the register map
and every descriptor layout, except the items below. From here a
compatible addition (a new `CAPS0` bit, register, error class, or field in
reserved space) raises `ABI_MINOR`, and an incompatible change raises
`ABI_MAJOR`; no frozen rule changes without one of them. ABI 0.3
(2026-11-03) adds what clears the queue counters (section 7). ABI 0.4
(2026-11-06) bounds `CQ_CONSUMER` and the armed `CQ` comparison by the
latest status write issued (sections 5 and 11), because a status record
can be visible before its write response; the register map is
unchanged and a driver that only consumes entries it has seen is
unaffected. ABI 0.5 (2026-11-07) makes some facilities that 0.4 always
had optional, each behind a new `CAPS0` bit (section 4, "Optional
facilities"), so a small build can leave them out. This is an explicit
exception to the rule above: a 0.4 driver may rely on a facility a 0.5
core lacks, so while `ABI_MAJOR` is 0 a driver accepts only the
major/minor pairs it supports (section 5). With every one of these
facilities present, a 0.5 core behaves as a 0.4 core apart from
`VERSION` and `CAPS0`. Still open,
and closed before ABI 1.0 (architecture.md section 15):

- moderation timer and IRQ mask/pending race semantics (section 11; only
  arming and publication order are fixed);
- fault-record and epoch-reuse rules in executable form (section 12);
- framing-error behaviour of frame queues (section 10; the completion
  encoding is fixed, the behaviour is provisional until stage 4).

The design rationale is in [architecture.md](architecture.md).

## Index

1. [Conventions](#1-conventions)
2. [Constants](#2-constants)
3. [Enumerations](#3-enumerations)
4. [Capabilities](#4-capabilities)
5. [Register access rules](#5-register-access-rules)
6. [Management registers](#6-management-registers)
7. [Queue registers](#7-queue-registers)
8. [Rings and ownership](#8-rings-and-ownership)
9. [Packet descriptors](#9-packet-descriptors)
10. [Frame descriptors](#10-frame-descriptors)
11. [Publication order and notification](#11-publication-order-and-notification)
12. [Queue states, faults and buffer reclamation](#12-queue-states-faults-and-buffer-reclamation)

## 1. Conventions

- All in-memory structures are little-endian. Byte offsets are from the
  start of the structure; widths are in bits.
- Unlisted bytes and bits are reserved. Hardware writes them as 0. Software
  must write them as 0 and must ignore them on read. A non-zero reserved
  field in a submission entry is `DESC_MALFORMED`.
- Sequence numbers (producers, consumers, `SQ_SEQ`, `CQ_SEQ`) are 32-bit
  modulo counters. Ring slot = `seq & (entries - 1)`.
- "Published" means written, with the write response received, in the order
  defined in section 11. Software cannot see the response: an entry is
  complete for software once it reads a status record `CQ_PRODUCER` past
  it, which can happen before hardware receives the response (AXI only
  guarantees visibility at the response, not invisibility before it).

## 2. Constants

<!-- BEGIN GENERATED: meta -->
| Constant | Value |
|---|---|
| prefix | `AXDZ` |
| id | `0x4158445A` |
| abi_major | `0x00000000` |
| abi_minor | `0x00000005` |
| impl_rev | `0x00000000` |
| csr_window_bytes | `0x00010000` |
| mgmt_base | `0x00000000` |
| queue_base | `0x00001000` |
| queue_stride | `0x00000400` |
| max_queues | `0x00000010` |
| ring_log2_min | `0x00000004` |
| ring_log2_max | `0x00000010` |
| ring_align | `0x00000040` |
| status_record_bytes | `0x00000040` |
| moderation_unit_ns | `0x000003E8` |
<!-- END GENERATED: meta -->

## 3. Enumerations

Error classes below `0x10` are per-entry results reported in the CQ; they
do not stop the queue. Classes marked `fault = true` move the queue to
`FAULT`. The one exception is `Q_CFG.NONHALT`: it lets the payload AXI
classes (`AXI_RD_PAYLOAD`, `AXI_WR_PAYLOAD`) be reported per entry while the
queue continues. Descriptor, bounds, sequence, ring, CQ, status and watchdog
faults always halt. `CMD_ILLEGAL` sets `Q_STATUS.CMD_ERR` and changes no
state.

<!-- BEGIN GENERATED: enums -->
#### qtype

Queue type, fixed at elaboration (Q_INFO.TYPE).

| Value | Name | Description |
|---|---|---|
| `0x00` | PKT_TX | packet MM2S: memory -> AXI4-Stream |
| `0x01` | PKT_RX | packet S2MM: AXI4-Stream -> memory |
| `0x02` | FRAME_WR | video frame write (capture) |
| `0x03` | FRAME_RD | video frame read (display) |

#### qstate

Queue state (Q_STATUS.STATE).

| Value | Name | Description |
|---|---|---|
| `0x00` | DISABLED | reset state; configuration registers writable |
| `0x01` | CONFIGURED | shadows latched by CMD_CONFIGURE; not fetching |
| `0x02` | RUNNING | fetching and executing SQ entries |
| `0x03` | STOPPING | no new entries started; in-flight work finishing |
| `0x04` | QUIESCENT | stopped; memory quiescent; stream at a packet/frame boundary |
| `0x05` | FAULT | halted by a fault; outstanding AXI work still tracked until MEM_QUIESCENT |

#### qcmd

Queue command (Q_CMD write value).

| Value | Name | Description |
|---|---|---|
| `0x00` | NOP | no operation |
| `0x01` | CONFIGURE | DISABLED -> CONFIGURED: validate and latch shadow registers |
| `0x02` | ENABLE | CONFIGURED or QUIESCENT -> RUNNING |
| `0x03` | STOP | RUNNING -> STOPPING -> QUIESCENT |
| `0x04` | RESET | CONFIGURED, QUIESCENT or FAULT (with MEM_QUIESCENT) -> DISABLED |

#### opcode

SQ entry opcode (control[3:0]).

| Value | Name | Description |
|---|---|---|
| `0x00` | INVALID | never valid; catches zeroed entries |
| `0x01` | PKT | packet buffer (TX source or RX destination) |
| `0x02` | FRAME | video frame (frame queues, 128-byte entry) |

#### errclass

Error class codes (CQ status[15:8], FAULT_INFO.CLASS).

| Value | Name | fault | Description |
|---|---|---|---|
| `0x00` | NONE | False | no error |
| `0x01` | BAD_FRAME | False | stream error flag (emacZero terror) seen in the packet; drop it |
| `0x02` | TRUNCATED | False | packet longer than buffer/limit; tail drained |
| `0x03` | ABORTED | False | entry retired unexecuted or partly executed by STOP or FAULT |
| `0x04` | FRAMING | False | video framing error (early/late/missing EOL, unexpected SOF) |
| `0x05` | OVERFLOW | False | video input overflow during an admitted frame |
| `0x10` | DESC_MALFORMED | True | reserved bit set, bad opcode, zero length, bad SOP/EOP |
| `0x11` | DESC_UNSUPPORTED | True | valid encoding the build does not support (alignment, gather, format) |
| `0x12` | BOUNDS | True | address window or address-width violation |
| `0x13` | SEQ_ILLEGAL | True | illegal doorbell (producer/consumer) advance; write ignored |
| `0x14` | CMD_ILLEGAL | False | command not legal in current state; ignored (reported in Q_STATUS.CMD_ERR) |
| `0x20` | AXI_RD_PAYLOAD | True | SLVERR/DECERR on a payload read |
| `0x21` | AXI_WR_PAYLOAD | True | SLVERR/DECERR on a payload write |
| `0x22` | AXI_RD_SQ | True | SLVERR/DECERR on an SQ entry fetch |
| `0x23` | AXI_WR_CQ | True | SLVERR/DECERR on a CQ entry write (no CQ entry can report it) |
| `0x24` | AXI_WR_STATUS | True | SLVERR/DECERR on a status-record write |
| `0x30` | WATCHDOG | True | no AXI or stream progress within the watchdog limit |

#### format

Frame memory format code (frame SQ format[15:0]); byte layouts defined in stage 4. bit = position in the FORMATS register; unit = LINE_BYTES of every plane must be a multiple of it; vsub = luma lines / chroma lines for 2-plane formats (luma lines must be a multiple of vsub).

| Value | Name | bit | planes | unit | vsub | Description |
|---|---|---|---|---|---|---|
| `0x01` | RGB888 | 0 | 1 | 3 |  | packed R,G,B 8-bit |
| `0x02` | BGR888 | 1 | 1 | 3 |  | packed B,G,R 8-bit |
| `0x03` | XRGB8888 | 2 | 1 | 4 |  | 32-bit pixel, explicit byte map in stage 4 |
| `0x04` | XBGR8888 | 3 | 1 | 4 |  | 32-bit pixel, explicit byte map in stage 4 |
| `0x10` | YUYV | 4 | 1 | 4 |  | packed 4:2:2 Y0 U Y1 V |
| `0x11` | UYVY | 5 | 1 | 4 |  | packed 4:2:2 U Y0 V Y1 |
| `0x12` | YUV444 | 6 | 1 | 3 |  | packed 4:4:4 8-bit |
| `0x20` | NV16 | 7 | 2 | 2 | 1 | semi-planar 4:2:2: Y plane, interleaved UV plane |
| `0x21` | NV12 | 8 | 2 | 2 | 2 | semi-planar 4:2:0: Y plane, UV plane with half the lines |
| `0x30` | GREY8 | 9 | 1 | 1 |  | 8-bit luma/mono |
| `0x31` | RAW16 | 10 | 1 | 2 |  | mono/Bayer sample in a 16-bit little-endian container |
<!-- END GENERATED: enums -->

## 4. Capabilities

A feature may be used only if its `CAPS0` bit is set. A submission that
needs a feature the build lacks completes with `DESC_UNSUPPORTED`. Such an
entry is reported, not silently corrected. `CONFIGURE` is illegal (it sets
`CMD_ERR` and the queue stays `DISABLED`) when a `Q_CFG` field needs a
capability the build lacks or holds a reserved or invalid value. Fields
marked "RX:" apply to `PKT_RX` only and are ignored by other queue types.

**Optional facilities (ABI 0.5).** Bits 17 to 23 cover facilities ABI 0.4
always had. A register that needs an absent capability (the register
tables name it) reads 0 in every queue state, from reset on. Every write
to it is ignored with `OKAY`, whatever `WSTRB`, and causes no command
error, fault, interrupt, snapshot or configuration change. The reset
values in the tables apply when the capability is present. A shared
register such as `Q_CFG` is never zeroed as a whole. Without each bit:

- `WATCHDOG`: no queue faults with class `WATCHDOG`; other faults,
  `STOP` and `RESET` are unchanged. Software bounds its own waits; a
  stalled output stream needs `GLOBAL_CTRL.RESET` (section 12).
- `FAULT_DETAIL`: the core-wide fault record (section 12) reads 0 and
  `SNAPSHOT` is ignored. Each queue's state, `Q_STATUS.FAULT_CLASS`,
  `GLOBAL_STATUS.ANY_FAULT` and the `FAULT` interrupt are unchanged.
- `AXI_ATTR_RW`: `Q_ATTR` reads 0 but the attributes are fixed at its
  reset value: `AxCACHE = 0b0010` (normal non-cacheable non-bufferable),
  `AxPROT = 0`, `AxQOS = 0` for all traffic (section 11).
- `MAX_PACKET_RW`: the packet limit is `MAX_LEN`.
- `TX_METADATA`: a TX entry's `METADATA` is ignored: it reaches no
  stream sideband and is not compared across gather segments. Software
  should write 0. CQ `METADATA` and the RX rule (must be 0) are unchanged.
- `EPOCH_ECHO`: `EPOCH` reads 0 and the `EPOCH` field of every CQ entry
  and of the status record is 0. Layouts, publication order and every
  other status-record rule are unchanged.
- `MODERATION` (bit 12) also gates the `MOD_*` registers: without it they
  read 0 and notification is unmoderated.

Bit 22 is reserved for RX metadata capture.

<!-- BEGIN GENERATED: caps -->
| Bit | Name | Description |
|---|---|---|
| 0 | DRE | byte-granular unaligned buffer addresses |
| 1 | TX_GATHER | a TX packet may span several SQ entries (SOP/EOP) |
| 2 | RX_SPILL | an RX packet may spill into several buffers (Q_CFG.RX_POLICY=SPILL) |
| 3 | FRAME_WRITE | at least one FRAME_WR queue |
| 4 | FRAME_READ | at least one FRAME_RD queue |
| 5 | PAGE_LIST | frame descriptor extension pointer with per-plane page lists |
| 6 | FRAME_REPEAT | frame read hold-last repetition |
| 7 | MM2MM | memory-to-memory queues |
| 8 | SPLIT_MASTER | separate queue and payload AXI masters |
| 9 | IRQ_ROUTING | per-queue interrupt vector routing (IRQ_ROUTEn) |
| 10 | ADDR_WINDOWS | address protection windows |
| 11 | NONHALT | Q_CFG.NONHALT: payload AXI errors reported per entry without halting |
| 12 | MODERATION | count / idle / max-age interrupt moderation |
| 13 | TX_SAF | TX store-and-forward: whole packet buffered before streaming (read errors contained) |
| 14 | TIMESTAMP | timestamps in frame CQ entries (TS_FREQ non-zero) |
| 15 | RX_OFFSET | Q_CFG.RX_OFFSET: RX packets start a few bytes into their first buffer; only with an 8- or 16-bit packet stream and a payload width of at least 32 bits, so offset 2 is always legal |
| 16 | COUNTERS | per-queue snapshot counters (queue offsets 0x100..0x14F, CNT_SNAPSHOT); COUNTER_INFO gives their width |
| 17 | WATCHDOG | hardware stall watchdog (WATCHDOG_US) |
| 18 | FAULT_DETAIL | first-fault diagnostic record (FAULT_INFO, FAULT_SEQ, FAULT_ADDR_LO/HI, SNAPSHOT) |
| 19 | AXI_ATTR_RW | programmable AXI attributes (Q_ATTR); without it the attributes are fixed (section 11) |
| 20 | MAX_PACKET_RW | runtime packet length limit (MAX_PACKET); without it the limit is MAX_LEN |
| 21 | TX_METADATA | TX SQ METADATA is checked and carried; without it TX METADATA is ignored |
| 23 | EPOCH_ECHO | EPOCH register, echoed in CQ entries and the status record; without it those fields are 0 |
<!-- END GENERATED: caps -->

## 5. Register access rules

- The CSR window is 64 KiB of 32-bit AXI4-Lite registers. Reads of
  reserved offsets inside the window return 0 with `OKAY`. Writes to them
  are ignored with `OKAY`.
- `ID` (offset `0x0`) reads `0x4158445A`, ASCII "AXDZ" most-significant byte
  first. `VERSION` (offset `0x4`) holds ABI major `[31:24]`, ABI minor
  `[23:16]` and the implementation revision `[15:0]`. A driver must refuse
  a different ABI major and, while the major is 0, any minor it does not
  explicitly support; equal majors alone do not make a 0.x core
  compatible. The implementation revision never selects compatibility.
  A driver checks `VERSION` before configuring anything.
- **Command and doorbell registers** (marked "command") act only on a
  full-word write (`WSTRB = 0xF`). A partial write is ignored and has no
  side effect. Storage registers honour byte strobes.
- **Doorbells are counters.** Writing `SQ_PRODUCER` publishes every entry
  before that sequence. Rewriting the current value is a no-op. An advance
  that would exceed the ring size, or that moves backwards, is ignored and
  the queue enters `FAULT` with class `SEQ_ILLEGAL`. `CQ_CONSUMER` follows
  the same rule against the `CQ_PRODUCER` of the latest status-record write
  hardware has issued, so software may consume up to any producer it reads
  in the status record even while the `CQ_PRODUCER` register still trails
  it (the register moves when that write's response returns). The bound
  never lets software consume entries it has not seen in a status record:
  those it reads stay the only ones it may consume. This holds in
  `CONFIGURED` and `QUIESCENT` too, where software may post entries before
  `ENABLE` or return CQ credits after `STOP`. In `DISABLED` doorbell writes
  are ignored and have no side effect; in `FAULT` an illegal advance is
  ignored and only reaches the fault record (section 12).
- **64-bit values** are written as `_LO` / `_HI` shadow words. These are
  writable only in `DISABLED` and are latched together by `CONFIGURE`.
  Live 64-bit counters and fault addresses are read only after an explicit
  snapshot (`CNT_SNAPSHOT`, `SNAPSHOT`), never as two independent reads.
- `W1C` bits are cleared by writing 1, each on its own; writing 0 leaves
  a bit unchanged. Other fields of a `W1C` register are read-only. `RWS` registers are shadow
  configuration: read/write in `DISABLED`, latched by `CONFIGURE`, and
  read-only (writes ignored) in every other state.

## 6. Management registers

<!-- BEGIN GENERATED: mgmt_regs -->
| Offset | Name | Access | Reset | Description |
|---|---|---|---|---|
| `0x000` | ID | RO | 0x4158445A | core identifier, ASCII AXDZ |
| `0x004` | VERSION | RO | version | ABI and implementation version |
| | `[15:0]` IMPL_REV | | | implementation revision |
| | `[23:16]` ABI_MINOR | | | ABI minor (compatible additions) |
| | `[31:24]` ABI_MAJOR | | | ABI major (incompatible changes; 0 = before ABI 1.0, see the freeze in abi.md) |
| `0x008` | CAPS0 | RO | param | capability bits (see caps table) |
| `0x00C` | CAPS1 | RO | 0x00000000 | reserved for more capability bits; reads 0 |
| `0x010` | QUEUE_INFO | RO | param | queue, vector and window counts |
| | `[7:0]` NUM_QUEUES | | | number of queue blocks implemented (1..16) |
| | `[15:8]` NUM_VECTORS | | | number of interrupt outputs (1..16) |
| | `[23:16]` MAX_GATHER | | | max SQ entries per TX packet (1 = no gather) |
| | `[31:24]` NUM_WINDOWS | | | number of address windows (0 = none) |
| `0x014` | BUS_INFO | RO | param | implemented address and data widths |
| | `[7:0]` Q_ADDR_BITS | | | queue-traffic master address width (32..64) |
| | `[15:8]` P_ADDR_BITS | | | payload master address width (32..64) |
| | `[23:16]` MM_BYTES_LOG2 | | | log2 of the payload AXI data width in bytes |
| | `[31:24]` ST_BYTES_LOG2 | | | log2 of the packet stream width in bytes |
| `0x018` | RING_INFO | RO | param | ring limits and entry sizes |
| | `[7:0]` LOG2_MIN | | | log2 of the minimum ring entries |
| | `[15:8]` LOG2_MAX | | | log2 of the maximum ring entries implemented |
| | `[23:16]` SQ_LOG2_BYTES | | | log2 of the packet SQ entry size (5 = 32 B) |
| | `[31:24]` CQ_LOG2_BYTES | | | log2 of the packet CQ entry size (5 = 32 B) |
| `0x01C` | MAX_LEN | RO | param | maximum bytes per TX SQ entry and per packet; RX LENGTH is buffer capacity and is not limited by it |
| `0x020` | DESC_INFO | RO | param | descriptor format revisions |
| | `[7:0]` PKT_SQ_REV | | | packet SQ entry revision |
| | `[15:8]` PKT_CQ_REV | | | packet CQ entry revision |
| | `[23:16]` FRAME_SQ_REV | | | frame SQ entry revision (0 = no frame queues) |
| | `[31:24]` FRAME_CQ_REV | | | frame CQ entry revision (0 = no frame queues) |
| `0x024` | CLK_HZ | RO | param | core clock frequency in Hz (moderation timers are derived from it) |
| `0x028` | TS_FREQ | RO | param | timestamp counter frequency in Hz (0 = no timestamps) |
| `0x02C` | FORMATS | RO | param | frame formats supported by the frame queues: bit n = format with bit = n (0 = no frame queues) |
| `0x030` | FRAME_MAX_LINE_BYTES | RO | param | largest LINE_BYTES a frame queue accepts (0 = no frame queues) |
| `0x034` | FRAME_MAX_LINES | RO | param | largest LINES a frame queue accepts, at most 65536 (0 = no frame queues) |
| `0x038` | COUNTER_INFO | RO | param | queue counter geometry |
| | `[7:0]` COUNTER_BITS | | | implemented bits of every queue counter, 32..64 (0 without CAPS0.COUNTERS); a counter wraps at 2^COUNTER_BITS and its bits above read 0 |
| `0x040` | GLOBAL_CTRL | RW | 0x00000000 | global control (command) |
| | `[0]` IRQ_EN | | | global interrupt enable |
| | `[1]` RESET | | | write 1: core reset (treated as ARESETn for the stream interfaces); self-clearing |
| `0x044` | GLOBAL_STATUS | RO | 0x00000000 | global status |
| | `[0]` RESET_BUSY | | | core reset in progress |
| | `[1]` ANY_FAULT | | | some queue is in FAULT |
| | `[2]` ALL_DISABLED | | | every queue is DISABLED (address windows are writable) |
| `0x04C` | WATCHDOG_US | RW | 0x000F4240 | per-queue watchdog limit in us (0 = off): FAULT WATCHDOG after this long without progress; discarded stream beats are not progress; reads 0 and ignores writes without CAPS0.WATCHDOG |
| `0x048` | IRQ_PENDING | RO | 0x00000000 | bit q: queue q has an enabled pending interrupt cause |
| `0x050` | IRQ_ROUTE0 | RW | 0x00000000 | vector for queues 0..7, 4 bits each (queue q at bits 4q+3:4q); only with CAPS0.IRQ_ROUTING |
| `0x054` | IRQ_ROUTE1 | RW | 0x00000000 | vector for queues 8..15, 4 bits each |
| `0x060` | SNAPSHOT | WO | 0x00000000 | write 1 to bit 0: latch the fault record address for consistent 64-bit reads (command); reads 0 and ignores writes without CAPS0.FAULT_DETAIL |
| `0x100` | FAULT_INFO | W1C | 0x00000000 | first-fault record; VALID and OVERFLOW are W1C (clearing VALID re-arms it), the other fields are read-only and keep the last record; reads 0 and ignores writes without CAPS0.FAULT_DETAIL |
| | `[0]` VALID | | | a fault is recorded |
| | `[1]` OVERFLOW | | | further faults occurred while VALID (not recorded) |
| | `[7:4]` QUEUE | | | queue number |
| | `[9:8]` RESP | | | AXI response (2 = SLVERR, 3 = DECERR, 0 if not an AXI fault) |
| | `[23:16]` CLASS | | | error class code |
| `0x104` | FAULT_SEQ | RO | 0x00000000 | SQ sequence of the faulting entry (if any); reads 0 and ignores writes without CAPS0.FAULT_DETAIL |
| `0x108` | FAULT_ADDR_LO | RO | 0x00000000 | faulting address [31:0] (snapshot); reads 0 and ignores writes without CAPS0.FAULT_DETAIL |
| `0x10C` | FAULT_ADDR_HI | RO | 0x00000000 | faulting address [63:32] (snapshot); reads 0 and ignores writes without CAPS0.FAULT_DETAIL |
<!-- END GENERATED: mgmt_regs -->

### Address windows

Present only with `CAPS0.ADDR_WINDOWS`. `QUEUE_INFO.NUM_WINDOWS` is at
most 16, so the window block stays below the queue registers.

- **Update:** window registers are writable only while
  `GLOBAL_STATUS.ALL_DISABLED` is set. Writes at any other time are
  ignored (with `OKAY`). The 64-bit base and limit therefore never change
  while a queue can issue an access.
- **Matching:** when no window has `CTRL.EN` set, checking is off and every
  access is allowed. When at least one window is enabled, every access
  must lie entirely inside **one** enabled window whose `CTRL` permits its
  direction (READ/WRITE) and its traffic class (QUEUE = SQ/CQ/status,
  PAYLOAD = data). Windows may overlap; an access is allowed if any one
  window allows it. Anything else is `BOUNDS`.

<!-- BEGIN GENERATED: window_regs -->
Window `w` at `0x400 + w * 0x20`.

| Offset | Name | Access | Description |
|---|---|---|---|
| `+0x00` | BASE_LO | RW | window base [31:0] |
| `+0x04` | BASE_HI | RW | window base [63:32] |
| `+0x08` | LIMIT_LO | RW | inclusive window limit [31:0] |
| `+0x0C` | LIMIT_HI | RW | inclusive window limit [63:32] |
| `+0x10` | CTRL | RW | bit0 EN, bit1 READ, bit2 WRITE, bit3 QUEUE traffic, bit4 PAYLOAD traffic |
<!-- END GENERATED: window_regs -->

## 7. Queue registers

Queue `q` occupies `0x1000 + q * 0x400`. Offsets below are inside that block.

<!-- BEGIN GENERATED: queue_regs -->
| Offset | Name | Access | Reset | Description |
|---|---|---|---|---|
| `0x000` | Q_INFO | RO | param | queue type and limits |
| | `[3:0]` TYPE | | | queue type (qtype) |
| | `[12:8]` LOG2_MAX | | | log2 of the maximum ring entries for this queue |
| `0x004` | Q_CMD | WO | 0x00000000 | queue command (qcmd); illegal commands are ignored and set Q_STATUS.CMD_ERR (command) |
| `0x008` | Q_STATUS | RO | 0x00000000 | queue state and quiescence |
| | `[2:0]` STATE | | | qstate |
| | `[4]` MEM_QUIESCENT | | | no AXI work of this queue owed, outstanding or pending: frontend commands, mover commands, gather chains, drop reports (movers.md section 9) |
| | `[5]` STREAM_QUIESCENT | | | stream interface idle at a packet/frame boundary |
| | `[6]` BUF_EMPTY | | | internal buffers of this queue hold no data |
| | `[7]` ARMED | | | completion notification armed (IRQ_ARM) |
| | `[8]` CMD_ERR | | | sticky: an illegal command was ignored; cleared by IRQ_STATUS.CMD_ERR W1C |
| | `[9]` RESYNC | | | input queue: discarding the stream up to the next packet end / frame start |
| | `[23:16]` FAULT_CLASS | | | class of the fault that entered FAULT |
| `0x00C` | Q_CFG | RWS | 0x00000100 | queue configuration (latched by CONFIGURE) |
| | `[0]` NONHALT | | | payload AXI errors are reported per entry and the queue continues (needs CAPS0.NONHALT) |
| | `[5:4]` RX_POLICY | | | RX: 0 = single buffer, truncate; 1 = spill into next buffers (needs CAPS0.RX_SPILL) |
| | `[8]` DRAIN | | | RX: discard whole packets while not RUNNING or out of buffers (else backpressure) |
| | `[14:12]` RX_OFFSET | | | RX: zero bytes written before each packet in its first buffer; a multiple of the stream width and less than the payload width (needs CAPS0.RX_OFFSET) |
| `0x010` | SQ_BASE_LO | RWS | 0x00000000 | SQ base [31:0], 64-byte aligned |
| `0x014` | SQ_BASE_HI | RWS | 0x00000000 | SQ base [63:32] |
| `0x018` | CQ_BASE_LO | RWS | 0x00000000 | CQ base [31:0], 64-byte aligned |
| `0x01C` | CQ_BASE_HI | RWS | 0x00000000 | CQ base [63:32] |
| `0x020` | STATUS_ADDR_LO | RWS | 0x00000000 | status record address [31:0], 64-byte aligned |
| `0x024` | STATUS_ADDR_HI | RWS | 0x00000000 | status record address [63:32] |
| `0x028` | RING_SIZE | RWS | 0x00000404 | ring sizes as log2 entries |
| | `[4:0]` SQ_LOG2 | | | log2 SQ entries |
| | `[12:8]` CQ_LOG2 | | | log2 CQ entries |
| `0x02C` | EPOCH | RWS | 0x00000000 | queue incarnation, copied into CQ entries and the status record; reads 0 and ignores writes without CAPS0.EPOCH_ECHO |
| `0x030` | MAX_PACKET | RWS | 0x00000000 | packet length limit in bytes (0 = MAX_LEN); reads 0 and ignores writes without CAPS0.MAX_PACKET_RW |
| `0x034` | Q_ATTR | RWS | 0x00000202 | AXI attributes; reads 0 and ignores writes without CAPS0.AXI_ATTR_RW |
| | `[3:0]` Q_CACHE | | | AxCACHE for SQ/CQ/status traffic (reset 0b0010: normal non-cacheable non-bufferable); AWCACHE[0] is forced to 0 on writes |
| | `[6:4]` Q_PROT | | | AxPROT for SQ/CQ/status traffic |
| | `[11:8]` P_CACHE | | | AxCACHE for payload traffic; AWCACHE[0] is forced to 0 on writes (docs/abi.md section 11) |
| | `[14:12]` P_PROT | | | AxPROT for payload traffic |
| | `[19:16]` QOS | | | AxQOS for all traffic of this queue |
| `0x040` | SQ_PRODUCER | RW | 0x00000000 | SQ producer doorbell (32-bit sequence); reads the last accepted value (command) |
| `0x044` | SQ_CONSUMER | RO | 0x00000000 | SQ fetch consumer (32-bit sequence) |
| `0x048` | CQ_PRODUCER | RO | 0x00000000 | CQ producer (32-bit sequence) whose status write has returned its response; may trail the status record (section 5) |
| `0x04C` | CQ_CONSUMER | RW | 0x00000000 | CQ consumer doorbell (32-bit sequence): returns CQ credits (command) |
| `0x050` | IRQ_ARM | WO | 0x00000000 | write the CQ consumer the driver has reached: arms notification; notifies at once if CQ_PRODUCER differs (command) |
| `0x054` | IRQ_STATUS | W1C | 0x00000000 | interrupt causes |
| | `[0]` CQ | | | completion notification (moderation fired while armed) |
| | `[1]` FAULT | | | queue entered FAULT (never moderated) |
| | `[2]` CMD_ERR | | | illegal command ignored |
| | `[3]` STOPPED | | | STOP reached QUIESCENT |
| | `[4]` EVENT | | | non-ownership event (frame dropped/presented); see event counters |
| `0x058` | IRQ_MASK | RW | 0x00000000 | interrupt cause enables, same bit layout as IRQ_STATUS |
| `0x060` | MOD_COUNT | RW | 0x00000001 | notify after this many packets/frames (0 or 1 = every one); applies only if MOD_AGE_US != 0; reads 0 and ignores writes without CAPS0.MODERATION |
| `0x064` | MOD_IDLE_US | RW | 0x00000000 | notify after this many us without a new completion (0 = off); reads 0 and ignores writes without CAPS0.MODERATION |
| `0x068` | MOD_AGE_US | RW | 0x00000000 | notify when the oldest unnotified completion is this old (0 = no moderation: notify every completion); reads 0 and ignores writes without CAPS0.MODERATION |
| `0x080` | CNT_SNAPSHOT | WO | 0x00000000 | write 1 to bit 0: latch all counters of this queue (ignored without CAPS0.COUNTERS) (command) |
<!-- END GENERATED: queue_regs -->

### Counters

<!-- BEGIN GENERATED: counters -->
Snapshot counters, present only with CAPS0.COUNTERS (otherwise they read 0 and CNT_SNAPSHOT is ignored). Each is 64 bits in the map (LO at +0, HI at +4), COUNTER_INFO.COUNTER_BITS of them implemented, read after CNT_SNAPSHOT.

| Offset | Name | Description |
|---|---|---|
| `0x100` | PACKETS | packets/frames completed |
| `0x108` | BYTES | payload bytes moved |
| `0x110` | SQ_FETCHES | SQ entries fetched |
| `0x118` | DROP_NORES | RX packets/frames dropped for lack of buffer or CQ credit |
| `0x120` | BAD_FRAME | entries completed with BAD_FRAME |
| `0x128` | TRUNCATED | entries completed with TRUNCATED |
| `0x130` | FAULTS | faults |
| `0x138` | NOTIFY | completion notifications raised |
| `0x140` | EVENTS | non-ownership events (frame drops, presentations) |
| `0x148` | NORES_CYCLES | RX: core clock cycles (CLK_HZ) a RUNNING queue held or dropped packet input because a packet found no SQ entry or CQ credit at its start (backpressured cycles, and every beat of a packet dropped for it); resynchronisation and truncation tails do not count |
<!-- END GENERATED: counters -->

Every counter of a queue, and its snapshot, reads 0 after an accepted
`RESET` of that queue, after `GLOBAL_CTRL.RESET` and after the core
reset (ABI 0.3). A `RESET` the queue rejects (`CMD_ERR`) and every other
command leave them, so the counts run on across `STOP`, `ENABLE` and
`CONFIGURE`. A snapshot latched before the `RESET` is gone: software
takes a new one, and never combines halves read on either side of a
`RESET`. Clearing the counters does not end resynchronisation
(section 12).

## 8. Rings and ownership

Each queue has a submission queue (SQ), a separate completion queue (CQ)
and a 64-byte hardware-written status record. Ring sizes are powers of two
from 16 to 65,536 entries (the implemented range is advertised in
`RING_INFO`). The SQ base, CQ base and status record are aligned to at
least 64 bytes; software should align them to its cache-maintenance
granule.

- The whole ring is usable; there is no hidden empty slot.
  `occupancy = (producer - consumer) mod 2^32`. It is always in
  `0..entries`. For the CQ the producer is the status record's (the
  latest issued); `CQ_CONSUMER` may briefly lead the `CQ_PRODUCER`
  register (section 5).
- Software owns `SQ_PRODUCER` and `CQ_CONSUMER`. Hardware owns
  `SQ_CONSUMER` and the CQ producer.
- Every sequence restarts at 0 when the queue enters `DISABLED` (an
  accepted `RESET`, or the end of a global reset): `SQ_PRODUCER`,
  `SQ_CONSUMER`, `CQ_PRODUCER` and `CQ_CONSUMER` read 0, and `CONFIGURE`
  and `ENABLE` leave them there. Software restarts its own copies at 0
  with them. The reset does not write the status record in memory, so it
  keeps its old contents until the queue's first status write after
  `ENABLE` (with `CAPS0.EPOCH_ECHO`, a new `EPOCH` tells the two apart).
- `SQ_CONSUMER` (register and status record) is the **fetch** point. It
  does **not** release a buffer. Buffers are released only by the rules in
  section 12.
- Exactly one CQ entry is written per consumed SQ entry, and it is
  retired once. Completions are in SQ order: since `CONFIGURE`, the n-th
  CQ entry reports the n-th SQ entry (`SQ_SEQ` and `CQ_SEQ` advance
  together). A CQ that is full stalls new work. Hardware never overwrites
  an unconsumed CQ entry.

<!-- BEGIN GENERATED: status_record -->
64 bytes. Unlisted bytes are reserved (written 0 by hardware, ignored on read; must be 0 when written by software).

| Offset | Bits | Name | Description |
|---|---|---|---|
| `0x00` | 32 | CQ_PRODUCER | published CQ producer; entries before it are complete and visible |
| `0x04` | 32 | SQ_CONSUMER | SQ fetch consumer (not a buffer-release indication) |
| `0x08` | 32 | EPOCH | queue epoch (0 without CAPS0.EPOCH_ECHO) |
| `0x0C` | 32 | STATE | Q_STATUS snapshot |
<!-- END GENERATED: status_record -->

The status record words are not a single atomic snapshot; each word is
individually valid.

### Shared descriptor hardware

Queues are logically independent. An implementation may share SQ fetch
and validation, descriptor admission and retirement control, CQ record
assembly, and internal storage across TX and RX queues. It may arbitrate
among queues, batch records for a queue, and use block RAM for shared
working storage.
The register map, memory layouts, and driver interface are the same for
shared and dedicated implementations. Sharing requires no capability bit.

- After `SQ_CONSUMER` advances past a submission in the current queue
  lifetime, software may reuse its SQ slot under the normal ring rules.
  Hardware must retain the information needed to execute and complete
  the old submission independently of that slot's contents. The payload
  buffer remains subject to section 12's reclamation rules.
- Each queue keeps its own sequence numbers, ring credits, fault
  boundary, and reset lifetime. Shared storage and engines must associate
  pending work and AXI responses with the queue and lifetime that own
  them. A queue-local `RESET` cannot require another queue to become
  quiescent or discard its pending work. Work from an earlier lifetime
  cannot update the reset queue after it is reused.
- The ordering and notification rules of section 11 and the STOP, fault,
  and reclamation rules of section 12 apply to each queue. Sharing may
  change service latency across queues. Each queue still applies its own
  CQ credits and publishes its own records in order.

## 9. Packet descriptors

### Submission entry

<!-- BEGIN GENERATED: pkt_sq -->
32 bytes, revision 1. Unlisted bytes are reserved (written 0 by hardware, ignored on read; must be 0 when written by software).

| Offset | Bits | Name | Description |
|---|---|---|---|
| `0x00` | 64 | SRC_ADDR | TX: source buffer; RX: must be 0 |
| `0x08` | 64 | DST_ADDR | RX: destination buffer; TX: must be 0 |
| `0x10` | 32 | LENGTH | TX: bytes to send; RX: buffer capacity; 0 is invalid |
| `0x14` | 32 | COOKIE | opaque, returned in the CQ entry |
| `0x18` | 32 | CONTROL | opcode and flags |
| `0x1C` | 32 | METADATA | TX: packet-constant TUSER[15:0], TID[23:16], TDEST[31:24], ignored without CAPS0.TX_METADATA; RX: must be 0 |
<!-- END GENERATED: pkt_sq -->

<!-- BEGIN GENERATED: pkt_sq_control -->
| Bits | Name | Description |
|---|---|---|
| `[3:0]` | OPCODE | opcode (PKT) |
| `[8]` | SOP | TX: first entry of a packet; RX: must be 0 |
| `[9]` | EOP | TX: last entry of a packet; RX: must be 0 |
| `[10]` | NOTIFY | notify on this completion regardless of moderation (if armed) |
| other | reserved | must be 0 (mask `0xFFFFF8F0`); non-zero is DESC_MALFORMED |
<!-- END GENERATED: pkt_sq_control -->

Validation, in order. The first failure decides the error class. A
rejected entry still gets exactly one CQ entry, with `ERROR` set and the
class in `CLASS`, unless an earlier CQ or status write fails (section 12,
publication on `FAULT`). These classes are faults and always halt, even with
`NONHALT`, so that entry is the last one the queue publishes:

1. Reserved `CONTROL` bits, a wrong opcode or `LENGTH = 0` →
   `DESC_MALFORMED`.
2. TX: `DST_ADDR != 0` → `DESC_MALFORMED`. RX: `SRC_ADDR != 0`,
   `METADATA != 0`, `SOP` or `EOP` set, or `LENGTH <= Q_CFG.RX_OFFSET`
   → `DESC_MALFORMED`.
3. `address + LENGTH` beyond the physical address width → `BOUNDS`.
4. `DESC_UNSUPPORTED` for:
   - without `CAPS0.DRE`, an address not aligned to the memory width;
   - without `CAPS0.DRE`, a `LENGTH` that is not a multiple of the memory
     width in a TX entry without `EOP`, or in an RX entry of a queue with
     `RX_POLICY = SPILL`. The data continues in the next buffer, and only
     a DRE build can shift it ([movers.md](movers.md) section 10);
   - a TX `LENGTH` above `MAX_LEN`. For RX, `LENGTH` is the buffer
     **capacity**; a buffer larger than `MAX_LEN` is legal.
5. TX gather: a packet is one or more entries from `SOP` to `EOP`.
   - Without `CAPS0.TX_GATHER`, every entry must carry both flags
     (`DESC_UNSUPPORTED`).
   - A continuation without an open packet, or `SOP` inside an open
     packet, is `DESC_MALFORMED`.
   - With `CAPS0.TX_METADATA`, `METADATA` is packet-constant: every
     segment must repeat the `SOP` entry's value (`DESC_MALFORMED`).
   - More segments than `min(QUEUE_INFO.MAX_GATHER, SQ entries, CQ
     entries)`, or a total above `min(MAX_LEN, MAX_PACKET)`, is
     `DESC_UNSUPPORTED`. The CQ size bounds the count because a packet
     reserves one CQ slot per segment before its payload is read (TX
     packet admission, below). The SQ size is a portability bound: it
     lets an implementation keep a packet's SQ slots until the packet
     completes. This one does not: `SQ_CONSUMER` advances as each
     segment is fetched, and hardware keeps the fetched segments itself. A segment without
     `EOP` that reaches the limit is itself `DESC_UNSUPPORTED`, so a
     rejected packet (its `ABORTED` segments plus the `ERROR` one) never
     needs more CQ entries than the limit either.

**TX packet admission.** A doorbell may end inside a packet. Hardware
fetches segments as they are published, but reads a packet's payload only
after it has fetched and validated the `EOP` entry
([movers.md](movers.md) section 4) and reserved one CQ slot per segment,
so a packet never waits for CQ space after its payload is read. Packets
of a queue are admitted, and reserve their slots, strictly in SQ order: a
packet that does not fit stalls every younger one, so a younger packet
never takes slots an older one waits for. Since a packet needs at most
the CQ size (rule 5), the oldest packet is admitted once software has
consumed enough entries. It puts
the packet on the stream only after reading the whole packet into its
store-and-forward buffer, when one is built. A packet whose `EOP` is never published is never read or
transmitted. On STOP, its fetched segments complete
with `ABORTED`, and the packet is over: hardware forgets it when the
queue reaches `QUIESCENT`. After `ENABLE`, its remaining segments are
continuations without an open packet (rule 5, `DESC_MALFORMED`) and
fault the queue. Since `SQ_PRODUCER` cannot move back, software that
stopped a queue with the rest of a packet already published uses `RESET`
rather than `ENABLE`; otherwise it does not publish the rest, and
resubmits the packet from a new `SOP` entry if it still wants it sent. If one segment of a packet is rejected, the packet is not
transmitted. The segments before it complete with `ABORTED`, the rejected
one completes with `ERROR` and its class, and the queue enters `FAULT`.

**TX completion.** The CQ entries of a packet are written after the
packet has left the stream, and one status-record update publishes them
together. In each TX CQ entry, `SOF` copies the entry's `SOP` and `EOF`
copies its `EOP`. `PACKET_BYTES` is valid only in the `EOF` entry.

### Completion entry

<!-- BEGIN GENERATED: pkt_cq -->
32 bytes, revision 1. Unlisted bytes are reserved (written 0 by hardware, ignored on read; must be 0 when written by software).

| Offset | Bits | Name | Description |
|---|---|---|---|
| `0x00` | 32 | COOKIE | from the SQ entry |
| `0x04` | 32 | SQ_SEQ | sequence of the consumed SQ entry |
| `0x08` | 32 | ACTUAL_BYTES | bytes read from / stored to this buffer; on an RX entry with ERROR, bytes taken from the stream for it |
| `0x0C` | 32 | PACKET_BYTES | at EOF: bytes of the packet seen on the stream (saturating), else 0 |
| `0x10` | 32 | METADATA | RX: captured packet-constant sidebands; TX: 0 |
| `0x14` | 32 | EPOCH | queue epoch (0 without CAPS0.EPOCH_ECHO) |
| `0x18` | 32 | STATUS | flags and error class |
| `0x1C` | 32 | CQ_SEQ | sequence of this CQ entry |
<!-- END GENERATED: pkt_cq -->

<!-- BEGIN GENERATED: cq_status -->
| Bits | Name | Description |
|---|---|---|
| `[0]` | SOF | packet: first buffer of a packet (TX: copy of the entry's SOP) |
| `[1]` | EOF | packet: last buffer of a packet (TX: copy of the entry's EOP; 1 for single-buffer RX) |
| `[2]` | BAD_FRAME | stream error flag seen; drop the packet |
| `[3]` | TRUNCATED | packet tail discarded |
| `[4]` | ABORTED | retired by STOP or FAULT |
| `[5]` | ERROR | an error affected this entry: a fault-class error (NONHALT, or the last entry before FAULT), or a frame aborted for FRAMING or OVERFLOW while the queue stays RUNNING; CLASS holds the class |
| `[6]` | FID | frame: field id sampled at SOF |
| `[15:8]` | CLASS | error class code |
<!-- END GENERATED: cq_status -->

`BAD_FRAME` (the stream's error flag, e.g. emacZero `m_axis_terror`) and
`TRUNCATED` are packet results, not faults. Software drops the packet. On
truncation, `ACTUAL_BYTES` is what was stored (what was taken, on an entry
with `ERROR`; below) and `PACKET_BYTES` is what the stream carried
(saturating). After a truncation, the rest of the
packet is discarded up to its `TLAST`.

On an RX entry with `ERROR` set (a payload write error, or an address
window violation, which writes nothing), `ACTUAL_BYTES` counts the bytes
taken from the stream for that buffer, not bytes known to be in memory.
The buffer contents are undefined.

An RX packet with no bytes (a `TLAST` beat with no valid bytes, not
preceded by data) completes one entry with `ACTUAL_BYTES = 0`,
`PACKET_BYTES = 0`, and `SOF`, `EOF` and `BAD_FRAME` set.

**RX offset** (`Q_CFG.RX_OFFSET`, needs `CAPS0.RX_OFFSET`). Hardware
writes `RX_OFFSET` zero bytes at the start of the first buffer of every
packet, so the packet's first byte lands at `DST_ADDR + RX_OFFSET`. With
an offset of 2, an Ethernet packet's IP header is word-aligned
(`NET_IP_ALIGN`), and an aligned-only build gets this without a byte
shifter: the buffer address stays aligned and the zero bytes are part of
the write. The offset must be a multiple of the packet stream width
(`BUS_INFO.ST_BYTES_LOG2`) and less than the payload width
(`BUS_INFO.MM_BYTES_LOG2`), otherwise `CONFIGURE` is illegal. It only
fixes alignment inside a word; software adds whole words of headroom
through `DST_ADDR`. `CAPS0.RX_OFFSET` is set only by builds with an 8- or
16-bit packet stream and a payload width of at least 32 bits, so an
offset of 2 is legal wherever it is set. A build with a wider stream gets
the same alignment from `CAPS0.DRE`, by posting buffers at an address 2
bytes past a word boundary.

- `ACTUAL_BYTES` and `PACKET_BYTES` count packet bytes only, never the
  offset. A packet fits its first buffer if `RX_OFFSET + packet bytes <=
  LENGTH`; otherwise it is truncated or, with `RX_POLICY = SPILL`,
  continues in the next buffers, which carry no offset. `MAX_PACKET` and
  `MAX_LEN` limit packet bytes only.
- An RX entry with `LENGTH <= RX_OFFSET` is `DESC_MALFORMED`.
- A packet with no bytes still gets its offset bytes written; its entry
  is completed as above, with `ACTUAL_BYTES = 0`.
- An entry retired by STOP or a fault before its packet's first beat was
  taken from the stream has no offset bytes written and `ACTUAL_BYTES =
  0`. Once that beat is taken, all the offset bytes are counted with it,
  and written unless the entry has `ERROR`.

## 10. Frame descriptors

### Submission entry

<!-- BEGIN GENERATED: frame_sq -->
128 bytes, revision 1. Unlisted bytes are reserved (written 0 by hardware, ignored on read; must be 0 when written by software).

| Offset | Bits | Name | Description |
|---|---|---|---|
| `0x00` | 32 | COOKIE | opaque, returned in the CQ entry |
| `0x04` | 32 | CONTROL | OPCODE[3:0] = FRAME, NOTIFY[10]; others reserved |
| `0x08` | 32 | FORMAT | FORMAT[15:0] format code, PLANES[23:16] plane count |
| `0x0C` | 32 | FLAGS | reserved, must be 0 |
| `0x10` | 64 | EXT_PTR | versioned extension (page lists); must be 0 without CAPS0.PAGE_LIST |
| `0x18` | 64 | RSVD0 | reserved, must be 0 |
| `0x20` | 64 | P0_BASE | plane DMA address |
| `0x28` | 64 | P0_CAPACITY | plane buffer size in bytes; span must fit |
| `0x30` | 32 | P0_LINE_BYTES | bytes per line |
| `0x34` | 32 | P0_LINES | number of lines |
| `0x38` | 32 | P0_STRIDE | bytes between line starts, >= LINE_BYTES |
| `0x3C` | 32 | P0_RSVD | reserved, must be 0 |
| `0x40` | 64 | P1_BASE | plane DMA address |
| `0x48` | 64 | P1_CAPACITY | plane buffer size in bytes; span must fit |
| `0x50` | 32 | P1_LINE_BYTES | bytes per line |
| `0x54` | 32 | P1_LINES | number of lines |
| `0x58` | 32 | P1_STRIDE | bytes between line starts, >= LINE_BYTES |
| `0x5C` | 32 | P1_RSVD | reserved, must be 0 |
| `0x60` | 64 | P2_BASE | plane DMA address |
| `0x68` | 64 | P2_CAPACITY | plane buffer size in bytes; span must fit |
| `0x70` | 32 | P2_LINE_BYTES | bytes per line |
| `0x74` | 32 | P2_LINES | number of lines |
| `0x78` | 32 | P2_STRIDE | bytes between line starts, >= LINE_BYTES |
| `0x7C` | 32 | P2_RSVD | reserved, must be 0 |
<!-- END GENERATED: frame_sq -->

Plane rules. These are checked in this order:

1. Encoding (`DESC_MALFORMED` on any build):
   - The plane count must match the format (`planes` column in section 3).
   - Unused planes are all-zero.
   - `LINES > 0`, `LINE_BYTES > 0` and `STRIDE >= LINE_BYTES` are
     required.
   - `LINE_BYTES` of every plane is a multiple of the format's `unit`
     (whole pixels, or whole pixel pairs for 4:2:2).
   - Two-plane formats: the chroma plane has the luma `LINE_BYTES`, the
     luma `LINES` is a multiple of `vsub`, and chroma `LINES` = luma
     `LINES / vsub`. Odd heights in 4:2:0 are not supported.
   - The span `(LINES - 1) * STRIDE + LINE_BYTES` must be `<= CAPACITY`.
     With 32-bit fields the span is at most `(2^32 - 1)^2`, so a 64-bit
     computation cannot overflow.
2. Build support: a format whose bit is clear in `FORMATS`, `LINE_BYTES`
   above `FRAME_MAX_LINE_BYTES` or `LINES` above `FRAME_MAX_LINES` is
   `DESC_UNSUPPORTED`. So is a base or stride not aligned to the memory
   width without `CAPS0.DRE`, or a non-zero `EXT_PTR` without
   `CAPS0.PAGE_LIST`.
3. Bounds: the bytes actually accessed, `BASE .. BASE + span - 1`, must fit
   the payload address width (`BOUNDS`). `CAPACITY` is the software
   buffer size and is not itself bounds-checked.

### Completion entry

<!-- BEGIN GENERATED: frame_cq -->
128 bytes, revision 1. Unlisted bytes are reserved (written 0 by hardware, ignored on read; must be 0 when written by software).

| Offset | Bits | Name | Description |
|---|---|---|---|
| `0x00` | 32 | COOKIE | from the SQ entry |
| `0x04` | 32 | SQ_SEQ | sequence of the consumed SQ entry |
| `0x08` | 32 | FRAME_SEQ | input frame sequence (counts dropped frames too) |
| `0x0C` | 32 | STATUS | flags and error class (cq_status) |
| `0x10` | 64 | TIMESTAMP | SOF timestamp (TS_FREQ units) |
| `0x18` | 32 | FIRST_ERR_LINE | line of the first error, 0xFFFFFFFF if none |
| `0x1C` | 32 | EPOCH | queue epoch (0 without CAPS0.EPOCH_ECHO) |
| `0x20` | 64 | P0_BYTES | plane 0 bytes moved (a plane span can reach (2^32-1)^2 bytes) |
| `0x28` | 64 | P1_BYTES | plane 1 bytes moved |
| `0x30` | 64 | P2_BYTES | plane 2 bytes moved |
| `0x38` | 32 | P0_LINES | plane 0 lines moved |
| `0x3C` | 32 | P1_LINES | plane 1 lines moved |
| `0x40` | 32 | P2_LINES | plane 2 lines moved |
| `0x44` | 32 | DROPS | frames dropped since the previous frame CQ entry (saturating) |
| `0x7C` | 32 | CQ_SEQ | sequence of this CQ entry (0x48..0x7B reserved) |
<!-- END GENERATED: frame_cq -->

A frame aborted without a fault (an unexpected start of frame, a missing
or misplaced end of line, or an input overflow) completes with `ERROR` set
and `CLASS` = `FRAMING` or `OVERFLOW`, and the queue stays `RUNNING`
([movers.md](movers.md) section 9, frame abort). `FIRST_ERR_LINE` gives
the first line in error. On a `FRAME_WR` entry with `ERROR`, the plane
byte and line counts count what was taken from the stream, as for RX
packets (section 9), and the frame contents are undefined. A `FRAME_RD`
entry counts what was read and sent to the stream; bytes whose read
failed or was refused by a window are sent too, marked `ERR`
([movers.md](movers.md) sections 4 and 8), so they are counted.

## 11. Publication order and notification

Hardware publishes in this order. Each step is **issued** only after the
previous step's write responses have been received:

1. Payload writes for the entry.
2. The CQ entry.
3. The status record `CQ_PRODUCER` covering it. It never moves backwards.
4. The `CQ` interrupt.

The other interrupt causes (`FAULT`, `CMD_ERR`, `STOPPED`, `EVENT`) are
not part of this order and carry no publication or ownership guarantee
(see notification below and section 12).

**Visibility.** A write response marks visibility only if the response
comes from a point the CPU reads from. The ABI guarantees this as
follows:

- Payload, CQ and status writes are always issued **non-bufferable**:
  hardware forces `AWCACHE[0] = 0` whatever `Q_ATTR` says. AXI requires
  the response to a non-bufferable write to come from the final
  destination. A bufferable write could be acknowledged by an
  intermediate buffer before it is visible. Reads use `Q_ATTR` unchanged.
  Without `CAPS0.AXI_ATTR_RW` the attributes are fixed at the `Q_ATTR`
  reset value (section 4), so the reset-attribute rules below apply.
- With the reset attributes (`0b0010`, normal non-cacheable
  non-bufferable) the order above is a visibility order on any AXI
  interconnect. Software must then treat DMA memory as non-coherent and
  do the cache maintenance below.
- Cacheable write attributes (`AWCACHE[3:2] != 0`) are allowed only on a
  port whose responses come from the CPU's point of coherency (an
  I/O-coherent port, such as ACE-Lite). Software chooses them only on
  such a platform, and may then skip cache maintenance. Hardware cannot
  detect a misconfiguration. A port or interconnect that acknowledges
  non-bufferable writes early is not supported.

**CPU side, submitting:**

1. Fill the payload and the SQ entries.
2. Clean (write back) them from the data cache.
3. Release barrier.
4. Write the doorbell.

**CPU side, completing (polling or after an interrupt):**

1. Invalidate the status record's cache line, then read `CQ_PRODUCER`.
   Without the invalidate, a cacheable status mapping can return a stale
   producer forever. Alternatively, map the status record uncached.
2. Acquire barrier.
3. Invalidate the CQ entries up to that producer, then read them.
4. Invalidate each completed RX payload buffer before reading it.

On coherent memory the invalidates are not needed, but the barriers still
are.

**Interrupt causes** (`IRQ_STATUS`, enabled by `IRQ_MASK`):

- **`CQ` is the only armed cause.** `IRQ_ARM` carries the CQ consumer
  value software expects. `CQ` is raised only while armed, and only when
  the published CQ producer (the `CQ_PRODUCER` register) differs from the
  armed value. If it already differs when `IRQ_ARM` is written, it is
  raised immediately. An armed value ahead of the register but within the
  latest status write issued (a producer software read in memory before
  the response returned) does not differ: `CQ` waits for the producer to
  move past it. Each arm
  produces at most one `CQ` interrupt. Moderation (`MOD_COUNT`,
  `MOD_IDLE_US`, `MOD_AGE_US`, in 1 µs units; `CAPS0.MODERATION`) may
  delay a `CQ` notification. It never drops one.
- **`FAULT`, `CMD_ERR`, `STOPPED` and `EVENT` do not depend on arming or
  on the CQ producer.** Each is set by its event and raises the interrupt
  when its `IRQ_MASK` bit is set. These causes are never moderated. A
  fault with no CQ progress (e.g. a failed SQ fetch) therefore still
  interrupts.

**Interrupt routing.** The full core exposes `QUEUE_INFO.NUM_VECTORS`
level outputs on `irq_vector`. A vector is high when
`GLOBAL_CTRL.IRQ_EN` is set and at least one queue routed to it has an
enabled pending cause. The scalar `irq` is the aggregate of these
outputs. `IRQ_PENDING` always reports the queue bitmap independently of
routing and the global enable.

With `CAPS0.IRQ_ROUTING`, `IRQ_ROUTE0/1` assign each queue to one vector.
Writes observe the byte strobes. Each selector at or above
`NUM_VECTORS` is ignored independently. Fields for absent queues read
zero and ignore writes. A route change moves an asserted level without
acknowledging its cause. Hardware reset sets every route to vector zero.
`GLOBAL_CTRL.RESET` preserves the routes. With the capability absent,
the route registers read zero and ignore writes, and every queue uses
vector zero.

## 12. Queue states, faults and buffer reclamation

| From | Command / event | To |
|---|---|---|
| DISABLED | CONFIGURE (config valid) | CONFIGURED |
| CONFIGURED, QUIESCENT | ENABLE | RUNNING |
| RUNNING | STOP | STOPPING |
| STOPPING | memory quiescent, and (output queues only) stream at a boundary | QUIESCENT (raises STOPPED) |
| CONFIGURED, QUIESCENT | RESET | DISABLED |
| FAULT | RESET, only once memory-quiescent | DISABLED |
| RUNNING, STOPPING | fault-class error | FAULT (raises FAULT) |
| CONFIGURED, QUIESCENT | illegal doorbell advance (`SEQ_ILLEGAL`) | FAULT (raises FAULT) |

No other fault can occur in `CONFIGURED` or `QUIESCENT`, because the
queue has no AXI work there, and none in `DISABLED`, where doorbells are
ignored. A queue that faults from `CONFIGURED` or `QUIESCENT` owes no
publication and is memory-quiescent at once, so `RESET` is accepted
immediately. Any other command is illegal, including a repeated STOP. It sets
`CMD_ERR` and changes nothing. A reset never abandons AXI obligations:
accepted transactions finish, and the queue keeps tracking them until it
is memory-quiescent.

### Publication on FAULT

When a queue enters `FAULT`, the CQ stays contiguous and in SQ order:

- **Owed:** the CQ entries of the faulting SQ entry and of every older
  one, and the status update that publishes them. They are owed from the
  moment of the fault, before they complete, and the queue is not
  memory-quiescent until they are published. An older entry that had not
  completed:
  - finishes if its packet or frame is already on an output stream: the
    reads that finish it are still issued, and the entry reports its own
    result, payload errors under `NONHALT` included. A `FRAME_RD` queue
    stops repeating at the end of that frame, and the held buffer's entry
    is published only after its reads have retired;
  - completes with `ABORTED`, plus `TRUNCATED` if it held data, if it was
    in progress on an input stream, as on STOP;
  - completes with `ABORTED` if it had not started; no payload work is
    issued for it, but work already issued finishes.

  These writes wait for CQ space like any entry, so software keeps
  consuming the CQ until `MEM_QUIESCENT`. A fault without an SQ entry
  (`SEQ_ILLEGAL`, `AXI_RD_SQ`, `WATCHDOG`) owes only the completed
  entries that directly follow the last published one, with no gap.
  Completed entries after the first unfinished one are cancelled like
  younger work, because publishing them would leave a hole in the CQ.
- **The first fault decides.** The boundary is fixed when the queue
  enters `FAULT`. A later fault of the same queue (an accepted
  transaction failing afterwards, say) moves nothing, leaves
  `Q_STATUS.FAULT_CLASS` as the first fault set it, and raises no new
  `FAULT` notification. An owed entry that it affects still reports the
  error in its own CQ entry.
- **Fault record** (`CAPS0.FAULT_DETAIL`; without it the registers
  read 0). `FAULT_INFO`, `FAULT_SEQ` and `FAULT_ADDR_LO`/`HI` are one
  diagnostic record for the whole core, separate from each queue's state:
  every fault of any queue, first or later, is recorded if `VALID` is
  clear and otherwise sets `OVERFLOW`. Writing 1 to `VALID` re-arms the
  record and leaves `OVERFLOW` until it is written 1 too; the recorded
  fields keep their values until the next fault is recorded. The record
  may therefore describe another queue, or a later fault after software
  cleared it. Recovery
  never depends on it. `FAULT_ADDR` is the first failing byte of a failed
  AXI access (the access's address plus the offset of the failing burst;
  the access's address for an address-window violation), the SQ slot of
  a rejected descriptor (`DESC_MALFORMED`, `DESC_UNSUPPORTED`, `BOUNDS`
  from validation), and 0 for `SEQ_ILLEGAL` and `WATCHDOG`. `SNAPSHOT`
  latches it, so `FAULT_ADDR_LO`/`HI` read the address as of the last
  `SNAPSHOT` (0 before the first).
- **Cancelled:** everything younger than the faulting entry: no CQ entry,
  no payload work, no SQ fetch. Cancelled work is never issued later,
  even after `RESET` and `ENABLE`; its entries are reclaimed by rule (b)
  below.
- **Failed publication:** if a CQ or status write fails, nothing more is
  written for the queue, and no later fault restarts it. The failed write
  is a fault (`AXI_WR_CQ` or `AXI_WR_STATUS`), and the entries still
  unpublished (the faulting one included) are reclaimed by rule (b).
- A started `JOIN` chain is always finished ([movers.md](movers.md)
  sections 4 and 9).
- **Notification.** The `FAULT` interrupt is out of band. It is raised
  when the queue enters `FAULT`, once its own `Q_STATUS` shows `FAULT`
  and `FAULT_CLASS`, without waiting for the owed CQ writes. It says
  nothing about publication or buffer ownership: software keeps
  consuming the CQ until `MEM_QUIESCENT`, then issues `RESET`; published
  entries are back with software and the rest are reclaimed by rule (b).
  Only the `CQ` interrupt follows the status write (section 11).
- **Global reset.** If software cannot consume the CQ, `GLOBAL_CTRL.RESET`
  cancels the owed publication with all other unissued work; accepted
  transactions and started chains still finish, and output streams
  are reset and discarded so a stalled sink cannot hold the reset
  ([movers.md](movers.md) section 9). Once `RESET_BUSY` clears, every queue is `DISABLED` and
  rule (b) below applies to it.

### Stream boundaries on STOP, FAULT and RESET

- **Output queues** (`PKT_TX`, `FRAME_RD`) finish the packet or frame that
  is already on the stream before `QUIESCENT`. With TX store-and-forward,
  the stream never starts a packet it cannot finish. A sink that stops
  accepting data is caught by the watchdog (with `CAPS0.WATCHDOG`).
  Without it the queue stays `RUNNING` or `STOPPING`, where queue `RESET`
  is illegal: software that detects the stall recovers with
  `GLOBAL_CTRL.RESET`, which also resets the stream interfaces.
- **Input queues** (`PKT_RX`, `FRAME_WR`) do not wait for `TLAST` or the
  end of a frame. STOP retires the entry in progress with `ABORTED`, with
  `TRUNCATED` too if it held data, and the queue reaches `QUIESCENT` once
  memory-quiescent. A source that never sends `TLAST` therefore cannot
  block STOP.
- **Resynchronisation:** if STOP or a fault leaves the input stream inside
  a packet or frame, the queue discards input up to the next `TLAST` (or
  the next start of frame). This state survives `RESET` and `ENABLE`, so
  the tail of an old packet never becomes the start of a new one. Only the
  boundary itself, or `GLOBAL_CTRL.RESET` (which also resets the stream
  interfaces), clears it; `Q_STATUS.RESYNC` shows it. A `RUNNING` queue
  always accepts and drops the discarded tail, whatever `Q_CFG.DRAIN`
  says, because a source held inside a packet could otherwise never reach
  the boundary. In other states a `PKT_RX` queue follows `Q_CFG.DRAIN`
  (accept and drop) or applies backpressure. A `FRAME_WR` queue always
  accepts and drops, because a video source cannot be backpressured. The
  tail of a truncated packet follows the same rule.
- **Watchdog** (`CAPS0.WATCHDOG`, `WATCHDOG_US`, 0 = off): a queue that is `RUNNING` or
  `STOPPING` faults with `WATCHDOG` if, for the whole limit, it has work
  in hand and completes no entry, sees no stream boundary and retires no
  AXI transaction. Work in hand is anything the queue must still finish:
  posted entries of an output queue, a packet or frame an input queue
  has started taking, an owed CQ entry or status update, or an AXI
  command issued or owed. Posted buffers of an input queue waiting for
  data are not work, so an idle queue never faults (clarified
  2026-11-06; the register is unchanged). Discarded stream beats are not
  progress, so an endless packet without `TLAST` faults instead of
  draining forever. The watchdog reports a stuck peer; it does not
  cancel AXI transactions.

### Buffer reclamation

A buffer referenced by an SQ entry may be reused only when one of these
holds:

- **(a)** its CQ entry has been published. This is irrevocable and holds
  in every state, `FAULT` included.
- **(b)** the queue is `DISABLED` after an accepted `RESET`, or after a
  `GLOBAL_CTRL.RESET` whose `RESET_BUSY` has cleared. RESET
  requires memory quiescence and cancels every entry without a published
  CQ entry. Software accounts for those entries itself (they get no CQ
  entry).

Nothing else releases a buffer:

- In `QUIESCENT`, published but unfetched entries still belong to
  hardware, because `ENABLE` resumes fetching them.
- In `FAULT`, entries without a published CQ entry stay owned until
  `RESET` is accepted.
- An epoch change alone never makes a buffer reusable.

The outstanding entries that (b) cancels are those published but
unfetched, fetched but unstarted, partly transferred, completed but
unpublished, or lost behind a failed CQ or status write.
