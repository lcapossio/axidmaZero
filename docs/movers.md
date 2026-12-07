<!--
axidmaZero - internal mover command contract
Author: Leonardo Capossio - bard0 design - hello@bard0.com
Copyright (c) 2026 Leonardo Capossio
SPDX-License-Identifier: Apache-2.0
-->

# axidmaZero internal mover contract (frozen, ABI 0.2)

This document is the normative contract between the **frontends** (queue
engine, packet scheduler, frame scheduler) and the **backend movers** (the
AXI4 read mover and the AXI4 write mover). The architecture
([architecture.md](architecture.md) section 4) puts the split here: a
frontend turns descriptors into commands; a mover moves bytes and never
sees a descriptor format.

The interface is internal. Software never sees it, so it is not part of the
software ABI ([abi.md](abi.md)) and it has no C header. It is frozen with
the ABI anyway, because every channel type and every verification model
depends on it. It was frozen with ABI 0.2 on 2026-10-31; a change needs
the same review and version rule as the ABI (abi.md, freeze).

The **numbers** come from
[`abi/axidmazero_mover.toml`](../abi/axidmazero_mover.toml). The tables
between `BEGIN GENERATED` / `END GENERATED` markers are produced by
`python scripts/gen_abi.py`, which also writes the Verilog constants in
`build/gen/axidmazero_mover.vh`. The **semantics** below are hand-written.
`model/axidmazero_model/mover.py` is their executable form and
`tests/model/test_mover.py` holds the conformance checks.

## Index

1. [Interfaces](#1-interfaces)
2. [Command](#2-command)
3. [Data beats](#3-data-beats)
4. [Read mover](#4-read-mover)
5. [Write mover](#5-write-mover)
6. [Burst planning and AXI rules](#6-burst-planning-and-axi-rules)
7. [Results, retirement and ordering](#7-results-retirement-and-ordering)
8. [Address windows](#8-address-windows)
9. [Flush, stop, abort and reset](#9-flush-stop-abort-and-reset)
10. [Build profiles and frontend obligations](#10-build-profiles-and-frontend-obligations)
11. [Stream adapters](#11-stream-adapters)
12. [Tags](#12-tags)

## 1. Interfaces

Each mover has:

- a **command** input (valid/ready, one command word per handshake);
- a **result** output (valid/ready, one result word per command);
- **data ports**, selected by `CMD.PORT` and `CMD.QUEUE`. The read mover
  drives output beats to them; the write mover consumes source beats from
  them. A data port is `DW` bits wide, where `DW` is the mover's AXI data
  width (32..512);
- a **flush** input per queue (write mover only, section 9);
- a **drop report** output on each write-side `STREAM` port, toward the
  frontend (section 5);
- one AXI4 master (read channels or write channels).

A mover instance can serve one queue or several. Sharing one instance
between queues or channels is an implementation choice
(architecture.md section 4); section 10 lists what sharing costs.

<!-- BEGIN GENERATED: mv_meta -->
| Constant | Value | Meaning |
|---|---|---|
| rev | 1 | contract revision |
| max_cmds | 128 | upper bound on outstanding commands per mover |
<!-- END GENERATED: mv_meta -->

## 2. Command

<!-- BEGIN GENERATED: mv_cmd -->
Command word, frontend to mover (valid/ready). 160 bits; unlisted bits are 0.

| Bits | Name | Description |
|---|---|---|
| `[1:0]` | OP | op enum |
| `[3:2]` | PORT | port enum |
| `[4]` | CLASS | class enum |
| `[5]` | OVERFETCH | read MOVE: whole bus words around the range may be read (plain-RAM regions only); otherwise 0 |
| `[6]` | JOIN | read MOVE: the next command's bytes continue this command's beats (no END here); otherwise 0 |
| `[7]` | TRUNC | write MOVE on STREAM: if LEN ends inside a segment, the port drops the rest of it; otherwise 0 |
| `[11:8]` | QUEUE | queue index (selects the stream port and the flush input) |
| `[15:12]` | GEN | queue reset generation, modulo 16 (a consistency check, not the ABI epoch) |
| `[39:16]` | TAG | opaque frontend tag, echoed on read data beats and in the result |
| `[43:40]` | CACHE | AxCACHE (the write mover forces AWCACHE[0] = 0) |
| `[46:44]` | PROT | AxPROT |
| `[51:48]` | QOS | AxQOS |
| `[95:64]` | LEN | bytes, at least 1 (write MOVE: at most) |
| `[159:96]` | ADDR | first byte address |
<!-- END GENERATED: mv_cmd -->

<!-- BEGIN GENERATED: mv_enums -->
#### op

Command operation (CMD.OP).

| Value | Name | Description |
|---|---|---|
| `0x00` | INVALID | never issued; a mover that receives it raises an internal error |
| `0x01` | MOVE | read mover: memory to PORT; write mover: PORT to memory |

#### port

Data port of a command (CMD.PORT).

| Value | Name | Description |
|---|---|---|
| `0x00` | STREAM | the stream adapter of the command's queue (payload) |
| `0x01` | CONTROL | the queue engine (SQ entries in; CQ entries and status records out) |
| `0x02` | MEM | reserved for memory-to-memory (CAPS0.MM2MM); not issued in ABI 1.0 |

#### class

Traffic class (CMD.CLASS): the address-window class, and the master in split topologies.

| Value | Name | Description |
|---|---|---|
| `0x00` | PAYLOAD | payload buffers and frame planes |
| `0x01` | QUEUE | SQ, CQ and status record |

#### resp

AXI response (RESULT.RESP): the first non-OKAY response of the command, else OKAY.

| Value | Name | Description |
|---|---|---|
| `0x00` | OKAY | every response was OKAY (EXOKAY is never requested) |
| `0x02` | SLVERR | a burst returned SLVERR |
| `0x03` | DECERR | a burst returned DECERR |
<!-- END GENERATED: mv_enums -->

Legal commands:

| Mover | OP | PORT | LEN | OVERFETCH | JOIN | TRUNC |
|---|---|---|---|---|---|---|
| read | MOVE | STREAM or CONTROL | >= 1 | 0 or 1 | 0 or 1 | 0 |
| write | MOVE | STREAM | >= 1 (a maximum) | 0 | 0 | 0 or 1 |
| write | MOVE | CONTROL | >= 1 (a maximum) | 0 | 0 | 0 |

Frontends never issue anything else. A command outside this table is a
design error: the model rejects it and the RTL asserts in simulation.
Frontends also guarantee that `ADDR + LEN` fits the master's address width
(abi.md section 9, rule 3), so a mover never wraps an address.

`QUEUE`, `GEN` and `TAG` pass through to the result unchanged; read data
beats also carry `TAG`. A mover never interprets `TAG`.

## 3. Data beats

<!-- BEGIN GENERATED: mv_beat -->
Sideband of a data beat on a mover port, beside DATA[DW-1:0] (valid/ready). 40 bits; unlisted bits are 0.

| Bits | Name | Description |
|---|---|---|
| `[6:0]` | NBYTES | valid bytes, starting at byte lane 0; DW/8 except on END beats; 0 only on an empty END beat |
| `[7]` | END | read output: last beat of the command; write source: last beat of a segment (TLAST, end of line) |
| `[8]` | ERR | read output: beat of a failed burst or window violation; write source: input error (e.g. emacZero terror) |
| `[39:16]` | TAG | read output: CMD.TAG; write source: 0 |
<!-- END GENERATED: mv_beat -->

Beats are **dense**: valid bytes start at byte lane 0, and every beat
except an `END` beat is full (`NBYTES = DW/8`). Only an `END` beat may be
partial. The only beat with `NBYTES = 0` is an empty `END` beat, which
marks a segment that has no bytes at all.

The movers never produce or need `TLAST`. Packet and line boundaries reach
the stream through `END` and `TAG`, and the stream adapter turns them into
`TLAST` (section 11). This keeps the movers free of Ethernet-only
assumptions; frame lines and packets use the same movers.

## 4. Read mover

A read `MOVE` delivers **exactly `LEN` bytes** to its port, in address
order, as dense beats. The last beat carries `END`, unless `JOIN` is set.

- **Errors do not shorten the data.** A beat that holds any byte of a
  transfer that returned `SLVERR` or `DECERR` carries `ERR`, and its data
  is undefined. The beat count does not change. TX store-and-forward
  relies on this: it drops the packet before any byte reaches the MAC
  (architecture.md section 9).
- **`JOIN`** chains commands into one beat stream. The first byte of the
  next command on the same port follows the last byte of this one in the
  same beat, and no `END` marks the joint. The packet scheduler sets
  `JOIN` on every segment of a gathered packet except the `EOP` segment,
  so the stream adapter sees one dense packet. A beat carries the `TAG` of
  the command that holds its first byte, so the beat that ends a chain may
  carry an earlier segment's `TAG`; only `END` marks the end of a chain.
  Every command of a chain still gets its own result (section 7).
- **Chains are issued whole.** A frontend issues the first command of a
  chain only when it can issue every command up to the one without
  `JOIN`, and those commands are consecutive among the commands for that
  port. The mover therefore never waits for an outside event to close a
  chain, and a chain always ends. The packet scheduler meets this by
  reading a packet only after it has fetched and validated the packet's
  `EOP` entry (abi.md section 9): a packet that STOP or a rejected segment
  cuts short is never read.
- **An open chain is owed work.** Once the first command of a chain is
  issued, the rest of the chain is owed: the frontend issues it even if
  the queue moves to `STOPPING` or `FAULT`. The queue is not
  memory-quiescent while a chain is open (section 9), even when every
  issued command has its result back, so a queue `RESET` never leaves
  half a chain for the next generation to close.
- **`OVERFETCH`** lets the mover read whole `DW` words around the range
  (section 6), provided those words fit an address window (section 8);
  otherwise it reads as if `OVERFETCH` were 0. The extra bytes are dropped
  inside the mover; the port sees only the `LEN` bytes. Frontends set it
  only for regions software declared as plain RAM. It is 0 by default and
  never set for queue traffic.
- A read `MOVE` that violates the address windows issues no AXI
  transaction. It still delivers `LEN` bytes, all marked `ERR` (section 8).

## 5. Write mover

A write `MOVE` consumes source bytes from its port and writes them from
`ADDR` upward. It ends at the first of:

1. `LEN` bytes consumed;
2. the end of a beat that carries `END`;
3. the queue's flush input (section 9).

`RESULT.BYTES` is the number of bytes consumed. `RESULT.END` is set when
the command consumed the last byte of an `END` beat, or an empty `END`
beat. A command that stops at `LEN` inside an `END` beat leaves `END`
clear; the command that takes the rest of that beat reports it (with
`TRUNC`, the drop report covers it instead).

- **Source bytes are continuous across commands.** When a `MOVE` ends at
  `LEN` in the middle of a beat, the rest of that beat goes to the next
  command for the same port. This is how RX spill continues a packet in
  the next buffer. The two exceptions are a `TRUNC` drop and a flush
  (section 9), after which the next command starts at a segment boundary.
- **Exact capacity.** A packet of exactly `LEN` bytes ends the command
  with `END` set and `BYTES = LEN`, so it never needs another buffer
  (architecture.md section 8).
- **An empty `END` beat** (a segment with no bytes) is consumed by the
  `MOVE` waiting for it: `BYTES = 0`, `END = 1`, and nothing is written.
- **`TRUNC`** (`STREAM` only) truncates. When a `TRUNC` command ends at
  `LEN` without having consumed an `END`, its result has `DROP` set, and
  the **port** drops the rest of the segment, up to and including the next
  `END` beat. The mover is not involved in the drop: it retires the
  command without waiting for the tail, so a missing `TLAST` never holds
  the mover. The next command for that port gets the bytes after the
  dropped `END`. An RX queue may instead cut packets at its input port
  and never set `TRUNC` (the stage-1 RX queue does, architecture.md
  "RX payload path"); the frame scheduler sets it on the last command of each line, so a late end
  of line never writes past the plane geometry.
- **Drop report.** The port sends one drop report per result with `DROP`,
  in order, once it has dropped the `END` beat (or earlier on flush,
  section 9). `SEG_BYTES` counts the whole segment, the bytes the mover
  consumed plus the bytes dropped, saturating; it is `PACKET_BYTES` of a
  truncated packet. `ERR` covers every beat of the segment, dropped ones
  included.
- **Pairing.** A drop report may arrive before or after its result (the
  result also waits for B responses). The n-th drop report of a port
  belongs to the n-th result with `DROP` on that port. A frontend accepts
  results without waiting for drop reports, and drop reports without
  waiting for anything, so neither channel can hold up the other. The
  queue is not memory-quiescent while a drop report is owed or not yet
  accepted (section 9). A report therefore never outlives a queue `RESET`,
  which is why it carries no `GEN`.
- **Input errors** do not stop a command. `RESULT.IN_ERR` is set when any
  consumed beat carried `ERR`. For emacZero, `terror` arrives on the
  `TLAST` beat, so after a truncation it reaches the packet scheduler
  through the drop report; the scheduler ORs both into the packet's
  `BAD_FRAME`.
- **Write errors** do not stop a command either. Every burst is still
  issued, because accepted data is already buffered and AXI has no cancel.
  The buffer stays device-owned until its CQ entry is published, so the
  extra writes harm nothing.
- A write `MOVE` that violates the address windows consumes its source
  exactly as a `MOVE` would, `TRUNC` drop included, and writes nothing
  (section 8).

<!-- BEGIN GENERATED: mv_drop -->
Drop report, write-side STREAM port to frontend (valid/ready): one per result with DROP set. 40 bits; unlisted bits are 0.

| Bits | Name | Description |
|---|---|---|
| `[31:0]` | SEG_BYTES | bytes of the whole segment seen by the port, saturating at 0xFFFFFFFF |
| `[32]` | ERR | a beat of the segment carried ERR |
| `[33]` | FLUSHED | reported early because the queue's flush input was asserted; the port keeps dropping |
<!-- END GENERATED: mv_drop -->

## 6. Burst planning and AXI rules

The burst split is **deterministic**, so the model can predict every
AR/AW exactly.

- **Full-width bursts:** `INCR`, `AxSIZE = log2(DW/8)`, `AxLEN + 1 <=
  MAX_BURST` beats, and a burst never crosses a 4 KiB boundary. The split
  is greedy: each burst starts where the previous one ended and takes the
  most beats these limits allow.
- **Writes** cover the words that hold `[ADDR, ADDR + BYTES)` with
  full-width bursts. `WSTRB` enables exactly the bytes of the range; the
  mover never does a read-modify-write. A write burst is planned on
  `BYTES`, so a `MOVE` that ends early at `END` or on flush finishes with
  a short burst.
- **Reads without `OVERFETCH`** request only bytes inside
  `[ADDR, ADDR + LEN)`. The whole words in the range use full-width
  bursts. A partial word at either edge uses single-beat narrow reads:
  naturally aligned, power-of-two sizes, smallest number of pieces, in
  address order.
- **Reads with `OVERFETCH`** cover the words that hold the range with
  full-width bursts only, when those words fit a window (section 8).
- **One AXI ID per mover**, so responses come back in order. More IDs
  come only if measurements show they pay off (architecture.md section 8).
- **`AxCACHE`, `AxPROT` and `AxQOS`** come from the command. The write
  mover forces `AWCACHE[0] = 0`, which is what the visibility rule in
  abi.md section 11 needs. `AxLOCK = 0`.
- **No AXI stall depends on a port.** An AR is issued only once the mover
  has reserved buffer space for all of its beats, so `RREADY` never waits
  for the consumer. An AW is issued only once all of its W beats are
  buffered, so W never waits for the source. A slow port therefore never
  holds the interconnect.

## 7. Results, retirement and ordering

<!-- BEGIN GENERATED: mv_result -->
Result word, mover to frontend (valid/ready): exactly one per command, in command order. 112 bits; unlisted bits are 0.

| Bits | Name | Description |
|---|---|---|
| `[1:0]` | RESP | resp enum |
| `[2]` | WINDOW | address-window violation: no AXI transaction was issued |
| `[3]` | END | write mover: the command consumed the last byte of an END beat, or an empty END beat |
| `[4]` | IN_ERR | write mover: a consumed source beat carried ERR |
| `[5]` | FLUSHED | write mover: ended early by the queue's flush input |
| `[6]` | DROP | write mover: TRUNC and LEN ended inside a segment; the port drops the rest and sends one drop report |
| `[11:8]` | QUEUE | CMD.QUEUE |
| `[15:12]` | GEN | CMD.GEN |
| `[39:16]` | TAG | CMD.TAG |
| `[47:40]` | TID | transaction id assigned by the mover at acceptance: +1 per command, modulo 256 |
| `[79:48]` | BYTES | read: LEN; write: source bytes consumed |
| `[111:80]` | ERR_OFFSET | offset from ADDR of the first byte of the first failing burst (RESP != OKAY), else 0 |
<!-- END GENERATED: mv_result -->

- **One result per accepted command, in acceptance order**, with no
  exception: errors, window violations and flushes all produce one. The
  order holds across ports and queues: a command that finishes early
  holds its result behind every older command still outstanding.
- **Outstanding.** A command is outstanding from its command handshake
  until its result handshake. The mover issues the result only once the
  command is **AXI-complete**: for a read, its last R beat has arrived and
  the port has accepted the beat that holds its last byte; for a write,
  every B response of its bursts has arrived. A `JOIN` command's last byte
  may share a beat with the next command's first bytes, so its result
  waits for that beat. A mover has at most `max_cmds` outstanding
  commands. A result the frontend has not yet accepted still counts, so
  a frontend that holds `RESULT.READY` low holds the mover's credits too.
  `RESULT.READY` must never wait for a drop report, a stream boundary or
  CQ space; a frontend stores results it cannot use yet.
- **`TID`** is assigned by the mover when it accepts a command: one more
  than the previous command's, modulo 256. It is 0 after the mover's reset
  (`GLOBAL_CTRL.RESET`); a queue `RESET` does not change it. A frontend
  that shares a mover uses `TID` and `QUEUE` to check that results come
  back in order. Fewer than 256 commands are ever outstanding, so a `TID`
  is never ambiguous.
- **Response code.** `RESP` is the first non-`OKAY` response, in burst
  order. `ERR_OFFSET` is the offset from `ADDR` of the first byte of the
  range covered by the transfer that returned it.
- **No ordering between movers or between commands in flight.** A
  frontend that needs write A to be visible before access B issues B only
  after A's result. This is how abi.md section 11 holds in every master
  topology, merged or split:

  | Publication step (abi.md section 11, `pubcheck` event) | Issued only after |
  |---|---|
  | CQ write command (`cq_issue`) | the results of every payload command of the entry (`payload_done`) |
  | status write command (`status_issue`) | the result of the CQ write (`cq_done`) |
  | interrupt (`irq`) | the result of the status write (`status_done`) |

  Within one mover, one AXI ID and in-order issue keep same-mover writes
  ordered anyway. The rule above does not rely on it.
- **`GEN`.** The queue engine increments a queue's generation, modulo 16,
  on every accepted `RESET`, and frontends stamp it into each command.
  `RESET` is accepted only when the queue has no outstanding command on
  any mover, result accepted included (section 9). A result's `GEN` therefore always
  equals its queue's current generation, and a mismatch is a design error
  (an RTL assertion, a model check). `GEN` is not the 32-bit ABI epoch:
  the epoch is a software-visible value; `GEN` only checks this
  invariant.

## 8. Address windows

The movers are the single place where address windows (abi.md section 6)
are checked, because they see every access: payload, SQ, CQ and status
record. Window registers change only while every queue is `DISABLED`, so a
window never changes under an outstanding command.

- Before issuing any address, a `MOVE` checks its whole range
  `[ADDR, ADDR + LEN)` against one enabled window that permits its
  direction and its `CLASS`. A write `MOVE` checks `LEN`, its maximum,
  because it cannot know `BYTES` in advance.
- A read `MOVE` with `OVERFETCH` first checks the words it would read:
  `ADDR` rounded down and `ADDR + LEN` rounded up to a multiple of
  `DW/8`. If they fit one window it reads whole words. If not, it reads
  exactly as without `OVERFETCH` and checks `[ADDR, ADDR + LEN)`. An
  overfetched byte is therefore never outside a window.
- On a violation, the command issues no AXI transaction and sets
  `RESULT.WINDOW`. A read delivers `LEN` bytes, all marked `ERR`. A write
  consumes its source as section 5 describes and writes nothing.
- The frontend reports `WINDOW` as error class `BOUNDS`. The
  address-width check stays in descriptor validation (abi.md section 9,
  rule 3).

## 9. Flush, stop, abort and reset

The movers never abandon an accepted command. AXI has no cancel, and the
architecture forbids dropping an obligation (architecture.md section 11).

- **Flush** (write mover, one input per queue). The queue engine asserts
  it while an input queue (`PKT_RX`, `FRAME_WR`) is `STOPPING` or in
  `FAULT`; the frame scheduler also asserts it to abort a frame (below).
  It acts only on the queue's `STREAM` commands. `CONTROL` commands (SQ
  fetches, CQ and status writes) run normally, so STOP can still publish
  its `ABORTED` entries.
  The packet core (`rtl/axidmaz_core.v`) ties flush to 0: its RX port
  cuts the packet at its input on STOP, FAULT or global reset and lets
  the pieces already issued drain (architecture.md section 9), so the
  write mover never sees a flush. The input stays part of the contract
  for the frame writer. While flush is asserted:
  - the command of that queue that has started consuming its source
    stops at the next beat boundary. The bytes already consumed are
    written (none on a window violation, section 8), and the result has
    `FLUSHED` set and the bytes consumed in `BYTES`;
  - every later `STREAM` command of that queue retires, in order, with
    `FLUSHED` and `BYTES = 0`, consuming nothing. This includes a command
    that would start in the middle of a beat: it does not take the rest
    of that beat;
  - if consumption stopped inside a packet (packet port) or inside a
    frame (frame port, even between two lines), the port drops input from
    that point, the rest of a partly consumed beat included, up to the
    next `END` (packet port) or the next start of frame (frame port). This
    is resynchronisation (section 11). The port starts it as soon as
    flush is asserted, whether or not a command is running;
  - a drop report still owed is sent at once with `FLUSHED` set, and the
    port keeps dropping.

  This lets STOP finish without waiting for a `TLAST` (abi.md section 12).
- **The read mover has no flush.** Every read command runs to completion.
  Frontends issue read commands only for admitted work, within their
  credits, so the drain time stays bounded. Output queues finish their
  packet or frame anyway (abi.md section 12).
- **Memory quiescence.** A queue is memory-quiescent when:
  - its frontends owe no command for it: no payload, SQ, CQ or status
    command that the queue's current state still requires is waiting to
    be issued;
  - on every mover, it has no outstanding command (section 7), no open
    `JOIN` chain (section 4), and no drop report owed or not yet accepted
    (section 5).

  Under STOP, the `ABORTED` CQ entries and the status update are owed, so
  `STOPPING` ends only after their results. They wait for CQ space like
  any entry; software keeps consuming the CQ while a queue stops. Under
  `FAULT`, a frontend cancels the work it has not issued and never issues
  it later; the cancelled work stops being owed. Three kinds of work are
  never cancelled by `FAULT`:
  - the rest of every started `JOIN` chain (section 4);
  - the commands that finish a packet or frame already on an output
    stream (abi.md section 12);
  - the publication prefix of abi.md section 12: the CQ entries of the
    faulting SQ entry and of every older one, and the status update
    that publishes them. They are owed from the fault on, before their
    entries complete. They wait for CQ space as under STOP, and end early
    only if a CQ or status write fails or a global reset cancels them.

  This is the condition `Q_STATUS.MEM_QUIESCENT` reports and the one queue
  `RESET` requires. Resynchronisation does not count: it holds no AXI
  obligation, sends no report, and survives `RESET` (section 11). A queue
  `RESET` therefore never leaves a result, a chain or a drop report for
  the next generation.
- **Frame abort while running.** A frame that goes wrong without a fault
  (`FRAMING` or `OVERFLOW`: unexpected start of frame, missing end of
  line, plane FIFO overflow; architecture.md section 10) is aborted while
  the queue stays `RUNNING`:
  1. The video adapter ends the open line with an `END` beat that carries
     `ERR`, so the old frame's bytes are delimited, and reports the abort.
  2. The frame scheduler issues no further command for the old frame and
     asserts the queue's flush.
  3. It waits for the results of the old frame's accepted commands. The
     one in progress stops at its beat boundary and the rest retire with
     `FLUSHED` and `BYTES = 0`, so none of them waits for input.
  4. The port drops up to the next start of frame, and the frame
     scheduler then releases flush. New-frame bytes therefore never reach
     an old-frame command.
  5. The old frame completes with `ERROR` and `CLASS` = `FRAMING` or
     `OVERFLOW` after all of its results (section 7), and the next frame
     is admitted at its start of frame.
- **Global reset** (`GLOBAL_CTRL.RESET`) runs in this order, so that no
  stream peer can hold it:
  1. The external stream interfaces are reset. From then until step 3
     ends, every output port accepts and discards whatever its mover
     sends, beats of a partly sent chain included, whatever the sink
     does. A read command behind a stalled sink therefore still becomes
     AXI-complete. The discard sits on the mover side of the port, ahead
     of any store-and-forward or line-buffer gating. The flush
     inputs of all queues are asserted, so owed drop reports are sent
     early (the packet core has none: it cuts RX at its input).
  2. The frontends cancel every command not yet issued, owed publication
     included, except the rest of a started `JOIN` chain, which is still
     issued (into the discarding port) so that results held for it can
     retire. Results and drop reports keep being accepted.
  3. The movers are reset only after every mover has retired every
     accepted command (writes after their B responses), every chain is
     closed and every drop report is accepted. The reset restarts `TID`
     at 0 and clears every port's discard mode, resynchronisation and
     buffered input, read and write movers alike.

  Cancelling unissued work and discarding output beats abandon no AXI
  obligation. `GLOBAL_STATUS.RESET_BUSY` stays set until step 3 ends. Only
  a dead AXI slave that never responds keeps it set; recovery then needs
  a system-level reset (architecture.md section 11).

## 10. Build profiles and frontend obligations

The mover's byte shifting lives in the movers. Without `CAPS0.DRE` the
frontends meet these alignment rules:

- every `PAYLOAD` command has `ADDR` aligned to `DW/8` (abi.md section 9,
  rule 4, and section 10 for plane bases and strides);
- every `QUEUE` command has `ADDR` aligned to `min(DW/8, 32)`. Rings are
  64-byte aligned and entries are 32 or 128 bytes, so a 512-bit mover
  can need a rotation by 32 bytes;
- every read `MOVE` with `JOIN` set has `LEN` a multiple of `DW/8`;
- every write `MOVE` that may be followed by another `MOVE` of the same
  segment (RX spill) has `LEN` a multiple of `DW/8`. A write `MOVE`
  therefore never starts in the middle of a source beat; the model
  rejects one that would.

The last two are ABI rules for software: without `CAPS0.DRE`, a TX gather
segment without `EOP`, and an RX buffer on a queue with
`RX_POLICY = SPILL`, must have a `LENGTH` that is a multiple of the memory
width; otherwise the entry is `DESC_UNSUPPORTED` (abi.md section 9). A
`TRUNC` drop after a mid-beat `MOVE` end needs no shifting, so truncating
RX queues accept any capacity.

On a 512-bit bus the movers support queue commands starting in either
32-byte half of a word, including commands that span words. Each mover
keeps one half-word between transfers to convert between physical AXI
lanes and dense beats. SQ and CQ can batch from either slot alignment,
with up to two entries per dense beat. The half-word path is built only
for a 512-bit bus.

With `CAPS0.DRE`, both movers support byte-granular payload addresses.
The read mover packs the valid bytes of each AXI transfer into the
output beat. It records how many commands end on that beat and releases
their results in command order after the sink accepts it. The packet
core keeps each TX `JOIN` chain consecutive in the arbiter, so its
read mover needs one partial beat of storage. It provisions at least
`min(MAX_GATHER, DW/8)` read command credits so a chain of one-byte
segments can fill a beat or reach its end. Standalone integrations that
interleave chains use `DRE_INTERLEAVE=1` and must provision credits so
parked chains cannot prevent admission of a needed continuation.

The write mover shifts bytes into destination lanes and strobes only the
bytes consumed. When a command ends inside a source beat without
`TRUNC`, it keeps a byte offset for that port. The source continues to
hold the beat until a later command consumes the suffix or truncates it.
For a stream source, `src_partial[q]` exposes a held offset to the
adapter. On flush the adapter discards that suffix during
resynchronisation, even if the mover is servicing another queue. Any
destination bytes already consumed still drain before the result.
Packet-core receive pieces continue on whole source beats in builds
without `CAPS0.RX_SPILL`. The DRE mover then uses `DRE_SOURCE_SPLIT=0`
to size source commands in beats while allowing arbitrary destination
alignment. Setup for the next command begins one clock after the current
command finishes consuming data and staging AXI writes. Spill builds
enable `DRE_SOURCE_SPLIT` and set `DRE_SPLIT_QUEUE` to the RX queue number,
so one register holds the partial source beat's offset. The packet core
clears the offset when the RX FIFO discards that beat after its last
outstanding write has returned. `src_ready_ctl` lets the CQ publishers
take a whole CONTROL beat without waiting on the payload size comparison.

**Sharing a write mover.** A write `MOVE` waits for its source. If one
write mover serves several sources, a command waiting on one source would
block every other source behind it. A shared write mover therefore
accepts a `STREAM` command only once its source holds the bytes to finish
it: `LEN` bytes, or an `END` within fewer. A write mover with one source
has no such rule. Two consequences:

- `LEN` must not exceed what the source buffer is guaranteed to hold, or
  the condition might never be met. A frontend splits a longer transfer
  into pieces of at most `CHUNK` bytes (a build parameter, a multiple of
  `DW/8`, at most the source buffer size). It issues the next piece only
  when the previous one is known to end at `LEN`, which it knows when it
  admits that piece: the source then held `LEN` bytes before any `END`.
  Only the last piece of a buffer or line carries `TRUNC`.
- The frame scheduler issues each piece of a line once the piece's bytes,
  or the line's `END`, are in the plane FIFO. A plane FIFO therefore does
  not need to hold a whole line, which keeps the service-gap sizing of
  architecture.md section 10 valid for long lines.

A `TRUNC` drop never occupies the mover, so a missing `END` holds up only
its own queue.

## 11. Stream adapters

Stream adapters sit between the movers' `STREAM` ports and AXI4-Stream.
They convert between the stream width and `DW`, restarting at every
segment boundary.

**Input side** (toward the write mover):

- `END` is on the last data beat of a segment. A `TLAST` beat with no
  valid bytes after data is folded into the previous beat; the adapter
  holds one beat to do it. A segment with no bytes at all becomes one
  empty `END` beat.
- `ERR` is set on the beat that holds the byte the source flagged
  (`terror` arrives with `TLAST`). It survives packing and any clock
  domain crossing.
- **RX offset** (abi.md section 9): on a packet RX port with a non-zero
  `Q_CFG.RX_OFFSET`, the adapter puts that many zero bytes at the start
  of every segment it delivers. To the mover they are ordinary data
  bytes of the segment's first beat, so no command or beat changes. The
  offset is a multiple of the stream width, so this is whole zero beats
  on the stream side and needs no shifter. It is less than `DW`, so it
  always sits inside the first beat and a flush (which stops at a beat
  boundary) takes all of it or none. An empty segment becomes one `END`
  beat holding only the offset bytes; a `TLAST` beat with no valid bytes
  folds onto them. The frontend subtracts the offset once per packet
  from the first command's `BYTES`, if that command consumed anything:
  one flushed before the first beat reports `BYTES = 0`, offset
  included, and nothing is subtracted. `BYTES` counts consumed bytes, so
  this holds for a `WINDOW` result too, which consumes its source but writes nothing. The drop report never includes the offset.
- **Drops** live in the port, not in a mover command. A `TRUNC` drop
  (section 5) drops up to the next `END` on every port. Resynchronisation
  after a flush (section 9, abi.md section 12) drops up to the next `END`
  on a packet port, and up to the next start of frame on a frame port.
  Either way the port gives the mover no beat until the drop is done. The resync state is cleared only by that
  boundary or by `GLOBAL_CTRL.RESET`; a queue `RESET` does not clear it.
  The queue decides whether the port accepts the dropped input or holds
  it: a `RUNNING` queue always accepts it, a `PKT_RX` queue in any other state
  follows `Q_CFG.DRAIN` (abi.md section 12).
  Because a drop never occupies a mover, it never holds up a queue
  `RESET`.
- The port counts the bytes of each segment (saturating, RX offset
  bytes excluded) and ORs its `ERR` flags, for the drop report.

**Output side** (from the read mover):

- **Packet adapter:** `TLAST` goes on every beat that carries `END`.
  Gathered segments arrive joined (section 4): `END` comes only at the end
  of the `EOP` segment, but that beat may carry an earlier segment's
  `TAG`, so the adapter does not look at `TAG.EOP`. TX store-and-forward, when built,
  sits here and drops a packet in which any beat carries `ERR`.
- **Frame read adapter:** line and frame boundaries come from `END` and
  the frame `TAG` (plane, line).

**Zero-length packets.** The empty `END` beat reaches the RX `MOVE`
waiting for it (`BYTES = 0`, `END = 1`; with an RX offset, `BYTES =
RX_OFFSET`). The packet scheduler completes the entry as a bad frame
with `ACTUAL_BYTES = 0` (abi.md section 9), and software drops it.

## 12. Tags

The movers never interpret `TAG`. Each frontend encodes it as follows.

<!-- BEGIN GENERATED: mv_tags -->
#### packet

Packet scheduler TAG. Unlisted bits are 0.

| Bits | Name | Description |
|---|---|---|
| `[0]` | SOP | first segment of a packet |
| `[1]` | EOP | last segment of a packet (informative: the stream adapter ends a packet at END) |
| `[15:8]` | CTX | packet context index |

#### frame

Frame scheduler TAG. Unlisted bits are 0.

| Bits | Name | Description |
|---|---|---|
| `[1:0]` | PLANE | plane index |
| `[17:2]` | LINE | line index inside the plane |
| `[23:18]` | CTX | frame context index |

#### queue

Queue engine TAG (CONTROL port). Unlisted bits are 0.

| Bits | Name | Description |
|---|---|---|
| `[1:0]` | KIND | 0 = SQ fetch, 1 = CQ write, 2 = status write |
| `[17:2]` | SLOT | first ring slot of the access (SQ fetch, CQ write) |
<!-- END GENERATED: mv_tags -->
