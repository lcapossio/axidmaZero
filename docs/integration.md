# Integration guide

## Choose and connect a core

| Interface | Lite | Full |
|---|---|---|
| Top module | `axidmaz_lite_core` | `axidmaz_core` |
| Register control | 32-bit AXI4-Lite | 32-bit AXI4-Lite |
| Memory master | One 32-bit AXI4 master for descriptors and payload; 32-bit addresses, or up to 64 with one 4 GiB window per channel | 32–512-bit AXI4 payload bus, with a merged or separate queue master; 32- to 64-bit addresses |
| Packet streams | One TX and one RX stream, 8 or 32 bits wide | One TX and one RX stream, 8–512 bits wide |
| Submission | Direct registers or one buffer per ring descriptor | Native submission and completion rings with optional multi-buffer TX gather and RX spill |

Use `m_axis_*` for TX into the next block and `s_axis_*` for RX from the
previous block. Connect the register interface to the host's AXI4-Lite
fabric and the memory master to the descriptor and payload address space.
The core diagrams use AXI-MM for memory-mapped AXI4, AXI-L for AXI4-Lite,
and AXI-S for AXI4-Stream. [Lite diagram](diagrams/lite.svg) ·
[Full diagram](diagrams/full.svg)

The Full core has bidirectional RTL regression coverage with a 32-bit
AXI4-Stream and 32-bit memory interfaces. Lite selects 32-bit packet
streams with `ST_BYTES_LOG2=2` and reports the width through `BUS_INFO`.
See the [packed-beat rules](abi_lite.md#12-rx).
Use a bare-metal library, Linux module, or Zephyr firmware built with
the updated Lite driver to probe an ABI 0.7 image (0.8 for `TX_USER`,
0.9 for `ADDR_BITS` above 32).

### Stream TUSER

Lite's RX `s_axis_tuser[0]` marks a bad packet: high on any beat, it sets
`BAD` in that packet's result. With `TX_USER=1`, Lite also drives
`m_axis_tuser`. It goes high only on the TLAST beat of a packet that
software submitted with `TLAST_TUSER` (`AXDZ_LITE_SUBMIT_TLAST_TUSER` in
the C driver). The build reports ABI 0.8 (0.9 with `ADDR_BITS` above
32), and `LITE_INFO.TX_USER` is set. What the bit means is up to the
peer: packet peers usually take it as an error end (a SpaceWire EEP, an
Ethernet frame sent with a bad FCS). Leave `TX_USER=0` and `m_axis_tuser` unconnected when the peer
has no use for it. The default build is unchanged and costs nothing.

For a SpaceWire codec such as an `spw_axi_top` that ends a packet with
EOP or EEP from TLAST and `TUSER` (0 EOP, 1 EEP), use a byte-wide Lite
build, connect `m_axis_tuser` to its TX `tuser` and its RX `tuser` to
`s_axis_tuser`. `TLAST_TUSER` then sends an EEP, and an incoming EEP
completes as `BAD`. Check how the codec maps the end marker to stream
beats. spw_reloaded's adapters, for example, put the marker in a byte of
its own in both directions:

- TX (`txdata = tlast ? {7'd0, tuser} : tdata`): the TLAST beat becomes
  the EOP or EEP and its data byte is dropped. Append one byte to every
  TX buffer (`LEN` is the payload plus one; `LEN = 1` sends an empty
  packet). Lite sends exactly `LEN` bytes and does not add that byte.
- RX: the EOP or EEP arrives as a final byte of its own (0x00 or 0x01,
  with TUSER for an EEP). A complete packet's length is the payload plus
  one: leave room for that byte (RX capacity is a multiple of 4) and
  drop it only from a packet that is neither `TRUNCATED` nor `ABORTED`.
  A truncated packet holds payload only.

The codec handles some packet ends that Lite cannot see:

- Link loss in an RX packet: the codec ends it with an EEP, so it
  completes as `BAD`.
- Link loss in a TX packet: the codec drops the rest of that packet.
  Lite reports the packet sent; read the codec's link and error status.
- A codec reset in an RX packet: spw_reloaded's `spwstream` does not
  add an EEP, so the partial packet runs into the next one, which then
  completes without `BAD`. Either have the codec end the packet with an
  EEP on reset, or stop Lite's RX channel with the codec: `STOP`, wait
  for `QUIESCENT`, take the completions that are there (an `ABORTED` one
  holds the fragment; there is none if no buffer was posted), then
  `RESET` and start the channel again ([Lite ABI](abi_lite.md) section
  13; `RESET` is refused while the channel runs). Lite then discards up
  to the next end marker (`RESYNC`), so the next packet is lost too.
- SpaceWire packets have no length limit. Lite truncates an RX packet
  longer than its buffer (`TRUNCATED`, and `BAD` if the EEP fell in the
  discarded tail), and a TX `LEN` above `MAX_LEN` is
  `DESC_UNSUPPORTED`.

For mixed frame lengths, the Lite ring tier can use `PACKET_PREFETCH=1`
with 32-bit streams, two TX slots, and multiple outstanding bursts.
TX shares the packet RAM across short frames. RX prefetches descriptors
in ring order and defers errors in younger entries until earlier packets
have retired.

### Lite addresses above 4 GiB

Lite's descriptors, ring base and buffer addresses are 32-bit. To reach
memory above 4 GiB, build it with `ADDR_BITS` from 33 to 64: the AXI
address ports get that width, and each channel gains an `ADDR_HI`
register that supplies address bits `ADDR_BITS-1:32` of every access the
channel makes. Each channel therefore works in one 4 GiB window, which
software chooses while the channel is `DISABLED`. The TX and RX windows
may differ. A buffer must lie inside its channel's window, so it cannot
cross a 4 GiB boundary. The build reports ABI 0.9 and sets
`LITE_INFO.ADDR_HI`; `BUS_INFO` reports the address width
([Lite ABI](abi_lite.md) section 10). With the default `ADDR_BITS=32`,
the core is unchanged and reports the same ABI as before.

The bare-metal driver takes the ring tier's window from the ring's
device address (`axdz_lite_configure_dma()`). In the direct tier,
`axdz_lite_set_window()` chooses the window before configuring. The
driver refuses buffers outside the window, and completions carry the full
64-bit address. The Linux and Zephyr drivers accept ABI 0.9 images and
keep both channels in the low 4 GiB (window 0). The Linux driver sets a
32-bit DMA mask.

Generate the headers from the repository root and include `build/gen`
in the HDL search path.

```sh
python scripts/gen_abi.py
```

The [Lite ABI](abi_lite.md) and [Full ABI](abi.md) define register
discovery, physical buffer addresses, alignment, ownership, and when a
driver can reclaim memory. The [Lite driver guide](lite_os_drivers.md)
covers Zephyr and Linux. The [Zephyr queue service](../sw/zephyr/README.md)
documents Full's native queue API. The [Arty VexRiscv system](../fpga/arty_a7_vex/README.md)
and [ZCU106 system](../fpga/zcu106/README.md) show working board integrations.

## Driver and ABI workflow

For an emacZero design using one buffer per packet, use Lite in place
of AMD AXI DMA SG. The [Lite driver guide](lite_os_drivers.md) covers the
Zephyr and Linux drivers and the changes to emacZero's drivers.

To change an ABI:

- Change `abi/axidmazero_abi.toml`, `abi/axidmazero_lite.toml` or
  `abi/axidmazero_mover.toml`.
- Run `python scripts/gen_abi.py`, which refreshes `docs/abi.md`,
  `docs/abi_lite.md`, `docs/movers.md` and `build/gen/`.
- Run the regression.

RTL modules `` `include "axidmazero_abi.vh" `` (and
`` `include "axidmazero_mover.vh" ``) inside their module body and need
`build/gen` on the include path.
