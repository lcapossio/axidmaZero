# Integration guide

## Choose and connect a core

| Interface | Lite | Full |
|---|---|---|
| Top module | `axidmaz_lite_core` | `axidmaz_core` |
| Register control | 32-bit AXI4-Lite | 32-bit AXI4-Lite |
| Memory master | One 32-bit AXI4 master for descriptors and payload | 32–512-bit AXI4 payload bus, with a merged or separate queue master |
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
the updated Lite driver to probe an ABI 0.7 image.

For mixed frame lengths, the Lite ring tier can use `PACKET_PREFETCH=1`
with 32-bit streams, two TX slots, and multiple outstanding bursts.
TX shares the packet RAM across short frames. RX prefetches descriptors
in ring order and defers errors in younger entries until earlier packets
have retired.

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
