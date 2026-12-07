# axidmaZero on Zephyr

The lite DMA API and Ethernet drivers use `CONFIG_DMA_AXIDMAZERO_LITE`
and `CONFIG_ETH_EMACZERO_LITE`. The full packet core exposes its native
queue service through `CONFIG_AXIDMAZERO_QUEUE_SERVICE` and
`<zephyr/drivers/dma/axidmazero_queue.h>`.

Initialize one service for the CSR window before sharing it between
threads. A client claims and configures its TX or RX queue, then enables
it and posts batches with one doorbell each. A lease serializes queue
operations and becomes invalid after release. The client owns the aligned
ring and status storage and maintains payload cache lines as required.
`CONFIG_AXIDMAZERO_QUEUE_MANUAL_CACHE_COHERENCY` controls ring and status
cache maintenance in the service.

The application can configure optional hardware vector routing with
`axdz_zq_irq_route()`. Each level ISR masks its interrupt-controller
line before reading the pending queue mask and scheduling the owners
assigned to that line. In thread context, owners acknowledge causes,
reap completions and rearm from the last consumed sequence. The
dispatcher reenables the controller line after servicing its pending
queues. A failed completion sequence
or epoch check leaves that entry unconsumed and blocks new submissions
on the affected lease.

To recover locally, stop a running queue and continue reaping if it needs
CQ space. Reset the quiescent or faulted queue and reclaim the returned
half-open range of SQ sequences whose outcomes were not reported. Some
may have completed before reset. Drain valid completions before resetting
when the client needs to know their outcome. Reconfigure and enable the
same lease to restart it, or release the reset queue. Reconfiguration
advances the epoch when the hardware supports epoch echo.
Recovery through this service is queue-local. A fault that blocks
memory quiescence after the CQ is drained requires coordinated
global recovery under the ABI's reset rules.

`tests/full_queue` includes a native_sim MMIO model and an Arty VexRiscv
build check. The native test runs the service and the same C driver used
by the production build.
