# emaczero Linux driver benchmark, 2026-11-13

ZCU106 (xczu7ev, 4x Cortex-A53 at 1.2 GHz), Linux 6.12.60 (linux-xlnx, PREEMPT_NONE, HZ=250, CONFIG_PAGE_POOL=y), the emacz_zephyr zcu106_r5 block design with its AXI DMA replaced by the axidmaZero lite core (fpga/zcu106: ring tier, 128-entry rings, 32-bit memory master, 32-word RX FIFO, RX back-pressure, 150 MHz), emacZero rev 1, non-coherent. Link: 1000BASE-X over fibre to a PC SFP port. Drivers: axidmazero-lite (dmaengine provider, completion interrupt moderation 16 completions or 10 us, its defaults) and the unmodified emacZero driver (main) with its defaults: RX ring 128 (page pool, two buffers per page), TX ring 64, SG and TX checksum on, threaded NAPI, no RPS, interrupt affinity default. The board's iperf3 server pinned to CPU2. Host: Windows 11 PC, iperf3 in WSL2.

Board: 6.12.60, driver: emaczero, version: 6.12.60, rx-checksumming: off [fixed], tx-checksumming: on; counters read over the serial console

Host: iperf 3.16 (cJSON 1.7.15); 10 s per test unless stated

## TCP, board receives

- board receives: 941 Mb/s, 0 retransmits
- TX: MAC 391,576, interface 391,576
- RX: MAC 839,610 - bad 0 = 839,610, interface 839,610
- MAC RX bad checksum (in bad above) 0
- MAC RX overflow 0, dropped for FIFO full 0; interface RX dropped 0, errors 0, length errors 0
- no kernel messages
- BQL inflight after: 0, free memory -4,788 kB

## TCP, board sends

- board sends: 969 Mb/s, 0 retransmits
- TX: MAC 837,385, interface 837,385
- RX: MAC 136,676 - bad 0 = 136,676, interface 136,676
- MAC RX bad checksum (in bad above) 0
- MAC RX overflow 0, dropped for FIFO full 0; interface RX dropped 0, errors 0, length errors 0
- no kernel messages
- BQL inflight after: 0, free memory +1,628 kB

## UDP 1472-byte, 950Mb/s offered, board receives

- board receives: 922 Mb/s received (950 sent); iperf3: 806,666 sent, receiver sequence to 806,666, 211 gaps
- TX: MAC 14, interface 14
- RX: MAC 806,681 - bad 0 = 806,681, interface 806,681
- MAC RX bad checksum (in bad above) 0
- MAC RX overflow 0, dropped for FIFO full 0; interface RX dropped 0, errors 0, length errors 0
- no kernel messages
- BQL inflight after: 0, free memory -9,240 kB

## UDP 1472-byte, 950Mb/s offered, board sends

- board sends: 970 Mb/s received (950 sent); iperf3: 830,878 sent, receiver sequence to 830,844, 7,115 gaps
- TX: MAC 830,892, interface 830,892
- RX: MAC 15 - bad 0 = 15, interface 15
- MAC RX bad checksum (in bad above) 0
- MAC RX overflow 0, dropped for FIFO full 0; interface RX dropped 0, errors 0, length errors 0
- no kernel messages
- BQL inflight after: 0, free memory +2,432 kB

## TCP, both directions, 10 s

- board receives: 929 Mb/s, 58 retransmits
- board sends: 905 Mb/s, 0 retransmits
- TX: MAC 911,921, interface 911,921
- RX: MAC 963,892 - bad 7 = 963,885, interface 963,885
- MAC RX bad checksum (in bad above) 0
- MAC RX overflow 7, dropped for FIFO full 145; interface RX dropped 0, errors 0, length errors 0
- no kernel messages
- BQL inflight after: 0, free memory +11,860 kB

## TCP, both directions, 300 s

- board receives: 932 Mb/s, 768 retransmits
- board sends: 922 Mb/s, 0 retransmits
- TX: MAC 27,858,296, interface 27,858,297 (MAC -1)
- RX: MAC 28,845,503 - bad 53 = 28,845,450, interface 28,845,450
- MAC RX bad checksum (in bad above) 0
- MAC RX overflow 53, dropped for FIFO full 1,889; interface RX dropped 0, errors 0, length errors 0
- no kernel messages
- BQL inflight after: 0, free memory -2,892 kB

Tests: 5 agree, 1 differ, 0 invalid. A fold of the MAC counters into the driver's 64-bit totals loses what a counter takes during its read and clear (emacZero's sw/linux/README.md, Statistics; that tree is newer than the pinned submodule); a larger or persistent difference has another cause.
