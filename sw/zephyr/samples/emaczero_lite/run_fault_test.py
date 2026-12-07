#!/usr/bin/env python3
# axidmaZero - channel fault injection on the lite shells under Zephyr
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0
"""Fault the lite core's RX or TX channel on a running board; check the driver recovers.

The lite counterpart of emacz_zephyr's run_dma_recovery_test.py. Over
JTAG-AXI, corrupt the descriptor at PROD - 1, the last one the driver
posted. The core fetches a descriptor only when it reaches it, so once
the channel walks the ring up to that slot it faults:

  desc    CONTROL = 0: DESC_MALFORMED, raised before any memory access
  decerr  BUFFER_ADDR = --decerr-addr, outside the DMA master's map: a
          DECERR on the payload write (RX, the rest of the packet
          discarded) or read (TX)

The default decerr address is the Arty Vex shell's: outside its
0x9000_0000-0x9FFF_FFFF window, aliasing, should the interconnect ignore
the upper bits, to the unused half of its dma_desc window, never to live
memory. run_board.py passes each shell's own.

RX (--chan rx): the slot is corrupted with the link idle, then sink
traffic walks the ring into it.

TX (--chan tx): a TX descriptor is posted only while its frame is sent,
so there is no idle window. While the board sends (the control port's
't' benchmark), clear emacZero's CTRL.tx_en: the MAC takes no new frame,
the core stalls part-way through a frame, and the driver queues frames
behind it until it runs out of TX buffers (senders then get ENOBUFS; no
recovery starts). Once the queue stops growing, corrupt the last frame
queued and restore CTRL; the core reaches the slot. (A STOP of the
channel, as linux_fault_test.py uses, does not hold here: the driver's
dma_start() for each frame ENABLEs a QUIESCENT channel.) Every path after
clearing tx_en restores CTRL and reads it back; the run fails with STUCK
if tx_en did not come back.

The ring size and slot bytes are read from LITE_INFO.

The driver counts the fault in the Ethernet rx_dma_failed or
tx_dma_failed statistic, resets both channels and rebuilds its rings. The
test checks that exactly one failure was counted, on the faulted channel,
that the channel runs again with no fault recorded, and that RX
accounting is exact and TX works (TX: every datagram the board counts
arrives) afterwards.

  python sw/zephyr/samples/emaczero_lite/run_fault_test.py --emacz-zephyr <checkout> \\
    --chan tx --fault desc --board <board IPv4> --bind <host IPv4>
"""
from __future__ import annotations

import argparse
import re
import socket
import subprocess
import sys
import threading
import time
from pathlib import Path

# lite channel registers: chan_base 0x8000, chan_stride 0x40, TX = 0, RX = 1
CHAN = {"tx": 0x8000 + 0 * 0x40, "rx": 0x8000 + 1 * 0x40}
LITE_INFO = 0x03C
STATUS = 0x04
RING_BASE = 0x08
PROD = 0x0C
DONE = 0x10
ERROR_INFO = 0x24
DROP_NORES = 0x2C
STATE_RUNNING = 0x02
# emacZero CTRL: tx_en holds new frames off at the next frame boundary
EMZ_CTRL = 0x04
EMZ_CTRL_TX_EN = 0x1
SEQ_MASK = 0xFFFF
DESC_ADDR = 0x00
DESC_CONTROL = 0x04
# Arty Vex shell: outside 0x9000_0000-0x9FFF_FFFF; aliases to 0x9F00_8000, past both rings
DECERR_ADDR = 0x1F008000
RECOVERY_WAIT_S = 2.0
# TX: the board's send during the injection, and the check afterwards
TX_LISTEN_PORT = 5003
TX_DURING_S = 4.0


def control(args: argparse.Namespace, command: str, timeout: float | None = None) -> str | None:
    """Send one control command; None if no reply came back in time."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        sock.bind((args.bind, 0))
        sock.settimeout(args.timeout if timeout is None else timeout)
        sock.sendto(command.encode("ascii"), (args.board, args.control_port))
        try:
            data, _addr = sock.recvfrom(2048)
        except TimeoutError:
            return None
    return data.decode("ascii", errors="replace").strip()


def send_udp(args: argparse.Namespace, scripts: Path, duration: float) -> int:
    """Send sink traffic and return the data-packet count (the FIN is extra)."""
    out = subprocess.run(
        [sys.executable, str(scripts / "zperf_udp_client.py"), args.board,
         "--bind", args.bind, "--port", "5001", "--duration", str(duration),
         "--rate-mbps", str(args.rate_mbps), "--packet-size", "1472",
         "--fin-retries", "1", "--timeout", "0.5"],
        capture_output=True, text=True, check=False,
    ).stdout
    match = re.search(r"sent packets=(\d+)", out)
    if match is None:
        raise RuntimeError(f"zperf_udp_client produced no count:\n{out}")
    return int(match.group(1))


class BoardSend(threading.Thread):
    """The board's 't' benchmark towards a host socket that counts datagrams."""

    def __init__(self, args: argparse.Namespace, seconds: float, rate_mbps: float):
        super().__init__(daemon=True)
        self.args = args
        self.command = (f"t {round(seconds * 1000)} 1472 {round(rate_mbps * 1000)} "
                        f"{args.tx_listen_port}")
        self.seconds = seconds
        self.received = 0
        self.reply: str | None = None
        self.sink = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sink.bind((args.bind, args.tx_listen_port))
        self.sink.settimeout(0.2)
        self.done = threading.Event()

    def run(self) -> None:
        drain = threading.Thread(target=self._drain, daemon=True)
        drain.start()
        try:
            # a board that faulted mid-send replies late; allow for it
            self.reply = control(self.args, self.command, self.seconds + 10.0)
        finally:
            time.sleep(0.3)
            self.done.set()
            drain.join(timeout=2.0)
            self.sink.close()

    def _drain(self) -> None:
        while not self.done.is_set():
            try:
                self.sink.recvfrom(65535)
                self.received += 1
            except TimeoutError:
                continue
            except OSError:
                return


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--emacz-zephyr", type=Path, required=True, help="emacz_zephyr checkout")
    ap.add_argument("--chan", choices=("rx", "tx"), default="rx")
    ap.add_argument("--fault", choices=("desc", "decerr"), default="desc")
    ap.add_argument("--decerr-addr", type=lambda s: int(s, 0), default=DECERR_ADDR,
                    help="buffer address outside the DMA master's map (default: the Arty Vex shell's)")
    ap.add_argument("--addr", type=lambda s: int(s, 0), default=0x9FFFF000, help="perf-stats block")
    ap.add_argument("--dma-base", type=lambda s: int(s, 0), default=0x41E00000)
    ap.add_argument("--csr-base", type=lambda s: int(s, 0), default=0x44A00000,
                    help="emacZero CSRs (TX: CTRL.tx_en, and the check afterwards)")
    ap.add_argument("--tap", default="xc7a100t")
    ap.add_argument("--chain", type=int, default=4)
    ap.add_argument("--board", default="192.168.237.200")
    ap.add_argument("--bind", default="192.168.237.1")
    ap.add_argument("--control-port", type=int, default=5002)
    ap.add_argument("--tx-listen-port", type=int, default=TX_LISTEN_PORT)
    ap.add_argument("--timeout", type=float, default=2.0)
    ap.add_argument("--rate-mbps", type=float, default=5.0,
                    help="sink rate; below the socket path's ceiling, so that "
                         "exact delivery after recovery is a fair check")
    ap.add_argument("--tx-rate-mbps", type=float, default=20.0,
                    help="TX: the board's send rate during the injection and afterwards")
    args = ap.parse_args()

    scripts = args.emacz_zephyr.resolve() / "scripts"
    sys.path.insert(0, str(scripts))
    import fcapz_jtag
    from read_perf_stats import read_stats

    chan = args.dma_base + CHAN[args.chan]

    def stats():
        return read_stats(args.addr, args.tap, args.chain)

    info = fcapz_jtag.read(args.tap, args.chain, lambda axi: axi.axi_read(args.dma_base + LITE_INFO))
    ring_log2 = (info >> 8) & 0x1F
    stride_log2 = (info >> 13) & 0x7
    if ring_log2 == 0:
        print(f"result=FAIL (LITE_INFO 0x{info:08x}: direct tier, no ring)")
        return 1
    slots = 1 << ring_log2
    slot_bytes = 1 << stride_log2

    def corrupt(axi, ring: int, seq: int) -> int:
        slot = ring + (seq % slots) * slot_bytes
        if args.fault == "desc":
            axi.axi_write(slot + DESC_CONTROL, 0)
        else:
            axi.axi_write(slot + DESC_ADDR, args.decerr_addr)
        return slot

    def inject_rx() -> tuple[int, int] | None:
        """Corrupt the descriptor at PROD - 1; return (seq, slot address)."""
        # one connection, no retry: a rerun could find the slot already changed
        axi = fcapz_jtag.axi(args.tap, args.chain)
        try:
            ring = axi.axi_read(chan + RING_BASE)
            prod = axi.axi_read(chan + PROD) & SEQ_MASK
            done = axi.axi_read(chan + DONE) & SEQ_MASK
            # the core may hold DONE and prefetch DONE + 1; PROD - 1 lies past both
            if not 3 <= (prod - done) & SEQ_MASK <= slots:
                return None
            seq = (prod - 1) & SEQ_MASK
            slot = corrupt(axi, ring, seq)
            # traffic between the reads and the write must not have reached it
            done = axi.axi_read(chan + DONE) & SEQ_MASK
            if not 2 <= (prod - done) & SEQ_MASK <= slots:
                return None
            return seq, slot
        finally:
            axi.close()

    def inject_tx(on_ready) -> tuple[tuple[int, int, int] | None, str]:
        """Hold the MAC's TX, corrupt the descriptor at PROD - 1, release.

        on_ready() starts the board's send once the JTAG connection is up
        (connecting can take longer than the whole send). Returns
        ((seq, slot address, descriptors queued) or None, note); the note
        says why nothing was corrupted, or "STUCK ..." if the MAC's TX
        could not be enabled again.
        """
        axi = fcapz_jtag.axi(args.tap, args.chain)
        try:
            if axi.axi_read(chan + STATUS) & 0x7 != STATE_RUNNING:
                return None, f"TX not running (STATUS 0x{axi.axi_read(chan + STATUS):08x})"
            ctrl = axi.axi_read(args.csr_base + EMZ_CTRL)
            if not ctrl & EMZ_CTRL_TX_EN:
                return None, f"MAC TX disabled (CTRL 0x{ctrl:08x})"
            on_ready()
            # wait for the board's send to move PROD
            prod0 = axi.axi_read(chan + PROD) & SEQ_MASK
            deadline = time.monotonic() + 3.0
            while axi.axi_read(chan + PROD) & SEQ_MASK == prod0:
                if time.monotonic() > deadline:
                    return None, "no TX traffic"
            hit, note = None, "injection did not finish"
            stuck = "STUCK MAC TX state unknown (CTRL not restored)"
            try:
                # the finally covers the disable write too: a JTAG error
                # after it took effect, or Ctrl-C while TX is held
                axi.axi_write(args.csr_base + EMZ_CTRL, ctrl & ~EMZ_CTRL_TX_EN)
                hit, note = corrupt_held(axi)
            except Exception as exc:  # noqa: BLE001 - the MAC is released whatever went wrong
                note = f"injection failed ({exc})"
            finally:
                try:
                    axi.axi_write(args.csr_base + EMZ_CTRL, ctrl)
                    back = axi.axi_read(args.csr_base + EMZ_CTRL)
                    if back & EMZ_CTRL_TX_EN:
                        stuck = ""
                    else:
                        stuck = f"STUCK MAC CTRL 0x{back:08x} after restore"
                except Exception as exc:  # noqa: BLE001 - any failure here leaves TX unknown
                    stuck = f"STUCK MAC TX state unknown ({exc})"
            return hit, stuck or note
        finally:
            axi.close()

    def corrupt_held(axi) -> tuple[tuple[int, int, int] | None, str]:
        """With the MAC's TX held, corrupt PROD - 1 once the queue stops growing.

        The MAC takes no new frame, the shell's FIFO fills, the core stalls
        part-way through DONE (and may hold DONE + 1), and the driver
        queues frames behind it until it has no TX buffer left.
        """
        deadline = time.monotonic() + 2.0
        last = None
        while time.monotonic() < deadline:
            prod = axi.axi_read(chan + PROD) & SEQ_MASK
            done = axi.axi_read(chan + DONE) & SEQ_MASK
            if (prod, done) == last and 3 <= (prod - done) & SEQ_MASK <= slots:
                ring = axi.axi_read(chan + RING_BASE)
                seq = (prod - 1) & SEQ_MASK
                slot = corrupt(axi, ring, seq)
                # the core must not have moved on to the slot meanwhile
                done = axi.axi_read(chan + DONE) & SEQ_MASK
                if 2 <= (prod - done) & SEQ_MASK <= slots:
                    return (seq, slot, (prod - done) & SEQ_MASK), ""
                return None, f"RACE done moved to {done}"
            last = (prod, done)
            time.sleep(0.05)
        return None, "TX did not back up"

    def channel() -> tuple[int, int, int]:
        return fcapz_jtag.read(args.tap, args.chain, lambda axi: (
            axi.axi_read(chan + STATUS), axi.axi_read(chan + ERROR_INFO),
            axi.axi_read(chan + DROP_NORES)))

    def recovered(st: int, err: int) -> bool:
        # RESET clears ERROR_INFO and FAULT_CLASS; a rebuilt channel runs
        return st & 0x7 == STATE_RUNNING and err == 0

    print(f"ring {slots} x {slot_bytes} bytes")
    before = stats()
    if args.chan == "rx":
        hit = inject_rx()
        if hit is None:
            print("result=FAIL (fewer than three RX descriptors posted, or traffic passed the slot)")
            return 1
        print(f"chan=rx fault={args.fault} seq={hit[0]} slot=0x{hit[1]:08x}")
        # A second of traffic walks the ring into the corrupted slot. Frames
        # that arrive while the channel is faulted are lost by design.
        send_udp(args, scripts, 1.0)
    else:
        send = BoardSend(args, TX_DURING_S, args.tx_rate_mbps)
        hit, note = inject_tx(send.start)
        if send.is_alive() or send.ident is not None:
            send.join(TX_DURING_S + 15.0)
        else:
            send.sink.close()
        print(f"during: board send reply={'yes' if send.reply else 'none'} host_received={send.received}")
        if note.startswith("STUCK"):
            print(note)
            print("result=FAIL (MAC TX left disabled)")
            return 1
        if hit is None:
            print(f"result=FAIL ({note})")
            return 1
        print(f"chan=tx fault={args.fault} seq={hit[0]} slot=0x{hit[1]:08x} queued={hit[2]}")

    # recovery takes milliseconds; poll so a slow one is not judged early
    deadline = time.monotonic() + RECOVERY_WAIT_S
    while True:
        status, error_info, drops_faulted = channel()
        if recovered(status, error_info) or time.monotonic() > deadline:
            break
        time.sleep(0.1)
    print(f"{args.chan}_status=0x{status:08x} {args.chan}_error_info=0x{error_info:08x}")

    # A deaf board misses the host's ARP probes; one control round trip
    # settles ARP before the counted window.
    for _ in range(3):
        if control(args, "s") is not None:
            break
    faulted = stats()
    sent = send_udp(args, scripts, 2.0)
    time.sleep(0.2)
    after = stats()
    status, error_info, drops_after = channel()
    if args.chan == "rx":
        tx_ok = control(args, "s") is not None
    else:
        # every datagram the board counts must arrive, once, in order, whole
        r = subprocess.run(
            [sys.executable, str(scripts / "run_tx_accounting.py"), "--csr-base", hex(args.csr_base),
             "--tap", args.tap, "--chain", str(args.chain), "--board", args.board, "--bind", args.bind,
             "--control-port", str(args.control_port), "--listen-port", str(args.tx_listen_port),
             "--rate-mbps", str(args.tx_rate_mbps), "--duration", "2"],
            capture_output=True, text=True, check=False)
        tx_ok = r.returncode == 0
        summary = [ln for ln in r.stdout.splitlines()
                   if ln.startswith(("host_", "board_", "tx_result", "reply="))]
        print("tx_after " + " | ".join(summary))

    rx_dma_failed = after.eth_rx_dma_failed - before.eth_rx_dma_failed
    tx_dma_failed = after.eth_tx_dma_failed - before.eth_tx_dma_failed
    print(f"rx_dma_failed+={rx_dma_failed} tx_dma_failed+={tx_dma_failed}")
    print(f"during_fault sink_packets+={faulted.sink_packets - before.sink_packets} "
          f"eth_rx_errors+={faulted.eth_rx_errors - before.eth_rx_errors} "
          f"rx_dma_failed+={faulted.eth_rx_dma_failed - before.eth_rx_dma_failed} "
          f"tx_dma_failed+={faulted.eth_tx_dma_failed - before.eth_tx_dma_failed}")
    print(f"sent_after={sent} board_after={after.sink_packets - faulted.sink_packets}")
    post = ("mac_rx_frames", "mac_rx_err", "mac_rx_drop", "eth_rx_errors", "net_udp_drop",
            "sink_recv_errors")
    print("post " + " ".join(
        f"{name}+={getattr(after, name) - getattr(faulted, name)}" for name in post)
        + f" core_drop_nores+={(drops_after - drops_faulted) & 0xFFFFFFFF}")

    one_failure = (rx_dma_failed, tx_dma_failed) == ((1, 0) if args.chan == "rx" else (0, 1))
    checks = {
        f"one_{args.chan}_dma_failure": one_failure,
        f"{args.chan}_running": recovered(status, error_info),
        # the zperf client's FIN datagram reaches the sink as well
        "rx_exact_after": after.sink_packets - faulted.sink_packets == sent + 1,
        "tx_after": tx_ok,
    }
    for name, ok in checks.items():
        print(f"{name}={'ok' if ok else 'FAIL'}")
    passed = all(checks.values())
    print(f"result={'PASS' if passed else 'FAIL'}")
    return 0 if passed else 1


if __name__ == "__main__":
    sys.exit(main())
