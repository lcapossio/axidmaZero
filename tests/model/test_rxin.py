# axidmaZero - PKT_RX admission, RX offset accounting and starvation counter tests
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import pytest

from axidmazero_model.mover import Beat, MoverBuild, Window, WriteMover, load_mover
from axidmazero_model.queue import QueueFsm
from axidmazero_model.rxin import DROP, HOLD, MASK64, PLACE, CounterSnapshot, RxInput, rx_actual_bytes


SPEC = load_mover()
MOVE = SPEC.op("MOVE")
STREAM = SPEC.enums["port"]["STREAM"]


def running(drain=True):
    q = QueueFsm("PKT_RX")
    assert q.command("CONFIGURE") and q.command("ENABLE")
    return q, RxInput(q, drain=drain)


def stop(q, rx):
    assert q.command("STOP")
    q.step(mem_quiescent=True, stream_boundary=False, mid_input=rx.mid_packet)
    assert q.state == "QUIESCENT"


# --- resynchronisation must be reachable ----------------------------------------

@pytest.mark.parametrize("drain", [True, False])
def test_source_held_mid_packet_resyncs_after_re_enable(drain):
    # A source holds a middle beat across STOP, RESET and ENABLE. With DRAIN = 0
    # the stopped queue backpressures, but the RUNNING queue must take the tail
    # so the source reaches TLAST; DRAIN cannot hold it there forever.
    q, rx = running(drain)
    assert rx.beat(last=False) == PLACE
    assert q.command("STOP")
    assert rx.beat(last=False) == (DROP if drain else HOLD)     # flush: resync at once
    assert q.resync
    q.step(mem_quiescent=True, stream_boundary=False, mid_input=rx.mid_packet)
    assert q.state == "QUIESCENT"
    assert rx.beat(last=False) == (DROP if drain else HOLD)
    assert [q.command(c) for c in ("RESET", "CONFIGURE", "ENABLE")] == [True] * 3 and q.resync
    assert rx.beat(last=False) == DROP
    assert rx.beat(last=True) == DROP and not q.resync
    assert rx.beat(last=True) == PLACE                          # the next packet is placed
    assert rx.counters() == {"DROP_NORES": 0, "NORES_CYCLES": 0}


def test_fault_mid_packet_held_until_re_enable():
    q, rx = running(drain=False)
    rx.beat(last=False)
    q.fault("AXI_WR_PAYLOAD", mid_input=rx.mid_packet)
    assert q.resync and rx.beat(last=False) == HOLD
    assert [q.command(c) for c in ("RESET", "CONFIGURE", "ENABLE")] == [True] * 3
    assert rx.beat(last=True) == DROP and not q.resync


@pytest.mark.parametrize("drain", [True, False])
def test_truncation_tail_is_taken_while_running(drain):
    q, rx = running(drain)
    rx.beat(last=False)
    rx.truncate()
    assert [rx.beat(last=False, sq_entry=False), rx.beat(last=True, sq_entry=False)] == [DROP, DROP]
    assert rx.nores_cycles == 0 and rx.beat(last=True) == PLACE


# --- NORES_CYCLES and DROP_NORES ------------------------------------------------

@pytest.mark.parametrize("missing", [{"sq_entry": False}, {"cq_credit": False}])
def test_starved_backpressure_counts_every_held_cycle(missing):
    q, rx = running(drain=False)
    assert [rx.beat(last=False, **missing) for _ in range(3)] == [HOLD] * 3
    assert rx.beat(last=False) == PLACE and rx.beat(last=True, **missing) == PLACE
    assert rx.counters() == {"DROP_NORES": 0, "NORES_CYCLES": 3}


@pytest.mark.parametrize("missing", [{"sq_entry": False}, {"cq_credit": False}])
def test_starved_drop_counts_the_whole_packet(missing):
    q, rx = running(drain=True)
    # a resource appearing mid-packet does not rescue a dropped packet
    assert [rx.beat(last=False, **missing), rx.beat(last=False), rx.beat(last=True)] == [DROP] * 3
    assert rx.counters() == {"DROP_NORES": 1, "NORES_CYCLES": 3}
    assert rx.beat(last=True) == PLACE


@pytest.mark.parametrize("drain", [True, False])
def test_not_running_never_counts(drain):
    q = QueueFsm("PKT_RX")
    rx = RxInput(q, drain=drain)
    expect = DROP if drain else HOLD
    for cmd in (None, "CONFIGURE"):                 # DISABLED, CONFIGURED
        if cmd:
            assert q.command(cmd)
        assert rx.beat(last=True, sq_entry=False) == expect
    assert q.command("ENABLE") and q.command("STOP")             # STOPPING
    assert rx.beat(last=True, sq_entry=False) == expect
    q.step(mem_quiescent=True, stream_boundary=False, mid_input=rx.mid_packet)
    assert q.state == "QUIESCENT"
    assert rx.beat(last=True, sq_entry=False) == expect
    assert rx.counters() == {"DROP_NORES": 0, "NORES_CYCLES": 0}


def test_starved_drop_stops_counting_when_the_queue_stops():
    q, rx = running(drain=True)
    rx.beat(last=False, sq_entry=False)
    assert q.command("STOP")
    assert rx.beat(last=False) == DROP and rx.beat(last=True) == DROP
    assert rx.counters() == {"DROP_NORES": 1, "NORES_CYCLES": 1}


def test_packet_dropped_while_stopped_stays_dropped_after_enable():
    q = QueueFsm("PKT_RX")
    rx = RxInput(q, drain=True)
    assert q.command("CONFIGURE")
    assert rx.beat(last=False) == DROP
    assert q.command("ENABLE")
    assert rx.beat(last=True) == DROP and rx.beat(last=True) == PLACE
    assert rx.counters() == {"DROP_NORES": 0, "NORES_CYCLES": 0}


@pytest.mark.parametrize("truncated", [False, True])
def test_stop_starts_resync_before_memory_quiescence(truncated):
    # the source pauses TVALID while the stopping queue still has AXI work:
    # RESYNC must show at once, not at QUIESCENT
    q, rx = running(drain=False)
    rx.beat(last=False)
    if truncated:
        rx.truncate()
    assert q.command("STOP")
    q.step(mem_quiescent=False, stream_boundary=False, mid_input=rx.mid_packet)
    assert q.state == "STOPPING" and q.resync
    assert rx.beat(last=False) == HOLD                  # DRAIN = 0 and not RUNNING
    q.step(mem_quiescent=True, stream_boundary=False, mid_input=rx.mid_packet)
    assert q.state == "QUIESCENT" and q.resync
    assert [q.command(c) for c in ("RESET", "CONFIGURE", "ENABLE")] == [True] * 3
    assert rx.beat(last=True) == DROP and not q.resync and rx.beat(last=True) == PLACE


def test_resync_tail_does_not_count():
    q, rx = running(drain=True)
    rx.beat(last=False)
    stop(q, rx)
    assert [q.command(c) for c in ("RESET", "CONFIGURE", "ENABLE")] == [True] * 3
    assert rx.beat(last=False, sq_entry=False) == DROP and rx.beat(last=True, sq_entry=False) == DROP
    assert rx.counters() == {"DROP_NORES": 0, "NORES_CYCLES": 0}


def test_counter_snapshot_carries_across_bit_31():
    q, rx = running(drain=False)
    rx.nores_cycles = 0xFFFF_FFFE
    rx.beat(last=False, sq_entry=False)
    snap = CounterSnapshot()
    snap.latch(rx.counters())
    assert snap.read("NORES_CYCLES", hi=False) == 0xFFFF_FFFF
    rx.beat(last=False, sq_entry=False)                 # the live counter carries into HI
    assert rx.nores_cycles == 1 << 32
    assert snap.read("NORES_CYCLES", hi=True) == 0      # HI still reads the latch: no tear
    snap.latch(rx.counters())
    assert (snap.read("NORES_CYCLES", hi=False), snap.read("NORES_CYCLES", hi=True)) == (0, 1)
    rx.nores_cycles = MASK64
    rx.beat(last=False, sq_entry=False)
    assert rx.nores_cycles == 0                         # 64-bit wrap


@pytest.mark.parametrize("bits", [32, 48])
def test_narrow_counters_wrap_at_their_width(bits):
    q, rx = running(drain=False)
    rx_n = RxInput(q, drain=False, counter_bits=bits)
    rx_n.nores_cycles = (1 << bits) - 1
    rx_n.beat(last=False, sq_entry=False)
    assert rx_n.nores_cycles == 0                       # wraps at 2^COUNTER_BITS
    snap = CounterSnapshot(bits)
    snap.latch({"NORES_CYCLES": MASK64})                # a wider value is masked to the width
    assert snap.read("NORES_CYCLES", hi=True) == ((1 << bits) - 1) >> 32   # bits above read 0
    assert snap.read("NORES_CYCLES", hi=False) == 0xFFFF_FFFF
    q2, _ = running()
    rx_d = RxInput(q2, drain=True, counter_bits=bits)   # DROP_NORES wraps too
    rx_d.drop_nores = (1 << bits) - 1
    rx_d.beat(last=True, sq_entry=False)
    assert rx_d.drop_nores == 0


def test_no_counters_without_the_capability():
    for drain in (False, True):
        q, _ = running(drain)
        rx0 = RxInput(q, drain=drain, counter_bits=0)
        rx0.beat(last=False, sq_entry=False)
        assert rx0.counters() == {"DROP_NORES": 0, "NORES_CYCLES": 0}
    snap = CounterSnapshot(0)
    snap.latch({"NORES_CYCLES": 5})                     # CNT_SNAPSHOT ignored
    assert snap.read("NORES_CYCLES", hi=False) == 0
    for bad in (16, 65):
        with pytest.raises(ValueError):
            CounterSnapshot(bad)


def test_accepted_reset_clears_counters_not_resync():
    # FAULT mid-packet: the counts so far are cleared by RESET, the
    # resynchronisation survives it (abi.md sections 7 and 12)
    q, rx = running(drain=False)
    rx.beat(last=True)                                  # one packet placed
    rx.beat(last=False, sq_entry=False)                 # starved: counts
    rx.beat(last=False, sq_entry=True)                  # then admitted
    assert rx.counters()["NORES_CYCLES"] == 1
    q.fault("AXI_WR_PAYLOAD", mid_input=rx.mid_packet)
    snap = CounterSnapshot()
    snap.latch(rx.counters())
    assert snap.read("NORES_CYCLES", hi=False) == 1
    assert not q.command("ENABLE") and rx.counters()["NORES_CYCLES"] == 1   # rejected: kept
    assert q.command("RESET")
    snap.clear()                                        # the RESET clears the snapshot too
    assert rx.counters() == {"DROP_NORES": 0, "NORES_CYCLES": 0} and q.resync
    assert snap.read("NORES_CYCLES", hi=False) == 0
    assert [q.command(c) for c in ("CONFIGURE", "ENABLE")] == [True] * 2
    assert rx.beat(last=True) == DROP and not q.resync  # the old tail is still discarded


def test_other_commands_keep_counters():
    q, rx = running(drain=True)
    rx.beat(last=True, sq_entry=False)                  # dropped: DROP_NORES 1
    stop(q, rx)
    assert q.command("ENABLE") and rx.counters()["DROP_NORES"] == 1
    assert not q.command("RESET")                       # RESET from RUNNING is rejected
    assert rx.counters()["DROP_NORES"] == 1
    stop(q, rx)
    assert q.command("RESET") and q.command("CONFIGURE") and rx.counters()["DROP_NORES"] == 0
    assert q.command("ENABLE")
    rx.beat(last=True, cq_credit=False)
    assert rx.counters()["DROP_NORES"] == 1             # counting resumes from 0


def test_rx_input_is_pkt_rx_only():
    with pytest.raises(ValueError):
        RxInput(QueueFsm("FRAME_WR"))
    q, rx = running()
    with pytest.raises(ValueError):
        rx.truncate()                                   # between packets


# --- RX offset accounting -------------------------------------------------------

def test_window_denied_packet_reports_bytes_taken():
    # a WINDOW result consumes its source and writes nothing; BYTES counts
    # consumed bytes, so ACTUAL_BYTES is the bytes taken (abi.md section 9)
    mem = bytearray(1 << 16)
    w = WriteMover(mem, MoverBuild(dw_bytes=8, max_burst=16, addr_bits=32, dre=False),
                   windows=[Window(0x2000, 0x2FFF)])
    w.feed(STREAM, 0, [Beat(bytes(2) + bytes([0xAA]) * 6, end=True)])       # offset 2 + 6 bytes
    (res,) = w.run({"OP": MOVE, "ADDR": 0x1000, "LEN": 64})
    assert res["WINDOW"] == 1 and res["BYTES"] == 8 and w.xfers == [] and not any(mem)
    assert rx_actual_bytes([res["BYTES"]], 2) == 6


def test_window_denied_flushed_packet_reports_bytes_taken():
    # STOP flushes a window-denied command after it took the first beat
    w = WriteMover(bytearray(1 << 16), MoverBuild(dw_bytes=8, max_burst=16, addr_bits=32, dre=False),
                   windows=[Window(0x2000, 0x2FFF)])
    w.feed(STREAM, 0, [Beat(bytes(2) + bytes([0xAA]) * 6)])                 # no END yet
    cmd = {"OP": MOVE, "ADDR": 0x1000, "LEN": 64}
    assert w.run(cmd) == []
    w.flush.add(0)
    (res,) = w.run(cmd)
    assert (res["WINDOW"], res["FLUSHED"], res["BYTES"]) == (1, 1, 8) and w.xfers == []
    assert rx_actual_bytes([res["BYTES"]], 2) == 6


def test_write_error_on_truncated_packet_reports_bytes_taken():
    # truncation and a payload write error together: ERROR takes precedence,
    # ACTUAL_BYTES is what was taken for the buffer, not what is in memory
    w = WriteMover(bytearray(1 << 16), MoverBuild(dw_bytes=8, max_burst=16, addr_bits=32, dre=False),
                   errors={0x1000: "SLVERR"})
    w.feed(STREAM, 0, [Beat(bytes(2) + bytes([0xAA]) * 6), Beat(bytes([0xBB]) * 8, end=True)])
    (res,) = w.run({"OP": MOVE, "ADDR": 0x1000, "LEN": 8, "TRUNC": 1})
    assert res["RESP"] == SPEC.enums["resp"]["SLVERR"] and res["DROP"] == 1 and res["BYTES"] == 8
    assert rx_actual_bytes([res["BYTES"]], 2) == 6


@pytest.mark.parametrize("cmds,offset,actual", [
    ([0], 2, 0),            # STOP/FAULT before the first beat: nothing written, no underflow
    ([0, 0], 2, 0),         # spill commands after a flushed first command
    ([2], 2, 0),            # an empty packet: only the offset bytes
    ([8], 2, 6),
    ([6, 8, 3], 2, 15),     # spill: later buffers carry no offset
    ([4], 0, 4),
])
def test_rx_actual_bytes(cmds, offset, actual):
    assert rx_actual_bytes(cmds, offset) == actual


@pytest.mark.parametrize("cmds,offset", [
    ([1], 2),               # part of the offset: it sits in one beat, so impossible
    ([0, 4], 2),            # a command after a flushed one wrote bytes
    ([], 2),
])
def test_rx_actual_bytes_rejects_impossible_results(cmds, offset):
    with pytest.raises(ValueError):
        rx_actual_bytes(cmds, offset)
