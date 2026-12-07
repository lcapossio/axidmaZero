# axidmaZero - queue state machine, ledger and publication order tests
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import pytest

from axidmazero_model import load_abi
from axidmazero_model.ledger import COMPLETED, IN_HARDWARE, UNFETCHED, classify, reclaimable
from axidmazero_model.pubcheck import PublicationError, check
from axidmazero_model.queue import CqCredits, CqPublisher, FaultRecord, QueueConfig, QueueFsm, config_valid


def run(fsm, *cmds, **kw):
    return [fsm.command(c, **kw) for c in cmds]


def test_normal_lifecycle():
    q = QueueFsm()
    assert q.shadow_writable()
    assert run(q, "CONFIGURE", "ENABLE", "STOP") == [True] * 3
    assert q.state == "STOPPING"
    q.step(mem_quiescent=False, stream_boundary=True)
    assert q.state == "STOPPING"
    q.step(mem_quiescent=True, stream_boundary=True)
    assert q.state == "QUIESCENT" and q.stopped_irq
    assert run(q, "ENABLE", "STOP") == [True, True]
    q.step(mem_quiescent=True, stream_boundary=True)
    assert run(q, "RESET") == [True] and q.state == "DISABLED"


# docs/abi.md section 12: every legal (state, command) pair and its target
LEGAL = {
    ("DISABLED", "CONFIGURE"): "CONFIGURED",
    ("CONFIGURED", "ENABLE"): "RUNNING", ("QUIESCENT", "ENABLE"): "RUNNING",
    ("RUNNING", "STOP"): "STOPPING",
    ("CONFIGURED", "RESET"): "DISABLED", ("QUIESCENT", "RESET"): "DISABLED",
    ("FAULT", "RESET"): "DISABLED",
}
ABI = load_abi()
MATRIX = [(st, c) for st in ABI.enums["qstate"].values for c in ABI.enums["qcmd"].values]


@pytest.mark.parametrize("state,cmd", MATRIX)
def test_command_matrix(state, cmd):
    q = QueueFsm()
    q.state = state
    ok = q.command(cmd, mem_quiescent=True)
    if cmd == "NOP":
        assert ok and q.state == state and not q.cmd_err
    elif (state, cmd) in LEGAL:
        assert ok and not q.cmd_err and q.state == LEGAL[(state, cmd)]
    else:
        assert not ok and q.cmd_err and q.state == state


def test_configure_rejects_bad_config():
    q = QueueFsm()
    assert not q.command("CONFIGURE", config_ok=False)
    assert q.state == "DISABLED" and q.cmd_err


def test_fault_reset_requires_memory_quiescence():
    q = QueueFsm()
    run(q, "CONFIGURE", "ENABLE")
    q.fault("AXI_RD_SQ")
    assert q.state == "FAULT" and q.fault_irq and q.fault_class == "AXI_RD_SQ"
    assert not q.command("RESET", mem_quiescent=False)
    assert q.command("RESET", mem_quiescent=True) and q.state == "DISABLED"


def test_config_validation():
    ok = QueueConfig(sq_base=0x1000, cq_base=0x2000, status_addr=0x3000, sq_log2=4, cq_log2=4)
    assert config_valid(ok, 32, 16)
    assert not config_valid(QueueConfig(sq_base=0x1020, cq_base=0x2000, status_addr=0x3000), 32, 16)
    assert not config_valid(QueueConfig(sq_base=0x1000, cq_base=0x2000, status_addr=0x3000, sq_log2=3), 32, 16)
    assert not config_valid(QueueConfig(sq_base=0x1000, cq_base=0x2000, status_addr=0x3000, cq_log2=17), 32, 16)
    assert not config_valid(QueueConfig(sq_base=(1 << 32) - 256, cq_base=0x2000, status_addr=0x3000), 32, 16)
    assert config_valid(QueueConfig(sq_base=(1 << 32), cq_base=0x2000, status_addr=0x3000), 64, 16)


def test_config_uses_entry_size_of_queue_type():
    # 16 entries at 0xFFFFFE00: 512 B packet SQ fits a 32-bit space, a 2 KiB frame SQ does not
    top = dict(sq_base=0xFFFFFE00, cq_base=0x2000, status_addr=0x3000)
    assert config_valid(QueueConfig(**top, qtype="PKT_RX"), 32, 16)
    assert not config_valid(QueueConfig(**top, qtype="FRAME_WR"), 32, 16)
    cq_top = dict(sq_base=0x1000, cq_base=(1 << 32) - (ABI.frame_cq.nbytes << 4), status_addr=0x3000)
    assert config_valid(QueueConfig(**cq_top, qtype="FRAME_RD"), 32, 16)


# --- ledger -------------------------------------------------------------------

def test_classify_across_wrap():
    p, c = 3, 0xFFFFFFFE          # entries ...FE, ...FF fetched? no: consumer is FE
    assert classify(0xFFFFFFFE, c, p, set()) == UNFETCHED
    assert classify(2, c, p, set()) == UNFETCHED
    assert classify(0xFFFFFFFD, c, p, set()) == IN_HARDWARE
    assert classify(0xFFFFFFFD, c, p, {0xFFFFFFFD}) == COMPLETED


def test_reclaim_rules():
    kw = dict(sq_consumer=5, sq_producer=8, completed={0, 1, 2})
    assert reclaimable(1, state="RUNNING", mem_quiescent=False, **kw)        # (a) completed
    assert reclaimable(1, state="FAULT", mem_quiescent=False, **kw)          # (a) is irrevocable
    assert not reclaimable(3, state="RUNNING", mem_quiescent=False, **kw)    # in hardware
    assert not reclaimable(6, state="RUNNING", mem_quiescent=False, **kw)    # may be fetched
    # unfetched but still owned: ENABLE would resume fetching it
    assert not reclaimable(6, state="QUIESCENT", mem_quiescent=True, **kw)
    assert not reclaimable(6, state="FAULT", mem_quiescent=True, **kw)
    assert not reclaimable(3, state="FAULT", mem_quiescent=True, **kw)
    assert reclaimable(3, state="DISABLED", mem_quiescent=True, **kw)        # (b) after RESET
    assert reclaimable(6, state="DISABLED", mem_quiescent=True, **kw)


def test_reuse_then_enable_is_impossible():
    # the review counterexample: stopped with consumer 5, producer 8
    q = QueueFsm()
    run(q, "CONFIGURE", "ENABLE", "STOP")
    q.step(mem_quiescent=True, stream_boundary=True)
    kw = dict(sq_consumer=5, sq_producer=8, completed=set())
    assert not reclaimable(6, state=q.state, mem_quiescent=True, **kw)
    assert q.command("RESET") and reclaimable(6, state=q.state, mem_quiescent=True, **kw)


# --- stream boundaries on STOP / FAULT ---------------------------------------

def test_output_queue_stop_waits_for_stream_boundary():
    q = QueueFsm("PKT_TX")
    run(q, "CONFIGURE", "ENABLE", "STOP")
    q.step(mem_quiescent=True, stream_boundary=False)
    assert q.state == "STOPPING"
    q.step(mem_quiescent=True, stream_boundary=True)
    assert q.state == "QUIESCENT"


@pytest.mark.parametrize("qtype", ["PKT_RX", "FRAME_WR"])
def test_input_queue_stop_does_not_wait_for_tlast(qtype):
    # a source that never sends TLAST must not block STOP
    q = QueueFsm(qtype)
    run(q, "CONFIGURE", "ENABLE", "STOP")
    q.step(mem_quiescent=True, stream_boundary=False, mid_input=True)
    assert q.state == "QUIESCENT" and q.resync
    # the tail is discarded even across RESET and re-ENABLE
    assert run(q, "RESET", "CONFIGURE", "ENABLE") == [True] * 3 and q.resync
    q.input_boundary()
    assert not q.resync


def test_input_fault_mid_packet_resyncs():
    q = QueueFsm("PKT_RX")
    run(q, "CONFIGURE", "ENABLE")
    q.fault("AXI_WR_PAYLOAD", mid_input=True)
    assert q.state == "FAULT" and q.resync


# --- publication order ----------------------------------------------------------

GOOD = [("arm", 0), ("payload_done", 0), ("cq_done", 0, 0), ("payload_done", 1), ("cq_done", 1, 1),
        ("status_done", 2), ("irq",), ("arm", 1), ("irq",)]


def test_good_trace():
    check(GOOD)


@pytest.mark.parametrize("trace,msg", [
    ([("cq_done", 0, 0)], "before payload"),
    ([("payload_done", 0), ("status_done", 1)], "before CQ"),
    ([("arm", 0), ("payload_done", 0), ("cq_done", 0, 0), ("irq",)], "nothing published"),
    ([("payload_done", 0), ("cq_done", 0, 0), ("status_done", 1), ("irq",)], "not armed"),
    ([("arm", 0), ("payload_done", 0), ("cq_done", 0, 0), ("status_done", 1), ("irq",), ("irq",)],
     "not armed"),
    ([("arm", 1), ("payload_done", 0), ("cq_done", 0, 0), ("status_done", 1), ("irq",)],
     "nothing published"),
])
def test_bad_traces(trace, msg):
    with pytest.raises(PublicationError, match=msg):
        check(trace)


@pytest.mark.parametrize("trace,msg", [
    # two CQ entries for the same SQ entry
    ([("payload_done", 0), ("cq_done", 0, 0), ("cq_done", 1, 0)], "reports SQ 0"),
    # CQ entry written twice
    ([("payload_done", 0), ("cq_done", 0, 0), ("cq_done", 0, 0)], "written twice"),
    ([("payload_done", 0), ("cq_done", 0, 0), ("status_done", 1), ("cq_done", 0, 0)], "written twice"),
    # issued before the payload retired, even if acknowledged after it
    ([("cq_issue", 0, 0), ("payload_done", 0), ("cq_done", 0, 0)], "issued before payload"),
    ([("payload_done", 0), ("status_issue", 1), ("cq_done", 0, 0), ("status_done", 1)],
     "issued before CQ"),
])
def test_bad_traces_identity_and_issue(trace, msg):
    with pytest.raises(PublicationError, match=msg):
        check(trace)


def test_trace_across_32bit_wrap_with_start_position():
    sq0, cq0 = 0xFFFFFFFE, 0xFFFFFFFC
    t = []
    for k in range(4):
        sq, cq = (sq0 + k) & 0xFFFFFFFF, (cq0 + k) & 0xFFFFFFFF
        t += [("payload_done", sq), ("cq_issue", cq, sq), ("cq_done", cq, sq)]
    t += [("status_issue", 0), ("status_done", 0), ("arm", 0xFFFFFFFC), ("irq",)]
    check(t, sq_start=sq0, cq_start=cq0)


def test_status_never_moves_backwards():
    t = [("payload_done", 0), ("cq_done", 0, 0), ("payload_done", 1), ("cq_done", 1, 1),
         ("status_done", 2), ("status_done", 1)]
    with pytest.raises(PublicationError, match="backwards"):
        check(t)


# --- CQ credits (abi.md section 9, TX packet admission) ---------------------

def test_cq_reservation_stalls_on_partly_full_cq():
    cq = CqCredits(16)
    assert cq.publish(14, reserved=False)              # 14 entries not consumed yet
    assert not cq.reserve(3)                           # 3-segment packet: admission stalls
    cq.consume(1)
    assert cq.reserve(3) and cq.free == 0


def test_cq_reservations_never_share_slots():
    cq = CqCredits(8)
    assert cq.reserve(5)
    assert not cq.reserve(4)                           # only 3 left for the second packet
    assert cq.reserve(3)
    assert not cq.publish(1, reserved=False)           # an RX/ABORTED entry waits for space
    assert cq.reserved + cq.published <= cq.entries


def test_cq_reserved_packet_publishes_without_waiting():
    cq = CqCredits(4)
    assert cq.reserve(4)                               # admitted: payload may now be read
    assert cq.publish(4, reserved=True)                # completed (or ABORTED by STOP)
    assert cq.free == 0 and cq.published == 4
    cq.consume(4)
    assert cq.free == 4


def test_cq_admission_in_sq_order_prevents_inversion():
    # 15 of 16 entries unconsumed; packet A (16 segments) is older than B (1)
    cq = CqCredits(16)
    cq.publish(15, reserved=False)
    bypass = CqCredits(16)
    bypass.publish(15, reserved=False)
    assert bypass.reserve(1)                           # B bypassing A takes the last slot...
    bypass.consume(15)
    assert not bypass.reserve(16)                      # ...and A can never fit: deadlock
    waiting = [16, 1]
    assert cq.admit(waiting) == 0 and cq.free == 1     # A stalls, and so does B
    cq.consume(15)
    assert cq.admit(waiting) == 1 and waiting == [1]   # A first
    cq.publish(16, reserved=True)
    cq.consume(16)
    assert cq.admit(waiting) == 1 and waiting == []


@pytest.mark.parametrize("op", ["reserve", "publish", "cancel", "consume"])
def test_cq_rejects_negative_counts(op):
    cq = CqCredits(16)
    cq.reserve(2)
    cq.publish(2, reserved=False)
    args = (-1, False) if op == "publish" else (-1,)
    with pytest.raises(ValueError):
        getattr(cq, op)(*args)
    assert (cq.reserved, cq.published, cq.free) == (2, 2, 12)


def test_cq_consumer_wrap_with_live_reservations():
    cq, consumer = CqCredits(16), 0xFFFF_FFFC
    cq.reserve(4)
    cq.publish(10, reserved=False)
    new = (consumer + 10) & 0xFFFF_FFFF                 # CQ_CONSUMER wraps through zero
    cq.consume((new - consumer) % (1 << 32))
    assert (cq.reserved, cq.published, cq.free) == (4, 0, 12)


def test_fault_keeps_the_publication_prefix():
    # entries 0..4; entry 2 faults. 0, 1 and the ERROR entry 2 stay owed and
    # wait for CQ space; 3 and 4 are cancelled and never written
    cq = CqCredits(4)
    cq.publish(3, reserved=False)
    pub = CqPublisher(cq)
    pub.complete(3)
    pub.fault(2)
    assert pub.owed == 3                               # 0..2 owed before they complete; 3 cancelled
    for seq in (1, 2, 0):
        pub.complete(seq)
    assert pub.step() == 1 and pub.owed == 3           # one free slot; two entries + status wait
    cq.consume(3)
    assert pub.step() == 2 and pub.next_seq == 3
    pub.complete(4)                                    # completes late: still cancelled
    pub.status_written()
    assert pub.owed == 0 and pub.step() == 0


def test_fault_owes_unfinished_prefix_entries():
    # no entry completed yet: the queue must not look quiescent
    pub = CqPublisher(CqCredits(16))
    assert pub.fault(2) and pub.owed == 3
    pub.complete(0)
    pub.complete(1)
    pub.step()
    assert pub.owed == 2                               # entry 2 + status
    pub.complete(2)
    pub.step()
    pub.status_written()
    assert pub.owed == 0


def test_fault_without_sq_entry_owes_completed_only():
    pub = CqPublisher(CqCredits(16))
    pub.complete(0)
    pub.complete(1)
    pub.fault(None)                                    # e.g. WATCHDOG
    pub.complete(2)                                    # in progress at the fault: cancelled
    assert pub.owed == 2 and pub.step() == 2


def test_fault_without_sq_entry_cancels_after_a_gap():
    # entry 1 completed, entry 0 still running: nothing is contiguous, so
    # nothing is owed, and both entries are cancelled (RESET reclaims them)
    for first in (0, 0xFFFF_FFFF):
        pub = CqPublisher(CqCredits(16), first_seq=first)
        pub.complete(first + 1)
        assert pub.fault(None) and pub.owed == 0
        pub.complete(first)
        assert pub.step() == 0 and pub.owed == 0


def test_fault_record_is_global_and_separate_from_queues():
    rec, q0, q1 = FaultRecord(), QueueFsm(), QueueFsm()
    for q in (q0, q1):
        q.command("CONFIGURE")
        q.command("ENABLE")
    p0, p1 = CqPublisher(CqCredits(16)), CqPublisher(CqCredits(16))
    q0.fault("DESC_MALFORMED")
    p0.fault(10)
    assert rec.record(0, "DESC_MALFORMED", 10)
    q1.fault("AXI_RD_PAYLOAD")
    p1.fault(20)
    assert not rec.record(1, "AXI_RD_PAYLOAD", 20)            # queue 0 keeps the record
    assert rec.overflow and rec.queue == 0
    assert q1.fault_irq and q1.fault_class == "AXI_RD_PAYLOAD"  # queue 1 still notified
    assert q0.fault_class == rec.cls                           # same event, same class


def test_late_fault_after_clear_refills_record_only():
    rec, q = FaultRecord(), QueueFsm()
    q.command("CONFIGURE")
    q.command("ENABLE")
    pub = CqPublisher(CqCredits(16))
    q.fault("DESC_MALFORMED")
    pub.fault(3)
    rec.record(0, "DESC_MALFORMED", 3)
    rec.write(1)                                               # VALID W1C: re-arm
    q.fault_irq = False                                        # software acknowledged it
    q.fault("AXI_WR_PAYLOAD")                                  # an accepted write fails late
    assert not pub.fault(None) and pub.end == 4                # boundary unchanged
    assert rec.record(0, "AXI_WR_PAYLOAD") and rec.cls == "AXI_WR_PAYLOAD"
    assert not q.fault_irq and q.fault_class == "DESC_MALFORMED"


def test_q_cfg_fields_need_their_capability():
    rings = dict(sq_base=0x1000, cq_base=0x2000, status_addr=0x3000)
    rx = dict(rings, qtype="PKT_RX")
    assert not config_valid(QueueConfig(**rings, nonhalt=True), 32, 16)
    assert config_valid(QueueConfig(**rings, nonhalt=True), 32, 16, caps=frozenset({"NONHALT"}))
    assert not config_valid(QueueConfig(**rx, rx_policy=1), 32, 16)
    assert config_valid(QueueConfig(**rx, rx_policy=1), 32, 16, caps=frozenset({"RX_SPILL"}))
    assert not config_valid(QueueConfig(**rx, rx_policy=2), 32, 16, caps=frozenset({"RX_SPILL"}))
    assert not config_valid(QueueConfig(**rx, rx_offset=2), 32, 16)
    assert config_valid(QueueConfig(**rx, rx_offset=2), 32, 16, caps=frozenset({"RX_OFFSET"}))
    off = frozenset({"RX_OFFSET"})
    # whole stream beats of offset (no shifter), inside one payload word,
    # and encodable in the 3-bit field
    assert not config_valid(QueueConfig(**rx, rx_offset=1), 32, 16, caps=off, st_bytes=2)
    assert config_valid(QueueConfig(**rx, rx_offset=2), 32, 16, caps=off, st_bytes=2, mm_bytes=4)
    assert not config_valid(QueueConfig(**rx, rx_offset=4), 32, 16, caps=off, mm_bytes=4)
    assert config_valid(QueueConfig(**rx, rx_offset=7), 32, 16, caps=off)
    for bad in (-1, 8, 64):
        assert not config_valid(QueueConfig(**rx, rx_offset=bad), 32, 16, caps=off, st_bytes=1, mm_bytes=128)
    # RX fields are ignored by a TX queue (Q_CFG resets with DRAIN set)
    assert config_valid(QueueConfig(**rings, rx_policy=3, rx_offset=5), 32, 16)


@pytest.mark.parametrize("cmds", [("CONFIGURE",), ("CONFIGURE", "ENABLE", "STOP")])
def test_illegal_doorbell_faults_an_idle_queue(cmds):
    q = QueueFsm()
    run(q, *cmds)
    q.step(mem_quiescent=True, stream_boundary=True)
    assert q.state in ("CONFIGURED", "QUIESCENT")
    with pytest.raises(ValueError):
        q.fault("AXI_RD_PAYLOAD")                              # no AXI work here
    q.fault("SEQ_ILLEGAL")
    assert q.state == "FAULT" and q.fault_irq and q.fault_class == "SEQ_ILLEGAL"
    assert not q.command("ENABLE")
    assert q.command("RESET", mem_quiescent=True)


def test_disabled_queue_cannot_fault():
    q = QueueFsm()
    with pytest.raises(ValueError):
        q.fault("SEQ_ILLEGAL")                                 # doorbells are ignored
    assert q.state == "DISABLED" and not q.fault_irq


def test_fault_needs_a_fault_class():
    q = QueueFsm()
    run(q, "CONFIGURE", "ENABLE")
    for bad in ("ABORTED", "NOT_A_CLASS"):
        with pytest.raises(ValueError):
            q.fault(bad)
    assert q.state == "RUNNING" and not q.fault_irq


@pytest.mark.parametrize("value,strobe,valid,overflow", [
    (0x1, 0xF, False, True),                           # VALID only: OVERFLOW stays
    (0x2, 0xF, True, False),                           # OVERFLOW only
    (0x0, 0xF, True, True),                            # zero clears nothing
    (0x3, 0xE, True, True),                            # byte 0 not strobed
    (0xFFFF_FFF3, 0x1, False, False),                  # both; read-only bits ignored
])
def test_fault_record_w1c_writes(value, strobe, valid, overflow):
    rec = FaultRecord()
    rec.record(0, "DESC_MALFORMED", 7)
    rec.record(1, "AXI_RD_PAYLOAD", 9)
    rec.write(value, strobe)
    assert (rec.valid, rec.overflow) == (valid, overflow)
    assert (rec.queue, rec.cls, rec.seq) == (0, "DESC_MALFORMED", 7)   # read-only, kept
    late = rec.record(2, "WATCHDOG")
    assert late == (not valid) and rec.queue == (2 if late else 0)


def test_fault_boundary_is_latched():
    pub = CqPublisher(CqCredits(16))
    assert pub.fault(1) and not pub.fault(3)           # a later fault moves nothing
    for seq in range(4):
        pub.complete(seq)
    assert pub.step() == 2 and pub.next_seq == 2
    pub = CqPublisher(CqCredits(16))
    pub.fault(3)
    pub.complete(3)
    assert not pub.fault(1) and 3 in pub.done          # the first ERROR entry stays owed
    pub = CqPublisher(CqCredits(16))
    pub.write_failed()
    assert not pub.fault(0)
    pub.complete(0)
    assert pub.step() == 0 and pub.owed == 0           # failed publication is terminal


def test_publisher_wraps_sequences():
    pub = CqPublisher(CqCredits(16), first_seq=0xFFFF_FFFE)
    for seq in (0xFFFF_FFFE, 0xFFFF_FFFF, 0):
        pub.complete(seq)
    assert pub.step() == 3 and pub.next_seq == 1
    pub = CqPublisher(CqCredits(16), first_seq=0xFFFF_FFFE)
    pub.fault(0)                                       # FE and FF are older than 0
    assert pub.owed == 3
    for seq in (0xFFFF_FFFE, 0xFFFF_FFFF, 0, 1):
        pub.complete(seq)
    assert pub.step() == 3 and 1 not in pub.done


def test_failed_cq_write_cancels_the_rest():
    cq = CqCredits(8)
    pub = CqPublisher(cq)
    assert cq.admit([2]) == 1
    pub.complete(0, reserved=True)
    pub.complete(1, reserved=True)
    pub.fault(1)
    pub.write_failed()                                 # e.g. DECERR on the CQ write
    assert pub.owed == 0 and cq.free == 8              # RESET reclaims entries 0 and 1


def test_cq_fault_cancels_reservation():
    cq = CqCredits(4)
    cq.reserve(3)
    cq.cancel(3)
    assert cq.free == 4
    with pytest.raises(ValueError):
        cq.publish(1, reserved=True)
    with pytest.raises(ValueError):
        cq.consume(1)
