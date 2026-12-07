# axidmaZero - TX completion model tests
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import random

import pytest
from axidmazero_model import ABI, load_abi
from axidmazero_model.pubcheck import PublicationError, check
from axidmazero_model.queue import CqCredits, CqPublisher
from axidmazero_model.seq import MASK32
from axidmazero_model.txcpl import SENT, Segment, TxCompleter, tx_entries

ABI_ = load_abi()


def flags(e):
    word = e["STATUS"]
    return {f.name for f in ABI_.cq_status if f.name != "CLASS" and f.get(word)}


def cls(e):
    return ABI.field_of(ABI_.cq_status, "CLASS").get(e["STATUS"])


def packet(first, lengths):
    n = len(lengths)
    return [Segment(first + i, cookie=0x100 + first + i, sop=i == 0, eop=i == n - 1, nbytes=ln)
            for i, ln in enumerate(lengths)]


def queue(entries=64, **kw):
    credits = CqCredits(entries)
    return credits, TxCompleter(CqPublisher(credits), **kw)


def admit(credits, tx, segs):
    assert credits.reserve(len(segs))
    tx.admit(segs)
    return segs


def read_all(tx, segs, err=None):
    tx.issue()
    for s in segs:
        tx.result(s.seq, s.nbytes, err.get(s.seq) if err else None)


def test_sent_packets_complete_in_order():
    credits, tx = queue(epoch=3)
    a = admit(credits, tx, packet(0, [60]))
    b = admit(credits, tx, packet(1, [100, 200, 40]))
    read_all(tx, a)
    read_all(tx, b)
    assert tx.step() == []                       # nothing before done
    tx.done(False, 60)
    tx.done(False, 340)
    out = tx.step()
    assert [e["SQ_SEQ"] for e in out] == [0, 1, 2, 3]
    assert [e["CQ_SEQ"] for e in out] == [0, 1, 2, 3]
    assert tx.published() == 4
    assert [flags(e) for e in out] == [{"SOF", "EOF"}, {"SOF"}, set(), {"EOF"}]
    assert [e["ACTUAL_BYTES"] for e in out] == [60, 100, 200, 40]
    assert [e["PACKET_BYTES"] for e in out] == [60, 0, 0, 340]   # EOF entry only
    assert all(e["EPOCH"] == 3 and e["METADATA"] == 0 for e in out)
    assert out[1]["COOKIE"] == 0x101
    assert credits.reserved == 0 and credits.published == 4


def test_done_before_results_waits_for_them():
    credits, tx = queue()
    admit(credits, tx, packet(0, [64, 64]))
    tx.issue()
    tx.result(0, 64)
    tx.done(False, 128)                          # the TLAST left before the last result
    assert tx.step() == []
    tx.result(1, 64)
    assert len(tx.step()) == 2


def test_saf_read_error_faults_at_the_failing_segment():
    """SAF drop without NONHALT: older segments ABORTED, the failing one
    ERROR only, younger ones and younger packets cancelled; an older packet
    on the stream finishes."""
    credits, tx = queue()
    a = admit(credits, tx, packet(0, [60]))
    b = admit(credits, tx, packet(1, [64, 64, 64]))
    admit(credits, tx, packet(4, [60]))
    read_all(tx, a)
    read_all(tx, b, err={2: "AXI_RD_PAYLOAD"})
    tx.done(False, 60)                           # a was already on the stream
    tx.done(True)                                # b: error drop (flush too)
    out = tx.step()
    assert [e["SQ_SEQ"] for e in out] == [0, 1, 2]
    assert flags(out[0]) == {"SOF", "EOF"}
    assert flags(out[1]) == {"SOF", "ABORTED"} and out[1]["ACTUAL_BYTES"] == 64
    assert flags(out[2]) == {"ERROR"} and cls(out[2]) == ABI_.enums["errclass"]["AXI_RD_PAYLOAD"]
    with pytest.raises(AssertionError):
        tx.issue()                               # c: no payload work after FAULT
    assert tx.packets == [] and tx.step() == []  # c was never issued: cancelled
    assert credits.reserved == 0 and tx.pub.owed == 1   # the status write


def test_saf_read_error_with_nonhalt_is_a_packet_result():
    credits, tx = queue(nonhalt=True)
    b = admit(credits, tx, packet(0, [64, 64, 64]))
    c = admit(credits, tx, packet(3, [60]))
    read_all(tx, b, err={1: "AXI_RD_PAYLOAD"})
    read_all(tx, c)
    tx.done(True)
    tx.done(False, 60)
    out = tx.step()
    assert [flags(e) for e in out] == [{"SOF"}, {"ERROR"}, {"EOF"}, {"SOF", "EOF"}]
    assert out[2]["PACKET_BYTES"] == 0 and out[3]["PACKET_BYTES"] == 60
    assert not tx.faulted and credits.reserved == 0


def test_cut_through_read_error_on_the_stream():
    """Without SAF the packet is already on the stream: its older segments
    report their own result, the failing one ERROR, the rest cancelled."""
    credits, tx = queue()
    b = admit(credits, tx, packet(0, [64, 64, 64]))
    read_all(tx, b, err={1: "AXI_RD_PAYLOAD"})
    tx.done(False, 192)
    out = tx.step()
    assert [flags(e) for e in out] == [{"SOF"}, {"ERROR"}]
    assert credits.reserved == 0


def test_flush_aborts_an_older_packet_not_yet_on_the_stream():
    credits, tx = queue()
    a = admit(credits, tx, packet(0, [60, 60]))
    b = admit(credits, tx, packet(2, [60]))
    read_all(tx, a)
    read_all(tx, b, err={2: "AXI_RD_PAYLOAD"})   # b faults while a waits in the buffer
    tx.done(True)                                # flush drops a
    tx.done(True)
    out = tx.step()
    assert [flags(e) for e in out] == [{"SOF", "ABORTED"}, {"EOF", "ABORTED"}, {"SOF", "EOF", "ERROR"}]
    assert [e["ACTUAL_BYTES"] for e in out] == [60, 60, 60]   # their reads finished
    assert out[1]["PACKET_BYTES"] == 0


def test_rejection_aborts_admitted_packets_without_reads():
    """A validation fault in a younger packet: an admitted packet none of
    whose reads were issued completes ABORTED with no bytes (rsv_undo);
    the rejected packet's earlier segments are ABORTED too."""
    credits, tx = queue()
    a = admit(credits, tx, packet(0, [60]))
    admit(credits, tx, packet(1, [60]))
    read_all(tx, a)
    tx.reject(packet(2, [64, 64, 64])[:2], "DESC_UNSUPPORTED")
    tx.done(False, 60)                           # a was on the stream
    out = tx.step()
    assert [e["SQ_SEQ"] for e in out] == [0, 1, 2, 3]
    assert flags(out[0]) == {"SOF", "EOF"}
    assert flags(out[1]) == {"SOF", "EOF", "ABORTED"} and out[1]["ACTUAL_BYTES"] == 0
    assert flags(out[2]) == {"SOF", "ABORTED"} and out[2]["ACTUAL_BYTES"] == 0
    assert flags(out[3]) == {"ERROR"} and cls(out[3]) == ABI_.enums["errclass"]["DESC_UNSUPPORTED"]
    assert credits.reserved == 0 and credits.published == 4


def test_later_error_in_an_owed_packet_is_reported():
    """The first fault decides; a later read error of an owed older entry
    still shows in its own CQ entry."""
    credits, tx = queue()
    admit(credits, tx, packet(0, [60]))
    tx.issue()
    tx.reject(packet(1, [60]), "DESC_MALFORMED")
    tx.result(0, 0, "AXI_RD_PAYLOAD")
    assert tx.fault_seq == 1
    tx.done(True)
    out = tx.step()
    assert flags(out[0]) == {"SOF", "EOF", "ABORTED", "ERROR"}
    assert flags(out[1]) == {"SOF", "EOF", "ERROR"}


def test_fault_without_sq_entry_cancels_unfinished_packets():
    credits, tx = queue()
    a = admit(credits, tx, packet(0, [60]))
    b = admit(credits, tx, packet(1, [60]))
    read_all(tx, a)
    read_all(tx, b)
    tx.done(False, 60)
    tx.fault(None)                               # WATCHDOG: only a is owed
    tx.done(True)
    out = tx.step()
    assert [e["SQ_SEQ"] for e in out] == [0]
    assert credits.reserved == 0


def test_stop_aborts_fetched_segments_of_an_unfinished_packet():
    credits, tx = queue()
    a = admit(credits, tx, packet(0, [60]))
    read_all(tx, a)
    open_pkt = packet(1, [64, 64, 64])[:2]       # EOP never published
    tx.stop_unadmitted(open_pkt)                 # admitted packets still go out
    assert tx.step() == []
    tx.done(False, 60)
    out = tx.step()
    assert [flags(e) for e in out] == [{"SOF", "EOF"}, {"SOF", "ABORTED"}, {"ABORTED"}]
    assert [e["ACTUAL_BYTES"] for e in out] == [60, 0, 0]


def test_packet_bytes_saturate():
    e = tx_entries([Segment(0, nbytes=1)], SENT, stream_bytes=1 << 33)
    assert e[0]["PACKET_BYTES"] == MASK32


def test_sequences_wrap():
    credits = CqCredits(16)
    tx = TxCompleter(CqPublisher(credits, first_seq=MASK32 - 1))
    segs = admit(credits, tx, packet(MASK32 - 1, [8, 8, 8]))
    for s in segs:
        s.seq &= MASK32
    read_all(tx, segs)
    tx.done(False, 24)
    out = tx.step()
    assert [e["SQ_SEQ"] for e in out] == [MASK32 - 1, MASK32, 0]
    assert [e["CQ_SEQ"] for e in out] == [MASK32 - 1, MASK32, 0]
    assert tx.published() == 1


def test_window_violation_halts_even_with_nonhalt():
    """BOUNDS (a read window violation) always faults; NONHALT covers only
    AXI_RD_PAYLOAD."""
    credits, tx = queue(nonhalt=True)
    b = admit(credits, tx, packet(0, [64, 64]))
    admit(credits, tx, packet(2, [60]))
    read_all(tx, b, err={0: "BOUNDS"})
    assert tx.faulted and tx.fault_seq == 0
    tx.done(True)
    out = tx.step()
    assert [e["SQ_SEQ"] for e in out] == [0]
    assert flags(out[0]) == {"SOF", "ERROR"} and cls(out[0]) == ABI_.enums["errclass"]["BOUNDS"]
    assert credits.reserved == 0


def test_saf_drop_before_the_error_result_still_aborts():
    """The ERR beat can reach the buffer before its command's result: the
    packet is dropped first, the fault comes later, and its older segments
    still complete ABORTED."""
    credits, tx = queue()
    admit(credits, tx, packet(0, [64, 64, 64]))
    tx.issue()
    tx.result(0, 64)
    tx.done(True)                                # SAF drop on the stored ERR beat
    assert not tx.faulted
    tx.result(1, 64, "AXI_RD_PAYLOAD")
    tx.result(2, 64)
    out = tx.step()
    assert [flags(e) for e in out] == [{"SOF", "ABORTED"}, {"ERROR"}]
    assert tx.published() == 2                   # the fault boundary ends the group


def test_status_publishes_whole_groups_only():
    """With one free CQ slot, a rejected three-entry packet writes its first
    entry, but no status update may publish it before the group ends."""
    credits, tx = queue(entries=4)
    credits.published = 3                        # software has consumed only one slot
    tx.reject(packet(0, [64, 64, 64]), "DESC_MALFORMED")
    out = tx.step()
    assert [e["SQ_SEQ"] for e in out] == [0] and tx.published() is None
    credits.consume(3)
    out = tx.step()
    assert [e["SQ_SEQ"] for e in out] == [1, 2] and tx.published() == 3
    check(tx.trace + [("status_done", 3)], groups=True)
    first = tx.trace.index(("cq_done", 0, 0)) + 1
    with pytest.raises(PublicationError, match="inside a publication group"):
        check(tx.trace[:first] + [("status_done", 1)], groups=True)


@pytest.mark.parametrize("seed", range(40))
def test_random_queue_publication(seed):
    """Random packets, read errors, faults and SAF through a buffer model
    that sends or flushes in order; the CQ is checked by pubcheck and
    against the rules: SQ order with no gap up to the boundary, one entry
    per owed segment, ABORTED only on packets not sent, every reservation
    released."""
    rng = random.Random(seed)
    saf, nonhalt = rng.random() < 0.5, rng.random() < 0.5
    credits, tx = queue(entries=32, nonhalt=nonhalt)
    seq, buf, written = 0, [], []
    pkts = []
    for _ in range(rng.randint(1, 12)):
        segs = packet(seq, [rng.randint(1, 100) for _ in range(rng.randint(1, 4))])
        seq += len(segs)
        pkts.append(segs)
    fault_at = rng.choice([None, "watchdog", "reject"])
    sent_seqs = set()

    def leave(b, bad, late):
        drop = (saf and bad) or tx.faulted
        tx.done(drop, 0 if drop else sum(s.nbytes for s in b))
        if not drop:
            sent_seqs.update(s.seq for s in b)
        for r in late:
            tx.result(*r)
    for k, segs in enumerate(pkts):
        if tx.faulted:
            break
        while not credits.reserve(len(segs)):
            written += tx.step()
            credits.consume(credits.published)
        tx.admit(segs)
        if rng.random() < 0.2 and fault_at == "reject" and k == len(pkts) - 1:
            break
        tx.issue()
        errs = {s.seq: rng.choice(["AXI_RD_PAYLOAD", "AXI_RD_PAYLOAD", "BOUNDS"])
                for s in segs if rng.random() < 0.08}
        late = rng.randint(0, len(segs)) if rng.random() < 0.4 else len(segs)
        for s in segs[:late]:
            tx.result(s.seq, s.nbytes, errs.get(s.seq))
        # results from ``late`` on come after the packet's done
        buf.append((segs, bool(errs), [(s.seq, s.nbytes, errs.get(s.seq)) for s in segs[late:]]))
        # the buffer: the oldest packet leaves (sent or dropped) now and then
        while buf and rng.random() < 0.5:
            leave(*buf.pop(0))
    if fault_at == "watchdog":
        tx.fault(None)
    elif fault_at == "reject":
        tx.reject(packet(seq, [8]), "DESC_MALFORMED")
        seq += 1
    for b in buf:
        leave(*b)
    written += tx.step()
    assert credits.reserved == 0
    assert [e["SQ_SEQ"] for e in written] == list(range(len(written)))
    assert tx.published() == (len(written) if written else None)   # the last entry ends a group
    check(tx.trace + ([("status_done", len(written))] if written else []), groups=True)
    assert len([t for t in tx.trace if t[0] == "payload_done"]) == len(written)
    end = tx.pub.end
    if end is not None:
        assert len(written) == end                # every owed entry, nothing after
    for e in written:
        f = flags(e)
        if "ABORTED" in f:
            assert e["SQ_SEQ"] not in sent_seqs and tx.faulted
        if e["SQ_SEQ"] in sent_seqs:
            assert "ABORTED" not in f
        if "ERROR" in f:
            assert cls(e) != 0
        if e["PACKET_BYTES"]:
            assert "EOF" in f and e["SQ_SEQ"] in sent_seqs
