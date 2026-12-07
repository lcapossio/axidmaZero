# axidmaZero - RX completion model tests
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import random

import pytest
from axidmazero_model import ABI, load_abi
from axidmazero_model.pubcheck import check
from axidmazero_model.queue import CqCredits, CqPublisher
from axidmazero_model.rxcpl import RxCompleter, RxInputPacket, next_piece, plan_pieces, rx_budget, rx_entry

ABI_ = load_abi()


def flags(e):
    word = e["STATUS"]
    return {f.name for f in ABI_.cq_status if f.name != "CLASS" and f.get(word)}


def cls(e):
    return ABI.field_of(ABI_.cq_status, "CLASS").get(e["STATUS"])


def queue(entries=64, chunk=64, **kw):
    credits = CqCredits(entries)
    return credits, RxCompleter(CqPublisher(credits), chunk=chunk, **kw)


def admit(credits, rx, seq, budget, cookie=None):
    assert credits.reserve(1)
    return rx.admit(seq, 0x100 + seq if cookie is None else cookie, budget)


def feed(pkt, nbytes, st=1, err_at=None, last=True):
    """nbytes of stream in beats of st bytes; TLAST on the last if ``last``."""
    beats = [st] * (nbytes // st) + ([nbytes % st] if nbytes % st else [])
    if not beats and last:
        beats = [0]
    for i, b in enumerate(beats):
        pkt.beat(b, err=i == err_at, last=last and i == len(beats) - 1)


def run(rx, results=None):
    """Issue every allowed piece and return its result (BYTES = the bytes the
    FIFO holds for it); ``results`` maps an entry to an error class for its
    first piece."""
    results = results or {}
    while True:
        got = rx.issue()
        if got is None:
            return
        e, n = got
        start = e.planned - n
        nbytes = max(0, min(n, e.pkt.placed - start))
        err = results.pop(e.seq, None) if len(e.results) == 0 else None
        rx.result(e.seq, nbytes, err)


def test_budget():
    assert rx_budget(1536, 0, 0, 9018) == 1536
    assert rx_budget(1536, 2, 1000, 9018) == 1002
    assert rx_budget(20000, 0, 0, 9018) == 9018
    assert rx_budget(20000, 2, 0, 1518) == 1520
    with pytest.raises(ValueError):
        rx_budget(2, 2, 0, 1518)


def test_input_cut_at_budget():
    p = RxInputPacket(budget=10, rx_offset=2)
    assert p.beat(4) == 4 and p.placed == 6
    assert p.beat(4) == 4 and p.placed == 10 and p.ended and p.tail   # exactly full: END here
    assert not p.truncated
    assert p.beat(4, err=True) == 0 and p.truncated and p.tail and p.ended and not p.final
    assert p.beat(3, last=True) == 0
    assert p.seen == 15 and p.bad and p.placed == 10 and p.final and not p.tail


def test_input_exact_fit_is_not_truncated():
    p = RxInputPacket(budget=10)
    assert p.beat(6) == 6
    assert p.beat(4, last=True) == 4
    assert p.ended and not p.truncated and p.seen == 10


def test_input_exact_fill_then_empty_tlast():
    p = RxInputPacket(budget=10)
    assert p.beat(10) == 10 and p.ended and not p.final
    assert p.beat(0, last=True) == 0
    assert p.final and not p.truncated and p.seen == 10


def test_pieces():
    assert plan_pieces(0, 64, 32) == [32]           # empty packet: one piece for its END
    assert plan_pieces(2, 64, 32) == [32]           # offset only
    assert plan_pieces(32, 64, 32) == [32]
    assert plan_pieces(33, 100, 32) == [32, 32]     # last LEN = what the buffer allows (68), at most CHUNK
    assert plan_pieces(64, 64, 32) == [32, 32]
    assert plan_pieces(65, 70, 32) == [32, 32, 6]   # last piece bounded by the buffer
    # before END: whole chunks only
    assert next_piece(total=None, avail=31, planned=0, budget=100, chunk=32, issued_any=False) is None
    assert next_piece(total=None, avail=32, planned=0, budget=100, chunk=32, issued_any=False) == 32
    # END exactly at a chunk boundary already covered: nothing more
    assert next_piece(total=32, avail=0, planned=32, budget=100, chunk=32, issued_any=True) is None


@pytest.mark.parametrize("offset", [0, 2])
def test_normal_and_offset(offset):
    credits, rx = queue(rx_offset=offset, chunk=32)
    p = admit(credits, rx, 0, rx_budget(1536, offset, 0, 1518))
    feed(p, 100)
    run(rx)
    (e,) = rx.step()
    assert e["ACTUAL_BYTES"] == 100 and e["PACKET_BYTES"] == 100
    assert flags(e) == {"SOF", "EOF"}
    assert e["COOKIE"] == 0x100 and e["SQ_SEQ"] == 0 and e["CQ_SEQ"] == 0


@pytest.mark.parametrize("offset", [0, 2])
def test_empty_packet(offset):
    credits, rx = queue(rx_offset=offset, chunk=32)
    p = admit(credits, rx, 0, 64)
    p.beat(0, last=True)
    run(rx)
    (e,) = rx.step()
    assert e["ACTUAL_BYTES"] == 0 and e["PACKET_BYTES"] == 0
    assert flags(e) == {"SOF", "EOF", "BAD_FRAME"}


def test_truncated_with_error_in_tail():
    credits, rx = queue(rx_offset=2, chunk=8)
    p = admit(credits, rx, 0, rx_budget(20, 2, 0, 1518))
    feed(p, 50, st=2, err_at=24)
    run(rx)
    (e,) = rx.step()
    assert e["ACTUAL_BYTES"] == 18 and e["PACKET_BYTES"] == 50
    assert flags(e) == {"SOF", "EOF", "TRUNCATED", "BAD_FRAME"}


def test_stop_cuts_entry_in_progress_and_aborts_unstarted():
    credits, rx = queue(chunk=16)
    p0 = admit(credits, rx, 0, 256)
    feed(p0, 40)
    p1 = admit(credits, rx, 1, 256)
    feed(p1, 20, last=False)            # on the input when STOP comes
    rx.stop()
    assert credits.reserve(1)
    rx.stop_unstarted(2, 0x102)
    run(rx)
    e0, e1, e2 = rx.step()
    assert flags(e0) == {"SOF", "EOF"} and e0["ACTUAL_BYTES"] == 40
    assert flags(e1) == {"SOF", "EOF", "ABORTED", "TRUNCATED"}
    assert e1["ACTUAL_BYTES"] == 20 and e1["PACKET_BYTES"] == 20      # every byte taken is written
    assert flags(e2) == {"SOF", "EOF", "ABORTED"} and e2["ACTUAL_BYTES"] == 0 and e2["PACKET_BYTES"] == 0


def test_truncated_waits_for_tail_and_stop_cuts_it():
    credits, rx = queue(chunk=8)
    p = admit(credits, rx, 0, 16)
    feed(p, 30, last=False)                 # truncated, tail still coming
    run(rx)
    assert rx.step() == []                  # PACKET_BYTES not known yet
    rx.stop()
    run(rx)
    (e,) = rx.step()
    assert e["ACTUAL_BYTES"] == 16 and e["PACKET_BYTES"] == 30
    assert flags(e) == {"SOF", "EOF", "TRUNCATED", "ABORTED"}


def test_stop_offset_written_for_cut_packet():
    credits, rx = queue(rx_offset=2, chunk=16)
    p = admit(credits, rx, 0, 256)
    p.beat(2)
    rx.stop()
    run(rx)
    (e,) = rx.step()
    e_pieces = e["ACTUAL_BYTES"]
    assert e_pieces == 2 and flags(e) == {"SOF", "EOF", "ABORTED", "TRUNCATED"}


@pytest.mark.parametrize("err", ["AXI_WR_PAYLOAD", "BOUNDS"])
def test_payload_fault_boundary(err):
    credits, rx = queue(chunk=16)
    pk = [admit(credits, rx, s, 256) for s in range(4)]
    for p in pk[:3]:
        feed(p, 40)
    feed(pk[3], 10, last=False)
    run(rx, {1: err})
    out = rx.step()
    assert [e["SQ_SEQ"] for e in out] == [0, 1]
    assert flags(out[0]) == {"SOF", "EOF"}
    assert flags(out[1]) == {"SOF", "EOF", "ERROR"} and cls(out[1]) == ABI_.enums["errclass"][err]
    assert out[1]["ACTUAL_BYTES"] == 16           # the first piece only: no more pieces after the fault
    assert rx.pub.owed == 1                       # the status update
    assert credits.reserved == 0                  # cancelled entries gave their slots back


def test_nonhalt_payload_error_is_per_entry():
    credits, rx = queue(chunk=16, nonhalt=True)
    pk = [admit(credits, rx, s, 256) for s in range(2)]
    for p in pk:
        feed(p, 40)
    run(rx, {0: "AXI_WR_PAYLOAD"})
    e0, e1 = rx.step()
    assert flags(e0) == {"SOF", "EOF", "ERROR"} and e0["ACTUAL_BYTES"] == 40
    assert flags(e1) == {"SOF", "EOF"}


def test_fault_without_entry_owes_only_completed_prefix():
    credits, rx = queue(chunk=16)
    pk = [admit(credits, rx, s, 256) for s in range(3)]
    feed(pk[0], 10)
    run(rx)                                       # entry 0 completes
    feed(pk[1], 40)                               # received, not placed
    feed(pk[2], 5, last=False)
    rx.fault(None)                                # SEQ_ILLEGAL, AXI_RD_SQ, WATCHDOG
    run(rx)
    out = rx.step()
    assert [e["SQ_SEQ"] for e in out] == [0]
    assert credits.reserved == 0


def test_descriptor_fault_older_entries_finish():
    """A rejected entry (never admitted): older admitted entries are owed;
    the one on the input is cut (ABORTED, TRUNCATED) and still written."""
    credits, rx = queue(chunk=16)
    p0 = admit(credits, rx, 0, 256)
    feed(p0, 40)
    p1 = admit(credits, rx, 1, 256)
    feed(p1, 24, last=False)
    rx.fault(2)
    run(rx)
    e0, e1 = rx.step()
    assert flags(e0) == {"SOF", "EOF"} and e0["ACTUAL_BYTES"] == 40
    assert flags(e1) == {"SOF", "EOF", "ABORTED", "TRUNCATED"} and e1["ACTUAL_BYTES"] == 24


def test_pieces_in_sq_order_and_whole_chunks():
    credits, rx = queue(chunk=16)
    p0 = admit(credits, rx, 0, 256)
    p1 = admit(credits, rx, 1, 256)
    feed(p0, 20, last=False)
    feed(p1, 40)                                   # cannot overtake entry 0
    e, n = rx.issue()
    assert (e.seq, n) == (0, 16)
    assert rx.issue() is None                      # 4 bytes, no END: wait
    p0.beat(1, last=True)
    e, n = rx.issue()
    assert (e.seq, n) == (0, 16)                   # the last piece: what the buffer allows, at most CHUNK
    e, n = rx.issue()
    assert e.seq == 1


@pytest.mark.parametrize("seed", range(20))
def test_random_lifetime(seed):
    """Random packets, budgets, faults and STOP: the entries are contiguous
    from 0, each the packet's, and the publication trace is legal."""
    rng = random.Random(seed)
    offset = rng.choice([0, 2])
    chunk = rng.choice([8, 16, 64])
    credits, rx = queue(entries=rng.choice([4, 8, 64]), chunk=chunk, rx_offset=offset,
                        nonhalt=rng.random() < 0.3)
    want = {}
    out = []
    seq = 0
    pend = []
    for _ in range(rng.randint(5, 30)):
        if not credits.reserve(1):
            out += rx.step()
            credits.consume(credits.published)
            continue
        budget = rx_budget(rng.randint(offset + 1, 300), offset, 0, 1518)
        p = rx.admit(seq, seq, budget)
        n = rng.randint(0, 400)
        feed(p, n, st=rng.choice([1, 2]))
        want[seq] = (min(n, budget - offset), n)
        pend.append(seq)
        seq += 1
        err = {seq - 1: "AXI_WR_PAYLOAD"} if rng.random() < 0.1 else {}
        run(rx, err)
        out += rx.step()
        credits.consume(credits.published)
        if rx.faulted:
            break
    run(rx)
    while True:
        got = rx.step()
        if not got:
            break
        out += got
        credits.consume(credits.published)
    assert [e["SQ_SEQ"] for e in out] == list(range(len(out)))
    for e in out:
        placed, n = want[e["SQ_SEQ"]]
        if "ERROR" not in flags(e):
            assert e["ACTUAL_BYTES"] == placed
            assert e["PACKET_BYTES"] == n
            assert ("TRUNCATED" in flags(e)) == (n > placed)
    check(rx.trace)
