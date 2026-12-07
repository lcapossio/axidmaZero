# axidmaZero - internal mover contract tests (docs/movers.md)
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import random

import pytest

from axidmazero_model.mover import (PAGE, Beat, MoverBuild, ReadMover, Window, WriteMover, Xfer, check_beats,
                                    check_cmd, check_plan, check_results, load_mover, plan_read, plan_write,
                                    global_reset_ready, queue_mem_quiescent, tid_ok, write_strobes)
from axidmazero_model.queue import CqCredits, CqPublisher, QueueFsm

SPEC = load_mover()
MOVE = SPEC.op("MOVE")
STREAM, CONTROL = SPEC.enums["port"]["STREAM"], SPEC.enums["port"]["CONTROL"]
QUEUE_CLASS = SPEC.enums["class"]["QUEUE"]
B64 = MoverBuild(dw_bytes=8, max_burst=16, addr_bits=32, dre=True)
ALIGNED = MoverBuild(dw_bytes=8, max_burst=16, addr_bits=32, dre=False)


def mv(addr, n, **kw):
    return {"OP": MOVE, "ADDR": addr, "LEN": n} | kw


def beats_of(data: bytes, dw: int, err_last=False) -> list[Beat]:
    """One segment as dense source beats."""
    out = [Beat(data[i:i + dw]) for i in range(0, len(data), dw)] or [Beat(b"")]
    out[-1].end = True
    out[-1].err = err_last
    return out


def wr(w, cmd):
    """One write command with no older result held: its result, or None while it waits."""
    out = w.run(cmd)
    assert len(out) <= 1
    return out[0] if out else None


# --- specification ----------------------------------------------------------

def test_layouts_fit_and_do_not_overlap():
    # Packed.__post_init__ enforces it at load; this keeps the check visible
    for pk in list(SPEC.packed.values()) + list(SPEC.tags.values()):
        used = 0
        for f in pk.fields:
            assert f.lsb + f.width <= pk.width
            assert not used & f.mask
            used |= f.mask


def test_enums_fit_their_fields():
    for enum, (pk, f) in {"op": ("cmd", "OP"), "port": ("cmd", "PORT"), "class": ("cmd", "CLASS"),
                          "resp": ("result", "RESP")}.items():
        width = SPEC.packed[pk].field(f).width
        assert all(v < 1 << width for v in SPEC.enums[enum].values.values())


def test_beat_nbytes_holds_widest_bus():
    assert 64 < 1 << SPEC.beat.field("NBYTES").width


def test_tags_fit_tag_field():
    w = SPEC.cmd.field("TAG").width
    for t in SPEC.tags.values():
        assert max(f.lsb + f.width for f in t.fields) <= w


def test_pack_round_trip_and_unlisted_bits():
    c = {"OP": MOVE, "PORT": CONTROL, "CLASS": 1, "QUEUE": 15, "GEN": 9, "TAG": 0xABCDEF, "CACHE": 0xF,
         "PROT": 5, "QOS": 3, "LEN": 0xFFFFFFFF, "ADDR": 0xFFFF_FFFF_FFFF_FFF0}
    word = SPEC.cmd.pack(c)
    assert word < 1 << SPEC.cmd.width
    assert {k: v for k, v in SPEC.cmd.unpack(word).items() if v} == c
    with pytest.raises(ValueError):
        SPEC.cmd.unpack(word | 1 << 52)           # unlisted bit
    with pytest.raises(ValueError):
        SPEC.cmd.pack({"QUEUE": 16})


def test_max_cmds_below_tid_range():
    assert SPEC.max_cmds < 1 << SPEC.result.field("TID").width
    assert tid_ok(SPEC.max_cmds - 1) and not tid_ok(SPEC.max_cmds)


# --- command legality --------------------------------------------------------

@pytest.mark.parametrize("cmd,mover,build,why", [
    (mv(0x1000, 64), "read", ALIGNED, None),
    (mv(0x1000, 64), "write", ALIGNED, None),
    (mv(0x1000, 64, TRUNC=1), "write", ALIGNED, None),
    (mv(0x1000, 64, TRUNC=1), "read", ALIGNED, "TRUNC on read"),
    (mv(0x1000, 64, TRUNC=1, PORT=CONTROL), "write", ALIGNED, "TRUNC on CONTROL"),
    ({"OP": 0, "ADDR": 0, "LEN": 1}, "read", ALIGNED, "OP"),
    ({"OP": 2, "ADDR": 0, "LEN": 1}, "write", ALIGNED, "OP"),                     # no DISCARD any more
    (mv(0x1000, 0), "read", ALIGNED, "LEN"),
    (mv(0x1000, 8, PORT=2), "read", ALIGNED, "PORT"),         # MEM is reserved
    (mv(0x1000, 8, OVERFETCH=1), "write", ALIGNED, "OVERFETCH/JOIN on write"),
    (mv(0x1000, 8, JOIN=1), "write", ALIGNED, "OVERFETCH/JOIN on write"),
    (mv(0x1004, 8), "read", ALIGNED, "alignment"),
    (mv(0x1004, 8), "read", B64, None),
    (mv(0x1020, 32, CLASS=QUEUE_CLASS), "write", MoverBuild(dw_bytes=64), None),   # 32-byte queue rotation
    (mv(0x1020, 32, CLASS=QUEUE_CLASS), "read", MoverBuild(dw_bytes=64), None),
    (mv(0x1020, 64, CLASS=QUEUE_CLASS), "write", MoverBuild(dw_bytes=64), None),
    (mv(0x1010, 32, CLASS=QUEUE_CLASS), "write", MoverBuild(dw_bytes=64), "alignment"),
    (mv(0x1020, 32), "write", MoverBuild(dw_bytes=64), "alignment"),                # payload needs DW
    (mv(0x1000, 60, JOIN=1), "read", ALIGNED, "JOIN length"),
    (mv(0x1000, 64, JOIN=1), "read", ALIGNED, None),
    (mv(0x1003, 61, JOIN=1), "read", B64, None),
    (mv((1 << 32) - 8, 8), "read", ALIGNED, None),
    (mv((1 << 32) - 8, 16), "read", ALIGNED, "address width"),
])
def test_check_cmd(cmd, mover, build, why):
    assert check_cmd(cmd, mover, build) == why


# --- burst planning ----------------------------------------------------------

def test_plan_simple_aligned():
    assert plan_write(0x1000, 128, B64) == [Xfer(0x1000, 16, 8)]
    assert plan_read(0x1000, 136, B64) == [Xfer(0x1000, 16, 8), Xfer(0x1080, 1, 8)]


def test_plan_4k_split_exact_and_by_one():
    end_on = plan_write(PAGE - 64, 64, B64)
    assert end_on == [Xfer(PAGE - 64, 8, 8)]
    cross = plan_write(PAGE - 64, 65, B64)
    assert cross == [Xfer(PAGE - 64, 8, 8), Xfer(PAGE, 1, 8)]


def test_plan_read_narrow_edges():
    # [0x1003, 0x1015): head 0x1003 (1), 0x1004 (4); word 0x1008; tail 0x1010 (4), 0x1014 (1)
    assert plan_read(0x1003, 0x12, B64) == [Xfer(0x1003, 1, 1), Xfer(0x1004, 1, 4), Xfer(0x1008, 1, 8),
                                           Xfer(0x1010, 1, 4), Xfer(0x1014, 1, 1)]


def test_plan_read_inside_one_word_and_across_two():
    assert plan_read(0x1001, 2, B64) == [Xfer(0x1001, 1, 1), Xfer(0x1002, 1, 1)]
    assert plan_read(0x1004, 8, B64) == [Xfer(0x1004, 1, 4), Xfer(0x1008, 1, 4)]
    assert plan_read(0x1000, 1, B64) == [Xfer(0x1000, 1, 1)]


def test_plan_read_overfetch_whole_words():
    assert plan_read(0x1003, 0x12, B64, overfetch=True) == [Xfer(0x1000, 3, 8)]


def test_write_strobes_exact():
    x = plan_write(0x1003, 6, B64)
    assert x == [Xfer(0x1000, 2, 8)]
    assert write_strobes(x[0], 0x1003, 6) == [0b11111000, 0b00000001]


def test_plan_invariants_random():
    rng = random.Random(1)
    for _ in range(3000):
        build = MoverBuild(dw_bytes=rng.choice([4, 8, 16, 32, 64]), max_burst=rng.choice([1, 2, 16, 32, 256]),
                           addr_bits=32, dre=True)
        addr = rng.choice([0, PAGE - rng.randrange(1, 200), rng.randrange(0, 1 << 20)])
        n = rng.choice([1, 2, 3, rng.randrange(1, 64), rng.randrange(1, 10000)])
        for write, of in ((True, False), (False, False), (False, True)):
            plan = plan_write(addr, n, build) if write else plan_read(addr, n, build, of)
            assert check_plan(plan, addr, n, build, write, of) == [], (addr, n, build, write, of)


def test_check_plan_catches_violations():
    assert check_plan([Xfer(PAGE - 8, 2, 8)], PAGE - 8, 16, B64, True)                 # 4K crossing
    assert check_plan([Xfer(0, 17, 8)], 0, 136, B64, True)                             # too long
    assert check_plan([Xfer(0, 1, 4)], 0, 4, B64, True)                                # narrow write
    assert check_plan([Xfer(0, 1, 8)], 2, 4, B64, False)                               # read over-fetch


# --- read mover ----------------------------------------------------------------

def mem_pattern(n=1 << 16):
    return bytearray((i * 7 + 3) & 0xFF for i in range(n))


def test_read_delivers_exact_bytes_dense():
    mem = mem_pattern()
    r = ReadMover(mem, B64)
    [res] = r.run(mv(0x1003, 21, TAG=5))
    beats = r.ports[(STREAM, 0)]
    assert b"".join(b.data for b in beats) == bytes(mem[0x1003:0x1003 + 21])
    assert [len(b.data) for b in beats] == [8, 8, 5] and beats[-1].end and not beats[0].end
    assert all(b.tag == 5 for b in beats)
    assert check_beats(beats, 8) == []
    assert check_results([mv(0x1003, 21, TAG=5)], [res], "read") == []


def test_read_end_on_full_last_beat():
    r = ReadMover(mem_pattern(), B64)
    r.run(mv(0x1000, 16))
    beats = r.ports[(STREAM, 0)]
    assert [len(b.data) for b in beats] == [8, 8] and beats[1].end and not beats[0].end


def test_read_join_makes_one_dense_packet():
    mem = mem_pattern()
    r = ReadMover(mem, B64)
    cmds = [mv(0x1003, 14, JOIN=1, TAG=1), mv(0x2001, 3, JOIN=1, TAG=2), mv(0x3000, 20, TAG=3)]
    res = [x for c in cmds for x in r.run(c)]
    beats = r.ports[(STREAM, 0)]
    want = bytes(mem[0x1003:0x1011] + mem[0x2001:0x2004] + mem[0x3000:0x3014])
    assert b"".join(b.data for b in beats) == want
    assert [b.end for b in beats] == [False] * 4 + [True] and check_beats(beats, 8) == []
    # a beat carries the TAG of the command holding its first byte
    assert [b.tag for b in beats] == [1, 1, 2, 3, 3]
    assert check_results(cmds, res, "read") == [] and r.open_chains == []


def test_join_short_eop_segment_ends_on_end_not_tag():
    # 3-byte SOP segment + 2-byte EOP segment share one beat that carries the
    # SOP TAG; END alone marks the end of the packet (section 11)
    sop, eop = SPEC.tags["packet"].pack({"SOP": 1}), SPEC.tags["packet"].pack({"EOP": 1})
    r = ReadMover(mem_pattern(), B64)
    assert r.run(mv(0x1000, 3, JOIN=1, TAG=sop)) == []           # result held: its bytes are not out
    assert r.open_chains == [(STREAM, 0)]
    res = r.run(mv(0x2000, 2, TAG=eop))
    beats = r.ports[(STREAM, 0)]
    assert len(beats) == 1 and beats[0].end and len(beats[0].data) == 5 and beats[0].tag == sop
    assert [x["TAG"] for x in res] == [sop, eop] and r.open_chains == []


def test_join_result_waits_for_its_beat_in_command_order():
    r = ReadMover(mem_pattern(), B64)
    assert r.run(mv(0x1000, 3, JOIN=1, TAG=1)) == []
    assert r.run(mv(0x1000, 8, QUEUE=1, TAG=9)) == []              # in order behind the held result
    assert [x["TAG"] for x in r.run(mv(0x2000, 2, TAG=2))] == [1, 9, 2]


def test_join_chain_open_until_closed_even_on_a_full_beat():
    r = ReadMover(mem_pattern(), B64)
    assert len(r.run(mv(0x1000, 8, JOIN=1))) == 1      # its beat is out, but the chain owes an END
    assert r.open_chains == [(STREAM, 0)]
    r.run(mv(0x2000, 8))
    assert r.open_chains == [] and r.ports[(STREAM, 0)][-1].end


def test_read_error_keeps_length_and_marks_beats():
    mem = mem_pattern()
    r = ReadMover(mem, B64, errors={0x1040: "SLVERR"})
    [res] = r.run(mv(0x1000, 256))
    beats = r.ports[(STREAM, 0)]
    assert sum(len(b.data) for b in beats) == 256
    # bursts: 0x1000 (16 beats) fails, 0x1080 (16 beats) is fine
    assert all(b.err for b in beats[:16]) and not any(b.err for b in beats[16:])
    assert res["RESP"] == SPEC.enums["resp"]["SLVERR"] and res["ERR_OFFSET"] == 0 and res["BYTES"] == 256


def test_read_error_offset_second_burst():
    r = ReadMover(mem_pattern(), B64, errors={0x1090: "DECERR"})
    [res] = r.run(mv(0x1000, 256))
    assert res["RESP"] == SPEC.enums["resp"]["DECERR"] and res["ERR_OFFSET"] == 0x80


def test_read_window_violation_no_axi_all_err():
    r = ReadMover(mem_pattern(), B64, windows=[Window(0x1000, 0x10FF)])
    [res] = r.run(mv(0x10F0, 32))
    assert r.xfers == []
    beats = r.ports[(STREAM, 0)]
    assert sum(len(b.data) for b in beats) == 32 and all(b.err for b in beats)
    assert res["WINDOW"] == 1 and res["RESP"] == 0 and res["BYTES"] == 32


def test_window_class_and_direction():
    w = [Window(0, 0xFFFF, write=False, queue=False)]
    r = ReadMover(mem_pattern(), B64, windows=w)
    assert r.run(mv(0x100, 8))[0]["WINDOW"] == 0
    assert r.run(mv(0x100, 8, CLASS=QUEUE_CLASS))[0]["WINDOW"] == 1
    wm = WriteMover(bytearray(1 << 16), B64, windows=w)
    wm.feed(STREAM, 0, beats_of(bytes(8), 8))
    assert wr(wm, mv(0x100, 8))["WINDOW"] == 1


def test_overfetch_reads_words_delivers_range():
    mem = mem_pattern()
    r = ReadMover(mem, B64)
    r.run(mv(0x1003, 5, OVERFETCH=1))
    assert r.xfers == [Xfer(0x1000, 1, 8)]
    assert r.ports[(STREAM, 0)][0].data == bytes(mem[0x1003:0x1008])


def test_overfetch_falls_back_when_words_leave_the_window():
    r = ReadMover(mem_pattern(), B64, windows=[Window(0x1003, 0x1007)])
    [res] = r.run(mv(0x1003, 5, OVERFETCH=1))
    assert res["WINDOW"] == 0 and r.xfers == [Xfer(0x1003, 1, 1), Xfer(0x1004, 1, 4)]
    r2 = ReadMover(mem_pattern(), B64, windows=[Window(0x1000, 0x1007)])
    r2.run(mv(0x1003, 5, OVERFETCH=1))
    assert r2.xfers == [Xfer(0x1000, 1, 8)]


# --- write mover ---------------------------------------------------------------

def test_write_end_before_len():
    mem = bytearray(1 << 16)
    w = WriteMover(mem, B64)
    w.feed(STREAM, 0, beats_of(bytes(range(1, 21)), 8))
    res = wr(w, mv(0x1000, 2048))
    assert res["BYTES"] == 20 and res["END"] == 1
    assert mem[0x1000:0x1014] == bytes(range(1, 21)) and mem[0x1014] == 0
    assert w.xfers == [Xfer(0x1000, 3, 8)]       # planned on BYTES, short final burst


def test_write_exact_capacity_with_end():
    w = WriteMover(bytearray(1 << 16), B64)
    w.feed(STREAM, 0, beats_of(bytes(64), 8))
    res = wr(w, mv(0x1000, 64))
    assert res["BYTES"] == 64 and res["END"] == 1


def test_write_trunc_drops_tail_in_the_port():
    mem = bytearray(1 << 16)
    w = WriteMover(mem, B64)
    pkt = bytes(range(1, 31))
    w.feed(STREAM, 0, beats_of(pkt, 8, err_last=True) + beats_of(bytes([0xEE]) * 4, 8))
    cmds = [mv(0x1000, 13, TRUNC=1), mv(0x2000, 64, TRUNC=1)]
    res = [wr(w, c) for c in cmds]
    assert (res[0]["BYTES"], res[0]["END"], res[0]["DROP"], res[0]["IN_ERR"]) == (13, 0, 1, 0)
    # one drop report: the whole segment, with the terror of the dropped TLAST beat
    assert w.drops[(STREAM, 0)] == [{"SEG_BYTES": 30, "ERR": 1, "FLUSHED": 0}]
    assert mem[0x1000:0x100D] == pkt[:13] and mem[0x100D] == 0
    assert (res[1]["BYTES"], res[1]["END"], res[1]["DROP"]) == (4, 1, 0) and mem[0x2000] == 0xEE
    assert check_results(cmds, res, "write") == []


def test_write_trunc_never_waits_for_a_missing_end():
    w = WriteMover(bytearray(1 << 16), B64)
    w.feed(STREAM, 0, [Beat(bytes(8)), Beat(bytes(8))])            # no TLAST yet
    first = wr(w, mv(0x1000, 8, TRUNC=1))
    assert first["DROP"] == 1 and w.drops.get((STREAM, 0)) is None  # retired; tail still dropping
    nxt = mv(0x2000, 64, TRUNC=1)
    assert wr(w, nxt) is None                                       # the port is still dropping
    w.feed(STREAM, 0, beats_of(bytes(3), 8) + beats_of(bytes([7]) * 5, 8))
    assert w.drops[(STREAM, 0)] == [{"SEG_BYTES": 19, "ERR": 0, "FLUSHED": 0}]
    r = wr(w, nxt)
    assert (r["BYTES"], r["END"]) == (5, 1)


def test_write_trunc_exact_fit_has_no_drop():
    w = WriteMover(bytearray(1 << 16), B64)
    w.feed(STREAM, 0, beats_of(bytes(16), 8))
    r = wr(w, mv(0x1000, 16, TRUNC=1))
    assert (r["END"], r["DROP"]) == (1, 0) and (STREAM, 0) not in w.drops


def test_write_spill_continues_source_bytes():
    mem = bytearray(1 << 16)
    w = WriteMover(mem, B64)
    pkt = bytes((i * 5) & 0xFF for i in range(40))
    w.feed(STREAM, 0, beats_of(pkt, 8))
    r1, r2 = wr(w, mv(0x1000, 16)), wr(w, mv(0x2000, 2048))
    assert (r1["BYTES"], r1["END"], r2["BYTES"], r2["END"]) == (16, 0, 24, 1)
    assert mem[0x1000:0x1010] + mem[0x2000:0x2018] == pkt


def test_write_spill_mid_beat_with_dre():
    mem = bytearray(1 << 16)
    w = WriteMover(mem, B64)
    pkt = bytes(range(1, 21))
    w.feed(STREAM, 0, beats_of(pkt, 8))
    wr(w, mv(0x1000, 5))
    r2 = wr(w, mv(0x2003, 100))
    assert r2["BYTES"] == 15 and mem[0x1000:0x1005] + mem[0x2003:0x2012] == pkt


def test_write_end_inside_beat_stays_with_next_command():
    # LEN stops inside the END beat: END is reported by the command taking the rest
    w = WriteMover(bytearray(1 << 16), B64)
    w.feed(STREAM, 0, beats_of(bytes(12), 8))
    r1, r2 = wr(w, mv(0x1000, 10)), wr(w, mv(0x2000, 64))
    assert (r1["END"], r2["END"], r2["BYTES"]) == (0, 1, 2)


def test_write_empty_segment():
    mem = bytearray(1 << 16)
    w = WriteMover(mem, B64)
    w.feed(STREAM, 0, [Beat(b"", end=True)])
    res = wr(w, mv(0x1000, 64))
    assert res["BYTES"] == 0 and res["END"] == 1 and w.xfers == []


def test_write_waits_for_source():
    w = WriteMover(bytearray(1 << 16), B64)
    w.feed(STREAM, 0, [Beat(bytes(8))])
    assert wr(w, mv(0x1000, 64)) is None


def test_write_results_retire_in_acceptance_order():
    # queue 0's CONTROL write waits for data; queue 1's later one is ready first
    w = WriteMover(bytearray(1 << 16), B64, auto_accept=False)
    w.feed(CONTROL, 1, beats_of(bytes([1]) * 8, 8))
    cmds = [mv(0x1000, 8, PORT=CONTROL, QUEUE=0), mv(0x2000, 8, PORT=CONTROL, QUEUE=1)]
    assert w.run(cmds[0]) == []
    assert w.run(cmds[1]) == []                            # finished, held behind queue 0
    assert not w.quiescent(1) and w.outstanding == 2
    w.feed(CONTROL, 0, beats_of(bytes([2]) * 8, 8))
    res = w.run(cmds[0])
    assert [r["QUEUE"] for r in res] == [0, 1] and check_results(cmds, res, "write") == []
    w.accept()
    assert w.quiescent(1) and w.outstanding == 0


def test_flush_later_command_does_not_take_rest_of_beat():
    mem = bytearray(1 << 16)
    w = WriteMover(mem, B64)
    w.feed(STREAM, 3, [Beat(bytes(range(1, 9)))])          # segment still open
    cmds = [mv(0x1000, 5, QUEUE=3), mv(0x1005, 64, QUEUE=3), mv(0x2000, 64, QUEUE=3, TRUNC=1)]
    res = [wr(w, cmds[0])]
    w.flush.add(3)
    res += [wr(w, c) for c in cmds[1:]]
    assert res[0]["BYTES"] == 5 and all(r["FLUSHED"] and r["BYTES"] == 0 for r in res[1:])
    assert mem[0x1000:0x1005] == bytes(range(1, 6)) and not any(mem[0x1005:0x1008])
    assert check_results(cmds, res, "write") == []
    # resynchronisation: the port drops to the next END; the next packet is whole
    w.feed(STREAM, 3, beats_of(bytes([1]) * 12, 8) + beats_of(bytes([0x5A]) * 6, 8))
    w.flush.discard(3)
    r = wr(w, mv(0x3000, 64, QUEUE=3))
    assert (r["BYTES"], r["END"]) == (6, 1) and mem[0x3000:0x3006] == bytes([0x5A]) * 6


def test_flush_stops_a_waiting_command_at_its_beat_boundary():
    mem = bytearray(1 << 16)
    w = WriteMover(mem, B64)
    w.feed(STREAM, 0, [Beat(bytes(range(1, 9)))])
    cmd = mv(0x1000, 64)
    assert wr(w, cmd) is None                              # consumed one beat, waits
    w.flush.add(0)
    r = wr(w, cmd)
    assert (r["BYTES"], r["FLUSHED"], r["END"]) == (8, 1, 0) and mem[0x1000:0x1008] == bytes(range(1, 9))


def test_flush_ignores_control_commands():
    # STOP must still be able to write its ABORTED CQ entries and the status record
    w = WriteMover(bytearray(1 << 16), B64)
    w.flush.add(0)
    w.feed(CONTROL, 0, beats_of(bytes([0xC0]) * 32, 8))
    r = wr(w, mv(0x1000, 32, PORT=CONTROL, CLASS=QUEUE_CLASS))
    assert (r["BYTES"], r["FLUSHED"]) == (32, 0)


def test_flush_sends_owed_drop_report_early():
    w = WriteMover(bytearray(1 << 16), B64)
    w.feed(STREAM, 0, [Beat(bytes(8)), Beat(bytes(8), err=True)])
    assert wr(w, mv(0x1000, 8, TRUNC=1))["DROP"] == 1
    w.flush.add(0)
    w.service()
    assert w.drops[(STREAM, 0)] == [{"SEG_BYTES": 16, "ERR": 1, "FLUSHED": 1}]
    w.feed(STREAM, 0, beats_of(bytes(4), 8))                # the port keeps dropping, no second report
    assert len(w.drops[(STREAM, 0)]) == 1


def test_flush_is_per_queue():
    w = WriteMover(bytearray(1 << 16), B64)
    w.flush.add(1)
    w.feed(STREAM, 0, beats_of(bytes(8), 8))
    assert wr(w, mv(0x1000, 8))["FLUSHED"] == 0


def test_write_error_still_issues_every_burst():
    mem = bytearray(1 << 16)
    w = WriteMover(mem, B64, errors={0x1000: "SLVERR"})
    w.feed(STREAM, 0, beats_of(bytes(range(256)), 8))
    res = wr(w, mv(0x1000, 256))
    assert w.xfers == [Xfer(0x1000, 16, 8), Xfer(0x1080, 16, 8)]
    assert res["RESP"] == SPEC.enums["resp"]["SLVERR"] and res["ERR_OFFSET"] == 0 and res["BYTES"] == 256


def test_write_window_violation_consumes_source_writes_nothing():
    mem = bytearray(1 << 16)
    w = WriteMover(mem, B64, windows=[Window(0x2000, 0x2FFF)])
    w.feed(STREAM, 0, beats_of(bytes([0xAA]) * 20, 8) + beats_of(bytes([0xBB]) * 8, 8))
    res = wr(w, mv(0x1000, 64))
    assert res["WINDOW"] == 1 and res["BYTES"] == 20 and res["END"] == 1 and w.xfers == []
    assert not any(mem)
    nxt = wr(w, mv(0x2000, 64))                            # stream stays in sync
    assert nxt["BYTES"] == 8 and mem[0x2000] == 0xBB


def test_window_uses_len_not_bytes_for_writes():
    w = WriteMover(bytearray(1 << 16), B64, windows=[Window(0x1000, 0x10FF)])
    w.feed(STREAM, 0, beats_of(bytes(8), 8))
    assert wr(w, mv(0x10F8, 16))["WINDOW"] == 1            # 8 bytes would fit, LEN does not


# --- scoreboard checks ----------------------------------------------------------

def test_check_results_catches_bad_traces():
    cmds = [mv(0x1000, 8, QUEUE=1, GEN=2, TAG=7), mv(0x1008, 8, QUEUE=1, GEN=2, TAG=8)]
    r = ReadMover(mem_pattern(), B64)
    res = [x for c in cmds for x in r.run(c)]
    assert check_results(cmds, res, "read", gens={1: 2}) == []
    assert check_results(cmds, res[:1], "read")                                   # missing result
    assert check_results(cmds, res[::-1], "read")                                 # out of order
    assert check_results(cmds, res, "read", gens={1: 3})                          # stale GEN
    bad = [dict(res[0], BYTES=4), res[1]]
    assert check_results(cmds, bad, "read")                                       # short read
    assert check_results(cmds, res, "read", first_tid=5)                          # TID sequence


def test_check_results_write_rules():
    w = WriteMover(bytearray(1 << 16), B64)
    w.feed(STREAM, 0, beats_of(bytes(20), 8))
    cmds = [mv(0x1000, 64)]
    res = [wr(w, cmds[0])]
    assert check_results(cmds, res, "write") == []
    assert check_results(cmds, [dict(res[0], END=0)], "write")                    # silent short write
    assert check_results(cmds, [dict(res[0], FLUSHED=1)], "write")                # END and FLUSHED
    assert check_results(cmds, [dict(res[0], END=0, BYTES=64, DROP=1)], "write")  # DROP without TRUNC
    ctrl = [mv(0x1000, 32, PORT=CONTROL, CLASS=QUEUE_CLASS)]
    assert check_results(ctrl, [dict(res[0], END=0, BYTES=0, FLUSHED=1)], "write")  # CONTROL never flushed
    trunc = [mv(0x1000, 64, TRUNC=1)]
    assert check_results(trunc, [dict(res[0], END=0, BYTES=64)], "write")         # TRUNC without DROP


def test_open_chain_blocks_memory_quiescence():
    # an 8-byte JOIN command fills its beat and returns its result, but the chain
    # still owes an END: a queue RESET must not be allowed yet
    r = ReadMover(mem_pattern(), B64)
    assert len(r.run(mv(0x1000, 8, JOIN=1, QUEUE=2))) == 1
    assert not r.quiescent(2) and r.quiescent(0)
    r.run(mv(0x2000, 3, QUEUE=2))
    assert r.quiescent(2)


def test_fault_mid_chain_still_issues_the_chain_tail():
    # FAULT cancels unissued work, but not the rest of a started chain:
    # cancelling it would leave the queue unable to ever become quiescent
    fsm = QueueFsm("PKT_TX")
    for c in ("CONFIGURE", "ENABLE"):
        assert fsm.command(c)
    r = ReadMover(mem_pattern(), B64)
    assert len(r.run(mv(0x1000, 8, JOIN=1, QUEUE=0))) == 1
    fsm.fault("DESC_UNSUPPORTED")
    pub = CqPublisher(CqCredits(16))
    pub.fault(0)                                               # this packet's ERROR entry is owed
    assert not queue_mem_quiescent(0, [r], pub.owed)
    assert not fsm.command("RESET", mem_quiescent=queue_mem_quiescent(0, [r], pub.owed))
    r.run(mv(0x2000, 3, QUEUE=0))                              # the tail is still issued
    pub.complete(0)
    pub.step()
    pub.status_written()
    assert fsm.command("RESET", mem_quiescent=queue_mem_quiescent(0, [r], pub.owed))


def test_global_reset_with_full_cq_and_open_chain():
    # the owed publication is cancelled, but a 3-byte JOIN command holds its
    # result until the chain tail closes its beat: the tail is still issued
    cq = CqCredits(4)
    cq.publish(4, reserved=False)
    pub = CqPublisher(cq)
    pub.fault(0)
    pub.complete(0)
    assert pub.step() == 0 and pub.owed == 1           # the ERROR entry waits for CQ space
    r = ReadMover(mem_pattern(), B64)
    assert r.run(mv(0x1000, 3, JOIN=1)) == []
    pub.global_reset()
    assert pub.owed == 0 and not global_reset_ready([r])
    assert len(r.run(mv(0x2000, 5))) == 2
    assert global_reset_ready([r])


def test_stalled_read_port_holds_its_command():
    r = ReadMover(mem_pattern(), B64)
    r.stalled.add((STREAM, 0))
    assert r.run(mv(0x1000, 20)) == []                         # not AXI-complete
    assert r.ports[(STREAM, 0)] == [] and not r.quiescent(0)
    [res] = r.drain((STREAM, 0))
    assert res["BYTES"] == 20 and len(r.ports[(STREAM, 0)]) == 3 and r.ports[(STREAM, 0)][-1].end


def test_global_reset_drains_a_stalled_output_into_discard():
    # FRAME_RD-like output behind a dead sink, plus an open chain on another
    # queue: the reset discards the port and still issues the chain tail
    r = ReadMover(mem_pattern(), B64)
    r.stalled.add((STREAM, 0))
    assert r.run(mv(0x1000, 64)) == []
    assert r.run(mv(0x3000, 3, JOIN=1, QUEUE=1)) == []
    pub = CqPublisher(CqCredits(16))
    pub.fault(0)
    pub.global_reset()
    assert pub.owed == 0 and not global_reset_ready([r])      # the dead sink still blocks
    assert len(r.drain((STREAM, 0), discard=True)) == 1        # stream interface reset
    assert len(r.discarded[(STREAM, 0)]) == 8 and r.ports[(STREAM, 0)] == []
    assert not global_reset_ready([r])
    assert len(r.run(mv(0x4000, 5, QUEUE=1))) == 2
    assert global_reset_ready([r])


def test_reset_discard_persists_for_a_same_port_chain_tail():
    # 11-byte JOIN: one full beat stalls, 3 bytes wait in a partial beat; after
    # the reset discards the port, the tail's beat (old and new bytes) is
    # discarded too, even though the sink is still stalled
    r = ReadMover(mem_pattern(), B64, auto_accept=False)
    key = (STREAM, 0)
    r.stalled.add(key)
    assert r.run(mv(0x1000, 11, JOIN=1)) == []
    assert r.drain(key, discard=True) == [] and len(r.discarded[key]) == 1
    r.stalled.add(key)                                         # the sink stays dead
    assert len(r.run(mv(0x2000, 5))) == 2                      # both results retire
    assert r.ports.get(key, []) == [] and len(r.discarded[key]) == 2
    assert r.discarded[key][-1].end and len(r.discarded[key][-1].data) == 8
    with pytest.raises(RuntimeError):
        r.reset_complete()                                     # results not accepted yet
    assert r.outstanding == 2
    r.accept()
    r.reset_complete()
    assert not r.discarding
    r.stalled.discard(key)
    [res] = r.run(mv(0x3000, 4))                               # the port is reused
    assert res["TID"] == 0 and r.ports[key][-1].end and len(r.discarded[key]) == 2


def test_write_mover_reset_restarts_tid_and_clears_resync():
    mem = bytearray(1 << 16)
    w = WriteMover(mem, B64)
    w.feed(STREAM, 0, [Beat(bytes(range(1, 9)))])
    assert wr(w, mv(0x1000, 5))["TID"] == 0
    w.flush.add(0)                                             # global reset step 1
    w.service()                                                # mid-segment: resync starts
    assert (STREAM, 0) in w._dropping
    w.reset_complete()
    assert not w.flush and not w.sources
    w.feed(STREAM, 0, beats_of(bytes([0xAA]) * 3, 8))          # a new segment, not dropped
    r = wr(w, mv(0x2000, 64))
    assert (r["TID"], r["BYTES"], r["END"]) == (0, 3, 1) and mem[0x2000:0x2003] == bytes([0xAA]) * 3


def test_write_mover_reset_waits_for_a_command():
    w = WriteMover(bytearray(1 << 16), B64)
    assert wr(w, mv(0x1000, 8)) is None                        # waits for source data
    with pytest.raises(RuntimeError):
        w.reset_complete()


def test_unaccepted_result_blocks_quiescence_and_holds_credit():
    r = ReadMover(mem_pattern(), B64, auto_accept=False)
    for _ in range(SPEC.max_cmds):
        r.run(mv(0x1000, 1, QUEUE=1))
    assert r.outstanding == SPEC.max_cmds and not r.quiescent(1)
    with pytest.raises(RuntimeError):
        r.run(mv(0x1000, 1))                                   # no credit left
    assert len(r.accept()) == SPEC.max_cmds and r.quiescent(1)
    r.run(mv(0x1000, 1))


def test_held_chain_results_count_against_max_cmds():
    r = ReadMover(mem_pattern(), B64)
    assert r.run(mv(0x1000, 1, JOIN=1)) == []                  # holds every later result
    for _ in range(SPEC.max_cmds - 1):
        assert r.run(mv(0x1000, 1, QUEUE=1)) == []
    with pytest.raises(RuntimeError):
        r.run(mv(0x1000, 1, QUEUE=1))


def test_drop_report_blocks_quiescence_until_accepted():
    w = WriteMover(bytearray(1 << 16), B64, auto_accept=False)
    w.feed(STREAM, 0, [Beat(bytes(8)), Beat(bytes(8))])
    wr(w, mv(0x1000, 8, TRUNC=1))
    w.accept()                                                 # result accepted, report still owed
    assert not w.quiescent(0)
    w.flush.add(0)
    w.service()                                                # early report sent, not yet accepted
    assert w.drops[(STREAM, 0)][0]["FLUSHED"] == 1 and not w.quiescent(0)
    w.accept()
    assert w.quiescent(0)                                      # resynchronisation does not count


def test_idle_flush_starts_resync_without_a_command():
    mem = bytearray(1 << 16)
    w = WriteMover(mem, B64)
    w.feed(STREAM, 0, [Beat(bytes(range(1, 9)))])
    wr(w, mv(0x1000, 5))
    w.flush.add(0)
    w.service()                                                # no command issued while flushed
    w.flush.discard(0)
    w.feed(STREAM, 0, [Beat(bytes(range(9, 13)), end=True), Beat(bytes([0xAA]) * 3, end=True)])
    r = wr(w, mv(0x2000, 64))
    assert (r["BYTES"], r["END"]) == (3, 1) and mem[0x2000:0x2003] == bytes([0xAA]) * 3


def test_no_dre_never_starts_mid_beat():
    w = WriteMover(bytearray(1 << 16), ALIGNED)
    w.feed(STREAM, 0, beats_of(bytes(24), 8))
    wr(w, mv(0x1000, 5))
    with pytest.raises(ValueError, match="DRE"):
        wr(w, mv(0x2000, 64))
    t = WriteMover(bytearray(1 << 16), ALIGNED)                # a TRUNC tail needs no shifter
    t.feed(STREAM, 0, beats_of(bytes(24), 8) + beats_of(bytes(4), 8))
    wr(t, mv(0x1000, 5, TRUNC=1))
    assert wr(t, mv(0x2000, 64))["BYTES"] == 4


def test_stop_is_not_quiescent_while_publication_is_owed():
    # an RX command is flushed and its result accepted, but the ABORTED CQ entry
    # and the status update are still owed: STOPPING must not end yet
    fsm = QueueFsm("PKT_RX")
    for c in ("CONFIGURE", "ENABLE", "STOP"):
        assert fsm.command(c)
    w = WriteMover(bytearray(1 << 16), B64, auto_accept=False)
    w.feed(STREAM, 0, [Beat(bytes(8))])
    rx = mv(0x1000, 64)
    assert wr(w, rx) is None
    w.flush.add(0)
    assert wr(w, rx)["FLUSHED"] == 1
    w.accept()
    cq = CqCredits(4)
    assert cq.publish(4, reserved=False)                       # CQ full, not consumed yet
    pub = CqPublisher(cq)
    pub.complete(0)                                            # the ABORTED entry
    assert pub.step() == 0 and pub.owed == 1                   # waits for CQ space
    assert w.quiescent(0) and not queue_mem_quiescent(0, [w], pub.owed)
    fsm.step(mem_quiescent=queue_mem_quiescent(0, [w], pub.owed), stream_boundary=True)
    assert fsm.state == "STOPPING"
    cq.consume(1)                                              # software keeps consuming
    for addr, n, done in ((0x8000, 32, pub.step), (0x9000, 64, pub.status_written)):
        w.feed(CONTROL, 0, beats_of(bytes(n), 8))              # CONTROL writes ignore flush
        assert wr(w, mv(addr, n, PORT=CONTROL, CLASS=QUEUE_CLASS))["FLUSHED"] == 0
        assert not queue_mem_quiescent(0, [w], pub.owed)        # result not accepted yet
        w.accept()
        done()
    assert pub.next_seq == 1 and queue_mem_quiescent(0, [w], pub.owed)
    fsm.step(mem_quiescent=True, stream_boundary=True)
    assert fsm.state == "QUIESCENT"


def test_tid_wraps():
    r = ReadMover(mem_pattern(), B64)
    cmds = [mv(0x1000, 1) for _ in range(300)]
    res = [x for c in cmds for x in r.run(c)]
    assert res[256]["TID"] == 0 and check_results(cmds, res, "read") == []


def test_check_beats_rules():
    assert check_beats([Beat(bytes(4))], 8)                                       # partial without END
    assert check_beats([Beat(bytes(8)), Beat(b"", end=True)], 8)                  # empty END after data
    assert check_beats([Beat(b"", end=True)], 8) == []                            # empty segment
    assert check_beats([Beat(bytes(8), tag=1, end=True)], 8, source=True)         # source TAG


def test_random_write_streams_match_memory():
    rng = random.Random(7)
    for _ in range(300):
        mem = bytearray(1 << 16)
        w = WriteMover(mem, B64)
        pkt = bytes(rng.randrange(256) for _ in range(rng.randrange(1, 300)))
        w.feed(STREAM, 0, beats_of(pkt, 8))
        out, addr, done = bytearray(), 0x1000, False
        while not done:
            n = rng.randrange(1, 64)
            res = wr(w, mv(addr, n))
            out += mem[addr:addr + res["BYTES"]]
            assert res["BYTES"] <= n
            done = bool(res["END"])
            for x in w.xfers:
                assert x.addr // PAGE == (x.end - 1) // PAGE
            addr += 0x100
        assert bytes(out) == pkt
