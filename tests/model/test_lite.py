# axidmaZero - lite personality model tests
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import random

import pytest

from axidmazero_model.lite import (Channel, LiteParams, Moderation, Result, bursts, diff16, last_strobe,
                                   prod_legal, ring_base_legal, round_up, rx_packet, slot_addr, tx_tuser,
                                   validate)
from axidmazero_model.lite_abi import load_lite_abi

ABI = load_lite_abi()
RING = LiteParams()
DIRECT = LiteParams(descriptor_ring=0)


# -- build parameters -------------------------------------------------------

def test_default_builds_are_legal():
    assert RING.problems() == [] and DIRECT.problems() == []
    assert RING.slots == 2 and DIRECT.slots == 1


@pytest.mark.parametrize("kw", [dict(ring_log2=3), dict(ring_log2=15), dict(stride_log2=5),
                                dict(descriptor_ring=0, tx_slots=2), dict(max_len=0), dict(max_len=65536),
                                dict(rx_cap_max=2046), dict(max_burst=12), dict(rx_fifo_words=24),
                                dict(clk_hz=125_500_000), dict(rx_drop=2), dict(st_bytes_log2=1),
                                dict(packet_prefetch=1), dict(packet_prefetch=2, st_bytes_log2=2, outstanding=4),
                                dict(packet_prefetch=1, st_bytes_log2=2, outstanding=4, tx_slots=1),
                                dict(tx_user=2), dict(addr_bits=31), dict(addr_bits=65)])
def test_illegal_builds(kw):
    assert LiteParams(**kw).problems()


def test_lite_info_words():
    assert RING.lite_info() == 0x0050C817             # ring, cut-through, count/age, no RX_DROP
    assert LiteParams(rx_drop=1).lite_info() == 0x0050C81F
    assert DIRECT.lite_info() == 0x00B00006
    assert RING.lite_limits() == 0x08002010


def test_stream_width_discovery():
    wide = LiteParams(st_bytes_log2=2)
    assert wide.problems() == []
    assert RING.version_word() == 0x00060000 and RING.bus_info() == 0x00022020
    assert wide.version_word() == 0x00070000 and wide.bus_info() == 0x02022020


def test_packet_prefetch_build_parameter():
    params = LiteParams(st_bytes_log2=2, outstanding=4, packet_prefetch=1)
    assert params.problems() == [] and params.rtl_parameters()["PACKET_PREFETCH"] == 1
    assert params.lite_info() == LiteParams(st_bytes_log2=2, outstanding=4).lite_info()


def test_tx_user_build_parameter():
    for base in (RING, DIRECT, LiteParams(st_bytes_log2=2)):
        p = LiteParams(**{**base.__dict__, "tx_user": 1})
        assert p.problems() == [] and p.rtl_parameters()["TX_USER"] == 1
        assert p.lite_info() == base.lite_info() | (1 << 25)
        assert p.version_word() == 0x00080000            # ABI 0.8 for either stream width
    assert "TX_USER" not in RING.rtl_parameters()       # default builds keep their parameter list


@pytest.mark.parametrize("bits", [33, 40, 48, 64])
def test_addr_hi_build_parameter(bits):
    for base in (RING, DIRECT, LiteParams(st_bytes_log2=2, tx_user=1)):
        p = LiteParams(**{**base.__dict__, "addr_bits": bits})
        assert p.problems() == [] and p.rtl_parameters()["ADDR_BITS"] == bits
        assert p.lite_info() == base.lite_info() | (1 << 26)
        assert p.version_word() == 0x00090000            # ABI 0.9 whatever else the build has
        assert p.bus_info() == (base.bus_info() & ~0xFFFF) | bits | (bits << 8)
    assert "ADDR_BITS" not in RING.rtl_parameters()     # 32-bit builds keep their parameter list
    assert RING.bus_info() == 0x00022020 and RING.addr_hi_mask == 0


def test_addr_hi_register():
    p = LiteParams(addr_bits=40, ring_log2=4)
    ch = Channel("TX", p)
    ch.write_rws("ADDR_HI", 0xFFFF_FF12)                # only bits 7:0 are built at 40 bits
    assert ch.addr_hi == 0x12 and ch.bus_addr(0x400) == 0x12_0000_0400
    ch.write_rws("RING_BASE", 0x400)
    ch.write_cmd(1)
    ch.write_rws("ADDR_HI", 0x34)                       # RWS: ignored outside DISABLED
    assert ch.state == "CONFIGURED" and ch.addr_hi == 0x12
    ch.write_cmd(4)                                     # an accepted RESET clears it
    assert ch.state == "DISABLED" and ch.addr_hi == 0
    ch32 = Channel("RX")
    ch32.write_rws("ADDR_HI", 0xFF)                     # not built at 32 bits
    assert ch32.addr_hi == 0 and ch32.bus_addr(0x1000) == 0x1000


def test_tlast_tuser_validation_and_tuser():
    txu = LiteParams(tx_user=1)
    bad = 1 << 17
    assert validate("TX", 0x1000, bad | 60, txu) is None
    assert validate("TX", 0x1000, bad | (1 << 16) | 60, txu) is None
    assert validate("TX", 0x1000, bad | 60, RING) == "DESC_MALFORMED"
    assert validate("RX", 0x1000, bad | 64, txu) == "DESC_MALFORMED"
    assert validate("TX", 0x1000, bad, txu) == "DESC_MALFORMED"           # length 0 still malformed
    assert validate("TX", 0x1000, (1 << 18) | 60, txu) == "DESC_MALFORMED"
    # one bit per stream beat, high only on the TLAST beat of a flagged packet
    assert tx_tuser(bad | 9, txu) == [False] * 8 + [True]
    assert tx_tuser(9, txu) == [False] * 9
    wide = LiteParams(tx_user=1, st_bytes_log2=2)
    assert tx_tuser(bad | 9, wide) == [False, False, True]
    assert tx_tuser(bad | 1, wide) == [True]


# -- ring ownership ---------------------------------------------------------

def test_prod_rules_and_wrap():
    n = 16
    assert prod_legal(16, 0, 0, n) and not prod_legal(17, 0, 0, n)
    assert prod_legal(5, 5, 0, n)                       # rewrite is a no-op
    assert not prod_legal(4, 5, 0, n)                   # backwards = huge advance
    assert prod_legal(0x0005, 0xFFF8, 0xFFF6, n)        # across the 16-bit wrap
    assert not prod_legal(0x10005, 0, 0, n)             # upper bits set
    assert diff16(3, 0xFFFE) == 5


def test_slot_addresses_and_base():
    p = LiteParams(ring_log2=4)
    assert slot_addr(0x10000, 17, p) == 0x10000 + 64
    assert ring_base_legal(0x400, p) and not ring_base_legal(0x200, p)
    assert not ring_base_legal(0xFFFFFC00, LiteParams(ring_log2=5))


# -- validation -------------------------------------------------------------

@pytest.mark.parametrize("kind,addr,ctl,want", [
    ("TX", 0x1000, 60, None), ("TX", 0x1000, 0, "DESC_MALFORMED"), ("TX", 0x1000, 1 << 17, "DESC_MALFORMED"),
    ("TX", 0x1002, 60, "DESC_UNSUPPORTED"), ("TX", 0x1000, 1519, "DESC_UNSUPPORTED"),
    ("TX", 0xFFFFFFFC, 5, "BOUNDS"), ("TX", 0xFFFFFFFC, 4, None),
    ("RX", 0x1000, 2048, None), ("RX", 0x1000, 62, "DESC_UNSUPPORTED"), ("RX", 0x1000, 2052, "DESC_UNSUPPORTED"),
    ("RX", 0xFFFFF800, 2048, None), ("RX", 0xFFFFF804, 2048, "BOUNDS"),
    ("TX", 0x1000, (1 << 16) | 60, None),             # FORCE_IRQ is a valid flag
])
def test_validate(kind, addr, ctl, want):
    assert validate(kind, addr, ctl, RING) == want


# -- bursts -----------------------------------------------------------------

def test_bursts_end_at_aligned_addresses():
    assert bursts(0x1000, 60, 16) == [(0x1000, 15)]
    assert bursts(0x1000, 65, 16) == [(0x1000, 16), (0x1040, 1)]
    assert bursts(0x1FF8, 16, 16) == [(0x1FF8, 2), (0x2000, 2)]
    assert bursts(0x1008, 100, 16) == [(0x1008, 14), (0x1040, 11)]   # ends at aligned addresses
    assert last_strobe(61) == 0x1 and last_strobe(64) == 0xF and last_strobe(63) == 0x7


def test_bursts_random_cover_exactly():
    rnd = random.Random(1)
    for _ in range(500):
        addr = rnd.randrange(0, 1 << 20) * 4
        n = rnd.randrange(1, 4000)
        mb = rnd.choice((4, 8, 16, 32))
        b = bursts(addr, n, mb)
        assert sum(k for _, k in b) * 4 == round_up(n)
        pos = addr
        for a, k in b:
            assert a == pos and 1 <= k <= mb and a // 4096 == (a + 4 * k - 1) // 4096
            assert (a + 4 * k) % (4 * mb) == 0 or pos + 4 * k == addr + round_up(n)
            pos += 4 * k


# -- RX results -------------------------------------------------------------

def test_rx_results():
    data = bytes(range(70))
    assert rx_packet(128, data)[0] == Result(70)
    r, w = rx_packet(64, data)
    assert r == Result(64, truncated=True) and w == data[:64] and r.cls == "TRUNCATED"
    assert rx_packet(70 + 2, data)[0].truncated is False
    assert rx_packet(68, data[:68])[0] == Result(68)                    # exact capacity
    errs = [False] * 70
    errs[69] = True
    assert rx_packet(64, data, errs)[0] == Result(64, bad=True, truncated=True)   # bad in the dropped tail
    r, w = rx_packet(128, data, errs, cut=10)
    assert r == Result(10, aborted=True) and w == data[:10] and r.cls == "ABORTED"
    with pytest.raises(ValueError):
        rx_packet(128, data, cut=70)


def test_result_word_layout():
    w = Result(64, bad=True, truncated=True).word()
    assert w & 0xFFFF == 64 and (w >> 16) & 0xFF == 0x02 and (w >> 24) & 0x7 == 0b011


# -- moderation -------------------------------------------------------------

def test_arm_with_first_unconsumed_sequence():
    m = Moderation()
    assert m.arm(3, 4) is True and not m.armed       # behind: notify at once
    assert m.arm(4, 4) is False and m.armed


def test_count_threshold():
    m = Moderation()
    m.arm(0, 0)
    fires = [m.step(1, False, False, count=3, age_us=200) for _ in range(3)]
    assert fires == [False, False, True] and not m.armed
    assert m.step(1, False, False, 3, 200) is False   # disarmed


def test_age_threshold_and_zero_age():
    m = Moderation()
    m.arm(0, 0)
    assert m.step(0, False, True, 10, 2) is False     # ticks before a completion do not count
    assert m.step(1, False, False, 10, 2) is False
    assert m.step(0, False, True, 10, 2) is False
    assert m.step(0, False, True, 10, 2) is True
    m.arm(0, 0)
    assert m.step(1, False, False, 10, 0) is True


def test_live_lowering_fires_at_once_and_force():
    m = Moderation()
    m.arm(0, 0)
    for _ in range(5):
        assert m.step(1, False, False, 10, 255) is False
    assert m.step(0, False, False, 4, 255) is True    # COUNT lowered below n
    m.arm(0, 0)
    assert m.step(1, True, False, 10, 255) is True     # FORCE_IRQ


def test_saturation_keeps_255_reachable():
    m = Moderation()
    m.arm(0, 0)
    m.step(1, False, False, 255, 255)
    for _ in range(300):
        if m.step(0, False, True, 255, 255):
            break
    assert not m.armed and m.t == 255


# -- channel state machine --------------------------------------------------

def caused(ch, name):
    return bool(ch.irq_status & ABI.creg("IRQ_STATUS").field(name).mask)


def test_ring_lifecycle():
    ch = Channel("TX", LiteParams(ring_log2=4))
    ch.write_rws("RING_BASE", 0x400)
    ch.write_cmd(1)
    assert ch.state == "CONFIGURED" and ch.ring_base_l == 0x400
    assert ch.write_prod(3)
    ch.write_cmd(2)
    ch.complete(Result(60))
    assert ch.done == 1
    ch.write_cmd(3)
    ch.stopped()
    assert ch.state == "QUIESCENT" and caused(ch, "STOPPED")
    ch.write_cmd(4)
    assert ch.state == "DISABLED" and ch.prod == ch.done == 0 and ch.irq_status == 0


def test_bad_ring_base_and_illegal_commands():
    ch = Channel("RX", LiteParams(ring_log2=4))
    ch.write_rws("RING_BASE", 0x200)
    ch.write_cmd(1)
    assert ch.state == "DISABLED" and caused(ch, "CMD_ERR")
    ch.irq_status = 0
    ch.write_cmd(3)                                    # STOP in DISABLED
    assert caused(ch, "CMD_ERR")
    ch.irq_status = 0
    assert not ch.write_prod(1) and caused(ch, "CMD_ERR")
    ch.irq_status = 0
    ch.write_cmd(7)
    assert caused(ch, "CMD_ERR")


def test_illegal_prod_faults_without_seq():
    ch = Channel("TX", LiteParams(ring_log2=4))
    ch.write_cmd(1)
    assert not ch.write_prod(17)
    info = ABI.creg("ERROR_INFO")
    assert ch.state == "FAULT" and info.field("SEQ_VALID").get(ch.error_info) == 0
    assert info.field("CLASS").get(ch.error_info) == ABI.enums["errclass"]["SEQ_ILLEGAL"]
    ch.write_cmd(4, mem_quiet=False)
    assert ch.state == "FAULT" and caused(ch, "CMD_ERR")
    ch.write_cmd(4, mem_quiet=True, stream_quiet=False)
    assert ch.state == "FAULT"                         # TX also needs STREAM_QUIET
    ch.write_cmd(4)
    assert ch.state == "DISABLED" and ch.error_info == 0


def test_direct_submission_and_result():
    ch = Channel("RX", DIRECT)
    ch.write_cmd(1)
    ch.write_cmd(2)
    ch.addr = 0x2000
    assert ch.write_len(64)
    ch.addr = 0x3000                                   # staging only
    assert ch.snap_addr == 0x2000 and ch.busy
    assert not ch.write_len(64) and caused(ch, "CMD_ERR")
    ch.complete(Result(64, truncated=True))
    w = ch.status_word()
    f = ABI.creg("STATUS").field
    assert f("DONE_VALID").get(w) and not f("BUSY").get(w) and f("TRUNCATED").get(w)
    assert f("RESULT_CLASS").get(w) == 0x02 and ch.done == 1
    assert ch.write_len(64) and not ch.done_valid      # next LEN acknowledges the result


def test_rx_drop_cfg_needs_the_build():
    ch = Channel("RX", RING)
    ch.write_rws("CFG", 1)
    assert ch.cfg == 0
    ch = Channel("RX", LiteParams(rx_drop=1))
    ch.write_rws("CFG", 1)
    assert ch.cfg == 1
