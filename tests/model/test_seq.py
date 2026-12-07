# axidmaZero - ring sequence arithmetic tests
# Author: Leonardo Capossio - bard0 design - hello@bard0.com
# Copyright (c) 2026 Leonardo Capossio
# SPDX-License-Identifier: Apache-2.0

import random

import pytest

from axidmazero_model.seq import (MASK32, cq_arm_fires, cq_consumer_legal, cq_free, occupancy, ring_index,
                                  sq_producer_legal)


def test_ring_index_wraps():
    assert ring_index(0xFFFFFFFF, 4) == 15
    assert ring_index(0x100000000 & MASK32, 4) == 0


def test_full_ring_usable_no_hidden_slot():
    n = 16
    assert sq_producer_legal(n, 0, 0, n)
    assert not sq_producer_legal(n + 1, 0, 0, n)


def test_producer_across_32bit_wrap():
    n = 16
    p, c = 0xFFFFFFF8, 0xFFFFFFF8
    assert sq_producer_legal((p + n) & MASK32, p, c, n)
    assert not sq_producer_legal((p + n + 1) & MASK32, p, c, n)
    assert occupancy((p + n) & MASK32, c) == n


def test_producer_never_moves_backwards():
    assert not sq_producer_legal(4, 5, 0, 16)
    assert sq_producer_legal(5, 5, 0, 16)          # rewrite = no-op


def test_cq_consumer_cannot_pass_producer():
    assert cq_consumer_legal(7, 3, 7)
    assert not cq_consumer_legal(8, 3, 7)
    assert not cq_consumer_legal(2, 3, 7)
    assert cq_consumer_legal(2, 0xFFFFFFFE, 3)     # across wrap


def test_cq_arm_fires():
    assert not cq_arm_fires(5, 5, 5)               # nothing new
    assert cq_arm_fires(3, 5, 5)                   # behind the confirmed producer
    assert not cq_arm_fires(7, 5, 7)               # read in memory, not yet confirmed
    assert not cq_arm_fires(6, 5, 7)
    assert cq_arm_fires(8, 5, 7)                   # ahead of anything issued
    assert not cq_arm_fires(1, 0xFFFFFFFF, 2)      # across wrap
    assert cq_arm_fires(0xFFFFFFFE, 0xFFFFFFFF, 2)


def test_cq_free():
    assert cq_free(10, 4, 16) == 10
    with pytest.raises(ValueError):
        cq_free(40, 0, 16)


def test_random_walk_against_shadow_counter():
    rng = random.Random(0xA5D2)
    n = 64
    start = rng.randrange(1 << 32)
    prod = cons = start
    shadow_occ = 0
    for _ in range(20000):
        if rng.random() < 0.5:
            adv = rng.randrange(0, n + 3)
            ok = sq_producer_legal((prod + adv) & MASK32, prod, cons, n)
            assert ok == (shadow_occ + adv <= n)
            if ok:
                prod, shadow_occ = (prod + adv) & MASK32, shadow_occ + adv
        else:
            adv = rng.randrange(0, shadow_occ + 1)
            cons, shadow_occ = (cons + adv) & MASK32, shadow_occ - adv
        assert occupancy(prod, cons) == shadow_occ
