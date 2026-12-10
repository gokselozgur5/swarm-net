"""Unit tests for swarm_net.lamport_vector_clock."""

import pytest

from swarm_net.lamport_vector_clock import CausalOrder, LamportVectorClock


def test_guards_reject_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        LamportVectorClock(0)
    c2 = LamportVectorClock(2)
    with pytest.raises(IndexError):
        c2.tick(2)
    with pytest.raises(IndexError):
        c2.tick(-1)
    c3 = LamportVectorClock(3)
    with pytest.raises(ValueError):
        c2.merge(c3)
    with pytest.raises(ValueError):
        c2.compare(c3)


def test_tick_merge_and_causal_ordering() -> None:
    a = LamportVectorClock(2)
    b = LamportVectorClock(2)
    assert a.compare(b) is CausalOrder.EQUAL
    assert a.tick(0) == 1
    assert b.compare(a) is CausalOrder.BEFORE
    assert a.compare(b) is CausalOrder.AFTER
    assert b.tick(1) == 1
    assert a.compare(b) is CausalOrder.CONCURRENT
    b.merge(a)
    assert b.clocks == (1, 1)
    assert a.compare(b) is CausalOrder.BEFORE
