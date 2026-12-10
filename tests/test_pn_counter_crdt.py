"""Unit tests for the state-based PN-Counter CRDT."""

import copy
import pytest

from swarm_net.pn_counter_crdt import PnCounterCrdt


def test_rejects_empty_replica_id_and_negative_delta() -> None:
    counter = PnCounterCrdt()
    with pytest.raises(ValueError, match="replica_id"):
        counter.increment("", 1)
    with pytest.raises(ValueError, match="replica_id"):
        counter.decrement("   ", 1)
    with pytest.raises(ValueError, match="delta"):
        counter.increment("uav-1", -1)


def test_increment_decrement_and_negative_net_value() -> None:
    counter = PnCounterCrdt()
    counter.increment("uav-1", 10)
    counter.decrement("uav-1", 4)
    counter.decrement("uav-2", 9)
    assert counter.value() == -3


def test_merge_is_commutative_associative_and_idempotent() -> None:
    a = PnCounterCrdt()
    a.increment("r1", 5)
    a.decrement("r1", 2)
    b = PnCounterCrdt()
    b.increment("r2", 8)
    b.decrement("r1", 4)
    c = PnCounterCrdt()
    c.increment("r1", 7)

    ab = copy.deepcopy(a)
    ab.merge(b)
    ba = copy.deepcopy(b)
    ba.merge(a)
    assert ab == ba

    ab_c = copy.deepcopy(ab)
    ab_c.merge(c)
    bc = copy.deepcopy(b)
    bc.merge(c)
    a_bc = copy.deepcopy(a)
    a_bc.merge(bc)
    assert ab_c == a_bc

    before = copy.deepcopy(ab_c)
    ab_c.merge(before)
    assert ab_c == before
    assert ab_c.value() == 11
