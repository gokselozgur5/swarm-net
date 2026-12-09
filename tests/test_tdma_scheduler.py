"""Tests for deterministic two-hop collision-free TDMA scheduling."""

import pytest

from swarm_net.tdma_scheduler import TDMAConfig, TDMAScheduler


def test_tdma_config_validation() -> None:
    with pytest.raises(ValueError):
        TDMAConfig(num_slots=0)
    with pytest.raises(ValueError):
        TDMAConfig(slot_duration_ms=0.0)


def test_tdma_config_rejects_non_finite_duration_and_bool_slots() -> None:
    with pytest.raises(ValueError):
        TDMAConfig(slot_duration_ms=float("nan"))
    with pytest.raises(ValueError):
        TDMAConfig(slot_duration_ms=float("inf"))
    with pytest.raises(ValueError):
        TDMAConfig(num_slots=True)


def test_line_topology_avoids_two_hop_collisions() -> None:
    adj = {
        "n1": {"n2"},
        "n2": {"n1", "n3"},
        "n3": {"n2", "n4"},
        "n4": {"n3"},
    }
    scheduler = TDMAScheduler(TDMAConfig(num_slots=4))
    schedule = scheduler.allocate(adj)

    assert not scheduler.has_collision(schedule, adj)
    assert schedule.slot_for_node("n1") != schedule.slot_for_node("n3")
    assert schedule.slot_for_node("n2") != schedule.slot_for_node("n4")
    assert schedule.slot_for_node("n1") == schedule.slot_for_node("n4")


def test_empty_and_insufficient_slots() -> None:
    scheduler = TDMAScheduler(TDMAConfig(num_slots=2))
    empty_sched = scheduler.allocate({})
    assert empty_sched.utilization() == 0.0

    triangle = {"a": {"b", "c"}, "b": {"a", "c"}, "c": {"a", "b"}}
    with pytest.raises(RuntimeError):
        scheduler.allocate(triangle)


def test_nodes_at_slot_and_utilization() -> None:
    adj = {"a": {"b"}, "b": {"a"}}
    scheduler = TDMAScheduler(TDMAConfig(num_slots=4))
    schedule = scheduler.allocate(adj)

    assert schedule.utilization() == pytest.approx(0.5)
    slot_a = schedule.slot_for_node("a")
    assert slot_a is not None
    assert schedule.nodes_at_slot(slot_a + 4) == ["a"]


def test_asymmetric_one_sided_link_avoids_collision() -> None:
    adj = {"a": {"b"}, "b": set()}
    scheduler = TDMAScheduler(TDMAConfig(num_slots=4))
    schedule = scheduler.allocate(adj)

    assert not scheduler.has_collision(schedule, adj)
    assert schedule.slot_for_node("a") != schedule.slot_for_node("b")


def test_asymmetric_two_hop_chain_avoids_collision() -> None:
    adj = {"a": {"b"}, "b": {"a", "c"}, "c": set()}
    scheduler = TDMAScheduler(TDMAConfig(num_slots=4))
    schedule = scheduler.allocate(adj)

    assert not scheduler.has_collision(schedule, adj)
    assert len({schedule.slot_for_node(n) for n in ("a", "b", "c")}) == 3


def test_neighbor_only_node_receives_distinct_slot() -> None:
    adj = {"a": {"b"}}
    scheduler = TDMAScheduler(TDMAConfig(num_slots=4))
    schedule = scheduler.allocate(adj)

    assert schedule.slot_for_node("b") is not None
    assert schedule.slot_for_node("a") != schedule.slot_for_node("b")
    assert not scheduler.has_collision(schedule, adj)
