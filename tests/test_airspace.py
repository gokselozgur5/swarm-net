"""Unit tests for 4D airspace corridor reservation and conflict-free slot booking."""

import pytest

from swarm_net.airspace import AirspaceManager, Corridor4D, corridors_conflict


def test_corridor_validation() -> None:
    with pytest.raises(ValueError):
        Corridor4D((0, 0, 10), (10, 0, 10), radius=0.0, t_start=0.0, t_end=10.0)
    with pytest.raises(ValueError):
        Corridor4D((0, 0, 10), (10, 0, 10), radius=2.0, t_start=10.0, t_end=5.0)


def test_corridors_conflict_time_and_space() -> None:
    c1 = Corridor4D((0, 0, 10), (100, 0, 10), radius=5.0, t_start=0.0, t_end=20.0)
    c2 = Corridor4D((50, -4, 10), (50, 4, 10), radius=5.0, t_start=10.0, t_end=30.0)
    c_later = Corridor4D((50, -4, 10), (50, 4, 10), radius=5.0, t_start=20.0, t_end=40.0)
    c_far = Corridor4D((0, 50, 10), (100, 50, 10), radius=5.0, t_start=0.0, t_end=20.0)
    assert corridors_conflict(c1, c2) is True
    assert corridors_conflict(c1, c_later) is False
    assert corridors_conflict(c1, c_far) is False


def test_reserve_cancel_and_find_next_slot() -> None:
    mgr = AirspaceManager()
    c1 = Corridor4D((0, 0, 10), (100, 0, 10), radius=5.0, t_start=0.0, t_end=20.0)
    r1 = mgr.reserve("uav-1", c1)
    assert r1 is not None
    assert mgr.reserve("uav-2", c1) is None

    slot = mgr.find_next_slot(c1, step=5.0, max_shift=50.0)
    assert slot is not None and slot.t_start == 20.0
    assert mgr.reserve("uav-2", slot) is not None

    assert mgr.cancel(r1.reservation_id) is True
    assert mgr.cancel(r1.reservation_id) is False
    assert mgr.reserve("uav-3", c1) is not None


@pytest.mark.parametrize("gap,conflict", [(9.99, True), (10.0, True), (10.01, False)])
def test_reservation_respects_combined_corridor_radii(gap, conflict):
    first = Corridor4D((0, 0, 10), (100, 0, 10), radius=3, t_start=0, t_end=20)
    second = Corridor4D((0, gap, 10), (100, gap, 10), radius=7, t_start=0, t_end=20)
    assert corridors_conflict(first, second) is conflict
    manager = AirspaceManager()
    assert manager.reserve("first", first) is not None
    assert (manager.reserve("second", second) is None) is conflict
