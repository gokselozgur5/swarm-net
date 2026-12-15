"""Unit tests for 4D airspace corridor reservation and conflict-free slot booking."""

import math

import pytest

from swarm_net.airspace import AirspaceManager, Corridor4D, corridors_conflict, _segment_distance


def test_segment_distance_rejects_near_zero_second_segment() -> None:
    a0, a1 = (1, 0, 0), (2, 0, 0)
    origin = (0, 0, 0)
    assert _segment_distance(a0, a1, origin, (0.0, 0, 0)) == 1.0
    with pytest.raises(ValueError, match="second segment length squared must be at least 1e-12"):
        _segment_distance(a0, a1, origin, (9.99999999999e-7, 0, 0))
    assert _segment_distance(a0, a1, origin, (1e-6, 0, 0)) == 0.999999
    assert _segment_distance(a0, a1, origin, (1e-5, 0, 0)) == 0.99999


def test_segment_distance_rejects_near_zero_first_segment() -> None:
    other0, other1 = (1, 0, 0), (2, 0, 0)
    origin = (0, 0, 0)
    assert _segment_distance(origin, (0.0, 0, 0), other0, other1) == 1.0
    with pytest.raises(ValueError, match="first segment length squared must exceed 1e-12"):
        _segment_distance(origin, (1e-6, 0, 0), other0, other1)
    just_over = math.sqrt(1.000001e-12)
    assert _segment_distance(origin, (just_over, 0, 0), other0, other1) == 0.9999989999995
    assert _segment_distance(origin, (1e-5, 0, 0), other0, other1) == 0.99999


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


@pytest.mark.parametrize(
    ("step", "max_shift"),
    [
        (0.0, 50.0),
        (-5.0, 50.0),
        (math.nan, 50.0),
        (math.inf, 50.0),
        (-math.inf, 50.0),
        (5.0, -1.0),
        (5.0, math.nan),
        (5.0, math.inf),
        (5.0, -math.inf),
    ],
)
def test_find_next_slot_rejects_invalid_step_and_max_shift(
    step: float, max_shift: float
) -> None:
    mgr = AirspaceManager()
    corridor = Corridor4D((0, 0, 10), (100, 0, 10), radius=5.0, t_start=0.0, t_end=20.0)
    with pytest.raises(ValueError):
        mgr.find_next_slot(corridor, step=step, max_shift=max_shift)


@pytest.mark.parametrize(
    ("first_pts", "second_pts"),
    [
        (((0, 0, 10), (100, 0, 10)), ((50, 0, 10), (150, 0, 10))),
        (((0, 0, 10), (100, 0, 10)), ((150, 0, 10), (50, 0, 10))),
        (((0, 0, 10), (100, 0, 10)), ((50, 3, 10), (150, 3, 10))),
        (((0, 0, 10), (100, 0, 10)), ((100, 0, 10), (200, 0, 10))),
        (((0, 0, 10), (100, 0, 10)), ((50, 0, 10), (50, 0, 10))),
    ],
)
def test_parallel_collinear_and_hover_conflicts_are_symmetric(
    first_pts: tuple[tuple[float, float, float], tuple[float, float, float]],
    second_pts: tuple[tuple[float, float, float], tuple[float, float, float]],
) -> None:
    x = Corridor4D(first_pts[0], first_pts[1], radius=5.0, t_start=0.0, t_end=20.0)
    y = Corridor4D(second_pts[0], second_pts[1], radius=5.0, t_start=0.0, t_end=20.0)
    assert corridors_conflict(x, y) is True
    assert corridors_conflict(y, x) is True
    for first, second in ((x, y), (y, x)):
        mgr = AirspaceManager()
        assert mgr.reserve("uav-1", first) is not None
        assert mgr.reserve("uav-2", second) is None


def test_find_next_slot_shifts_collinear_overlap() -> None:
    mgr = AirspaceManager()
    reserved = Corridor4D((50, 0, 10), (150, 0, 10), radius=5.0, t_start=0.0, t_end=20.0)
    candidate = Corridor4D((0, 0, 10), (100, 0, 10), radius=5.0, t_start=0.0, t_end=20.0)
    assert mgr.reserve("uav-1", reserved) is not None
    slot = mgr.find_next_slot(candidate, step=5.0, max_shift=50.0)
    assert slot is not None and slot.t_start == 20.0


@pytest.mark.parametrize(
    ("step", "max_shift", "reserved", "expected_t_start"),
    [
        (0.1, 0.3, True, 0.3),
        (0.3, 0.3, True, 0.3),
        (0.4, 0.3, True, None),
        (0.1, 0.3, False, 0.0),
    ],
)
def test_find_next_slot_keeps_summed_step_at_maximum(
    step: float, max_shift: float, reserved: bool, expected_t_start: float | None
) -> None:
    mgr = AirspaceManager()
    candidate = Corridor4D((0, 0, 0), (10, 0, 0), 5.0, 0.0, 0.1)
    if reserved:
        occupant = Corridor4D((0, 0, 0), (10, 0, 0), 5.0, 0.0, 0.3)
        assert mgr.reserve("a", occupant) is not None
    slot = mgr.find_next_slot(candidate, step=step, max_shift=max_shift)
    if expected_t_start is None:
        assert slot is None
    else:
        assert slot is not None and slot.t_start == expected_t_start


@pytest.mark.parametrize(
    "kwargs",
    [
        {"radius": float("nan")},
        {"radius": float("inf")},
        {"t_start": float("nan")},
        {"t_end": float("inf")},
        {"start": (float("nan"), 0.0, 0.0)},
        {"end": (0.0, float("inf"), 0.0)},
    ],
)
def test_corridor_rejects_non_finite_values(kwargs):
    base = {"start": (0.0, 0.0, 0.0), "end": (10.0, 0.0, 0.0), "radius": 5.0, "t_start": 0.0, "t_end": 10.0}
    base.update(kwargs)
    with pytest.raises(ValueError):
        Corridor4D(**base)
