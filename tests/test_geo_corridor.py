"""Unit tests for 3D airspace corridor reservation and deconfliction."""

import math

import pytest

from swarm_net.geo_corridor import (
    CorridorSpec,
    GeoCorridorManager,
    _altitude_allowed,
    corridor_contains_point,
    corridors_conflict,
    point_to_segment_distance,
    segment_to_segment_distance,
    suggest_altitude_shift,
    suggest_deconfliction,
    suggest_time_shift,
)
from swarm_net.models import Vec3


def test_corridor_spec_validation() -> None:
    with pytest.raises(ValueError):
        CorridorSpec(Vec3(0, 0, 10), Vec3(10, 0, 10), radius_m=0.0, t_start=0.0, t_end=10.0)
    with pytest.raises(ValueError):
        CorridorSpec(Vec3(0, 0, 10), Vec3(10, 0, 10), radius_m=5.0, t_start=10.0, t_end=10.0)
    with pytest.raises(ValueError):
        CorridorSpec(
            Vec3(0, 0, 50), Vec3(10, 0, 50), 5.0, 0.0, 10.0, min_alt_m=80.0, max_alt_m=40.0
        )


def test_segment_distance_and_containment() -> None:
    assert point_to_segment_distance(Vec3(5, 3, 4), Vec3(0, 0, 0), Vec3(10, 0, 0)) == pytest.approx(5.0)
    assert point_to_segment_distance(Vec3(3, 4, 0), Vec3(0, 0, 0), Vec3(0, 0, 0)) == pytest.approx(5.0)
    assert segment_to_segment_distance(
        Vec3(0, 0, 10), Vec3(20, 0, 10), Vec3(10, -5, 16), Vec3(10, 5, 16)
    ) == pytest.approx(6.0)

    c = CorridorSpec(Vec3(0, 0, 20), Vec3(100, 0, 20), 5.0, 10.0, 30.0, min_alt_m=17.0, max_alt_m=23.0)
    assert corridor_contains_point(c, Vec3(50, 2, 22), t=15.0) is True
    assert corridor_contains_point(c, Vec3(50, 2, 24), t=15.0) is False
    assert corridor_contains_point(c, Vec3(50, 2, 22), t=30.0) is False


def test_conflict_detection_and_reservation_lifecycle() -> None:
    mgr = GeoCorridorManager()
    c1 = CorridorSpec(Vec3(0, 0, 50), Vec3(100, 0, 50), radius_m=5.0, t_start=0.0, t_end=20.0)
    c_cross = CorridorSpec(Vec3(50, -20, 54), Vec3(50, 20, 54), radius_m=5.0, t_start=10.0, t_end=30.0)
    c_disjoint_t = CorridorSpec(Vec3(50, -20, 54), Vec3(50, 20, 54), radius_m=5.0, t_start=20.0, t_end=40.0)

    assert corridors_conflict(c1, c_cross) is True
    assert corridors_conflict(c1, c_disjoint_t) is False
    r1 = mgr.reserve("uav-1", c1)
    assert r1 is not None and mgr.reserve("uav-2", c_cross) is None
    conflicts = mgr.find_conflicts(c_cross, exclude_vehicle="uav-1")
    assert conflicts == []
    assert mgr.release(r1.reservation_id) is True
    assert mgr.release(r1.reservation_id) is False
    assert mgr.reserve("uav-2", c_cross) is not None


def test_altitude_and_time_shift_suggestions() -> None:
    mgr = GeoCorridorManager()
    c1 = CorridorSpec(Vec3(0, 0, 50), Vec3(100, 0, 50), radius_m=5.0, t_start=0.0, t_end=20.0)
    mgr.reserve("uav-1", c1)
    cand = CorridorSpec(
        Vec3(50, -10, 50), Vec3(50, 10, 50), 5.0, 5.0, 25.0, min_alt_m=45.0, max_alt_m=55.0
    )
    assert suggest_altitude_shift(mgr, cand, step_m=5.0, max_shift_m=5.0) is None
    alt_ok = suggest_altitude_shift(mgr, CorridorSpec(Vec3(50, -10, 50), Vec3(50, 10, 50), 5.0, 5.0, 25.0), step_m=15.0)
    assert alt_ok is not None and alt_ok.kind == "altitude" and alt_ok.altitude_shift_m == 15.0

    time_ok = suggest_time_shift(mgr, cand, step_s=5.0, max_shift_s=30.0)
    assert time_ok is not None and time_ok.kind == "time" and time_ok.time_shift_s == 15.0
    fallback = suggest_deconfliction(mgr, cand, prefer="altitude", alt_step_m=5.0, max_alt_shift_m=5.0)
    assert fallback is not None and fallback.kind == "time" and fallback.time_shift_s == 15.0
    with pytest.raises(ValueError):
        suggest_deconfliction(mgr, cand, prefer="lateral")


def test_corridor_conflict_respects_altitude_bands() -> None:
    mgr = GeoCorridorManager()
    low = CorridorSpec(
        Vec3(0, 0, 50), Vec3(100, 0, 50), radius_m=30.0, t_start=0.0, t_end=600.0,
        min_alt_m=40.0, max_alt_m=60.0,
    )
    high = CorridorSpec(
        Vec3(0, 0, 100), Vec3(100, 0, 100), radius_m=30.0, t_start=0.0, t_end=600.0,
        min_alt_m=90.0, max_alt_m=110.0,
    )
    high_unbanded = CorridorSpec(
        Vec3(0, 0, 100), Vec3(100, 0, 100), radius_m=30.0, t_start=0.0, t_end=600.0,
    )

    assert corridors_conflict(low, high, clearance_m=0.0) is False
    assert corridors_conflict(low, high, clearance_m=30.0) is True
    assert corridors_conflict(low, high_unbanded, clearance_m=0.0) is False
    assert corridors_conflict(low, high_unbanded, clearance_m=10.0) is True
    assert mgr.reserve("uav-1", low) is not None
    assert mgr.find_conflicts(high, clearance_m=0.0) == []
    assert mgr.reserve("uav-2", high) is not None


def test_non_finite_shift_bounds_raise() -> None:
    mgr = GeoCorridorManager()
    mgr.reserve(
        "uav-1",
        CorridorSpec(Vec3(0, 0, 50), Vec3(100, 0, 50), 5.0, 0.0, 20.0),
    )
    cand = CorridorSpec(Vec3(50, -10, 50), Vec3(50, 10, 50), 5.0, 5.0, 25.0)
    nan = float("nan")
    with pytest.raises(ValueError, match="finite and positive"):
        suggest_altitude_shift(mgr, cand, step_m=nan, max_shift_m=100)
    with pytest.raises(ValueError, match="finite and non-negative"):
        suggest_altitude_shift(mgr, cand, step_m=10, max_shift_m=nan)
    with pytest.raises(ValueError, match="finite and positive"):
        suggest_time_shift(mgr, cand, step_s=nan)
    with pytest.raises(ValueError, match="finite and positive"):
        suggest_time_shift(mgr, cand, step_s=float("inf"), max_shift_s=30)


def test_non_finite_clearance_rejects_crossing() -> None:
    a = CorridorSpec(Vec3(0, 0, 50), Vec3(100, 0, 50), 5.0, 0.0, 20.0)
    b = CorridorSpec(Vec3(50, -10, 50), Vec3(50, 10, 50), 5.0, 5.0, 25.0)
    nan = float("nan")
    assert corridors_conflict(a, b, 0.0) is True
    for bad in (nan, float("inf")):
        with pytest.raises(ValueError):
            corridors_conflict(a, b, bad)
    with pytest.raises(ValueError, match="clearance_m cannot be negative"):
        corridors_conflict(a, b, -1.0)
    with pytest.raises(ValueError, match="clearance_m cannot be negative"):
        corridors_conflict(a, b, float("-inf"))
    mgr = GeoCorridorManager()
    assert mgr.reserve("uav-1", a) is not None
    with pytest.raises(ValueError):
        mgr.find_conflicts(b, clearance_m=nan)
    with pytest.raises(ValueError):
        mgr.reserve("uav-2", b, clearance_m=nan)
    assert mgr.find_conflicts(b, clearance_m=0.0)
    banded = CorridorSpec(
        Vec3(50, -10, 50), Vec3(50, 10, 50), 5.0, 5.0, 25.0, min_alt_m=45.0, max_alt_m=55.0
    )
    assert suggest_altitude_shift(mgr, banded, step_m=5.0, max_shift_m=5.0) is None
    with pytest.raises(ValueError):
        suggest_time_shift(mgr, b, clearance_m=float("inf"))


def test_corridor_spec_rejects_non_finite_bounds() -> None:
    p0, p1 = Vec3(0, 0, 50), Vec3(100, 0, 50)
    for bad in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError):
            CorridorSpec(p0, p1, radius_m=bad, t_start=0.0, t_end=10.0)
        with pytest.raises(ValueError):
            CorridorSpec(p0, p1, radius_m=10.0, t_start=bad, t_end=10.0)
        with pytest.raises(ValueError):
            CorridorSpec(p0, p1, radius_m=10.0, t_start=0.0, t_end=bad)
        with pytest.raises(ValueError):
            CorridorSpec(p0, p1, radius_m=10.0, t_start=0.0, t_end=10.0, min_alt_m=bad)
        with pytest.raises(ValueError):
            CorridorSpec(p0, p1, radius_m=10.0, t_start=0.0, t_end=10.0, max_alt_m=bad)


def test_altitude_allowed_rejects_non_finite() -> None:
    c = CorridorSpec(
        Vec3(0, 0, 0),
        Vec3(10, 0, 0),
        radius_m=5.0,
        t_start=0.0,
        t_end=1.0,
        min_alt_m=0.0,
        max_alt_m=100.0,
    )
    assert _altitude_allowed(c, 10, 20) is True
    assert _altitude_allowed(c, -1, 20) is False
    assert _altitude_allowed(c, 10, 200) is False
    with pytest.raises(ValueError, match="altitudes must be finite"):
        _altitude_allowed(c, float("nan"), 20)


def _corridor_time_shift_geometry() -> tuple[CorridorSpec, CorridorSpec]:
    occupant = CorridorSpec(Vec3(0, 0, 0), Vec3(10, 0, 0), 5.0, 0.0, 10.0)
    candidate = CorridorSpec(Vec3(0, 0, 0), Vec3(10, 0, 0), 5.0, 0.0, 1.0)
    return occupant, candidate


def test_suggest_time_shift_rejects_step_past_maximum() -> None:
    occupant, candidate = _corridor_time_shift_geometry()

    mgr = GeoCorridorManager()
    mgr.reserve("a", occupant)
    with pytest.raises(ValueError, match="time shift must not pass the maximum"):
        suggest_time_shift(mgr, candidate, step_s=10.0, max_shift_s=9.9999999995)

    mgr = GeoCorridorManager()
    mgr.reserve("a", occupant)
    ok = suggest_time_shift(mgr, candidate, step_s=10.0, max_shift_s=10.0)
    assert ok is not None and ok.kind == "time" and ok.time_shift_s == 10.0

    mgr = GeoCorridorManager()
    mgr.reserve("a", occupant)
    assert suggest_time_shift(mgr, candidate, step_s=10.000000001000002, max_shift_s=10.0) is None

    mgr = GeoCorridorManager()
    mgr.reserve("a", occupant)
    ok = suggest_time_shift(mgr, candidate, step_s=5.0, max_shift_s=10.0)
    assert ok is not None and ok.kind == "time" and ok.time_shift_s == 10.0

    mgr = GeoCorridorManager()
    none_ok = suggest_time_shift(mgr, candidate, step_s=10.0, max_shift_s=9.9999999995)
    assert none_ok is not None and none_ok.kind == "none"


def _corridor_altitude_shift_geometry() -> tuple[CorridorSpec, CorridorSpec]:
    occupant = CorridorSpec(Vec3(0, 0, 0), Vec3(10, 0, 0), 5.0, 0.0, 10.0)
    candidate = CorridorSpec(Vec3(0, 0, 0), Vec3(10, 0, 0), 5.0, 0.0, 1.0)
    return occupant, candidate


def test_suggest_altitude_shift_rejects_step_past_maximum() -> None:
    occupant, candidate = _corridor_altitude_shift_geometry()

    mgr = GeoCorridorManager()
    mgr.reserve("a", occupant)
    with pytest.raises(ValueError, match="altitude shift must not pass the maximum"):
        suggest_altitude_shift(mgr, candidate, step_m=10.0000000005, max_shift_m=10.0000000001)

    mgr = GeoCorridorManager()
    mgr.reserve("a", occupant)
    ok = suggest_altitude_shift(mgr, candidate, step_m=10.0000000005, max_shift_m=10.0000000005)
    assert ok is not None and ok.kind == "altitude" and ok.altitude_shift_m == 10.0000000005

    mgr = GeoCorridorManager()
    mgr.reserve("a", occupant)
    assert (
        suggest_altitude_shift(mgr, candidate, step_m=10.000000001100002, max_shift_m=10.0000000001)
        is None
    )

    mgr = GeoCorridorManager()
    mgr.reserve("a", occupant)
    ok = suggest_altitude_shift(mgr, candidate, step_m=11.0, max_shift_m=20.0)
    assert ok is not None and ok.kind == "altitude" and ok.altitude_shift_m == 11.0

    mgr = GeoCorridorManager()
    none_ok = suggest_altitude_shift(
        mgr, candidate, step_m=10.0000000005, max_shift_m=10.0000000001
    )
    assert none_ok is not None and none_ok.kind == "none"


def test_point_to_segment_distance_rejects_near_zero_length() -> None:
    point, start = Vec3(1, 0, 0), Vec3(0, 0, 0)
    assert point_to_segment_distance(point, start, Vec3(0.0, 0, 0)) == 1.0
    with pytest.raises(ValueError, match="segment length squared must exceed 1e-12"):
        point_to_segment_distance(point, start, Vec3(1e-6, 0, 0))
    just_over = math.sqrt(1.000001e-12)
    assert point_to_segment_distance(point, start, Vec3(just_over, 0, 0)) == 0.9999989999995
    assert point_to_segment_distance(point, start, Vec3(1e-5, 0, 0)) == 0.99999


def test_segment_to_segment_distance_rejects_near_zero_first_segment() -> None:
    other0, other1 = Vec3(1, 0, 0), Vec3(2, 0, 0)
    origin = Vec3(0, 0, 0)
    assert segment_to_segment_distance(origin, Vec3(0.0, 0, 0), other0, other1) == 1.0
    with pytest.raises(ValueError, match="first segment length squared must exceed 1e-12"):
        segment_to_segment_distance(origin, Vec3(1e-6, 0, 0), other0, other1)
    just_over = math.sqrt(1.000001e-12)
    assert (
        segment_to_segment_distance(origin, Vec3(just_over, 0, 0), other0, other1)
        == 0.9999989999995
    )
    assert segment_to_segment_distance(origin, Vec3(1e-5, 0, 0), other0, other1) == 0.99999


def test_segment_to_segment_distance_rejects_near_zero_second_segment() -> None:
    a0, a1 = Vec3(1, 0, 0), Vec3(2, 0, 0)
    origin = Vec3(0, 0, 0)
    assert segment_to_segment_distance(a0, a1, origin, Vec3(0.0, 0, 0)) == 1.0
    with pytest.raises(ValueError, match="second segment length squared must exceed 1e-12"):
        segment_to_segment_distance(a0, a1, origin, Vec3(1e-6, 0, 0))
    just_over = math.sqrt(1.000001e-12)
    assert (
        segment_to_segment_distance(a0, a1, origin, Vec3(just_over, 0, 0))
        == 0.9999989999995
    )
    assert segment_to_segment_distance(a0, a1, origin, Vec3(1e-5, 0, 0)) == 0.99999


