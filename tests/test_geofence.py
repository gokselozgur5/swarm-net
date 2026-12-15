"""Unit tests for 3D no-fly zones and geofence clamp/reroute."""

import pytest

from swarm_net.geofence import (
    GeofenceBounds,
    GeofenceManager,
    NoFlyBox,
    NoFlyCylinder,
)
from swarm_net.models import Vec3


def test_cylinder_and_box_containment() -> None:
    """Verify cylinder and box no-fly zone containment with margins."""
    cyl = NoFlyCylinder(center_x=10.0, center_y=10.0, radius=5.0, min_z=0.0, max_z=50.0)
    assert cyl.contains(Vec3(10.0, 10.0, 20.0))
    assert not cyl.contains(Vec3(10.0, 10.0, 60.0))
    assert cyl.contains(Vec3(16.0, 10.0, 20.0), margin=2.0)

    box = NoFlyBox(min_corner=Vec3(0.0, 0.0, 0.0), max_corner=Vec3(10.0, 10.0, 10.0))
    assert box.contains(Vec3(5.0, 5.0, 5.0))
    assert not box.contains(Vec3(15.0, 5.0, 5.0))


def test_bounds_clamp_and_reroute() -> None:
    """Verify operational bounds clamping and obstacle detour generation."""
    bounds = GeofenceBounds(
        min_corner=Vec3(-100.0, -100.0, 0.0),
        max_corner=Vec3(100.0, 100.0, 80.0),
    )
    cyl = NoFlyCylinder(center_x=10.0, center_y=0.0, radius=2.5, min_z=0.0, max_z=50.0)
    mgr = GeofenceManager(bounds=bounds, zones=[cyl], safety_margin=2.0)

    clamped = mgr.clamp_position(Vec3(150.0, -120.0, 95.0))
    assert clamped == Vec3(100.0, -100.0, 80.0)

    route = mgr.reroute_waypoint(Vec3(0.0, 0.0, 10.0), Vec3(20.0, 0.0, 10.0))
    assert len(route) == 2
    assert mgr.is_safe(route[0])
    assert route[-1] == Vec3(20.0, 0.0, 10.0)


def test_reroute_avoids_cylinder_between_start_and_midpoint() -> None:
    """Segment safety must hold at points other than endpoints and the midpoint."""
    bounds = GeofenceBounds(
        min_corner=Vec3(-10.0, -100.0, 0.0),
        max_corner=Vec3(200.0, 100.0, 100.0),
    )
    cyl = NoFlyCylinder(center_x=25.0, center_y=0.0, radius=8.0, min_z=0.0, max_z=100.0)
    mgr = GeofenceManager(bounds=bounds, zones=[cyl], safety_margin=0.0)
    start = Vec3(0.0, 0.0, 10.0)
    goal = Vec3(100.0, 0.0, 10.0)
    assert mgr.is_safe(Vec3(50.0, 0.0, 10.0))
    assert not mgr.is_safe(Vec3(25.0, 0.0, 10.0))

    route = mgr.reroute_waypoint(start, goal)
    assert route[-1] == goal
    chain = [start, *route]
    for a, b in zip(chain, chain[1:]):
        for i in range(21):
            t = i / 20.0
            p = Vec3(
                a.x + t * (b.x - a.x),
                a.y + t * (b.y - a.y),
                a.z + t * (b.z - a.z),
            )
            assert mgr.is_safe(p)


def test_box_safety_margin_extends_the_restricted_region() -> None:
    box = NoFlyBox(Vec3(0, 0, 0), Vec3(10, 10, 10))
    bounds = GeofenceBounds(Vec3(-20, -20, -20), Vec3(20, 20, 20))
    manager = GeofenceManager(bounds=bounds, zones=[box], safety_margin=2.0)

    for point in (Vec3(-1, 5, 5), Vec3(5, 12, 5), Vec3(5, 5, -2)):
        assert not box.contains(point)
        assert box.contains(point, margin=2.0)
        assert not manager.is_safe(point)

    assert box.contains(Vec3(1, 5, 5), margin=2.0)
    assert not manager.is_safe(Vec3(1, 5, 5))
    assert manager.is_safe(Vec3(-3, 5, 5))


def test_null_cylinder_limits_use_the_defaults_for_omitted_limits() -> None:
    geometry = {"center_x": 0, "center_y": 0, "radius": 10}
    for limits in ({"min_z": None}, {"max_z": None}, {"min_z": None, "max_z": None}):
        manager = GeofenceManager(zones=[{**geometry, **limits}], safety_margin=0)
        assert not manager.is_safe(Vec3(0, 0, 0))
        assert not manager.is_safe(Vec3(0, 0, 100))
        assert manager.is_safe(Vec3(0, 0, -1))

    capped = GeofenceManager(zones=[{**geometry, "min_z": None, "max_z": 0}], safety_margin=0)
    assert not capped.is_safe(Vec3(0, 0, 0))
    assert capped.is_safe(Vec3(0, 0, 1))


def test_intersects_segment_expands_swapped_box_and_cylinder_by_margin() -> None:
    """Swapped bounds must expand by margin before clipping segments."""
    swapped_box = NoFlyBox(Vec3(10, 10, 10), Vec3(0, 0, 0))
    ordered_box = NoFlyBox(Vec3(0, 0, 0), Vec3(10, 10, 10))
    start, end = Vec3(-5, 1, 5), Vec3(15, 1, 5)
    assert swapped_box.intersects_segment(start, end, margin=2.0) is True
    assert swapped_box.intersects_segment(start, end, margin=2.0) == ordered_box.intersects_segment(
        start, end, margin=2.0
    )

    swapped_cyl = NoFlyCylinder(0, 0, 5, min_z=50, max_z=0)
    ordered_cyl = NoFlyCylinder(0, 0, 5, min_z=0, max_z=50)
    c_start, c_end = Vec3(-10, 0, 1), Vec3(10, 0, 1)
    assert swapped_cyl.intersects_segment(c_start, c_end, margin=2.0) is True
    assert swapped_cyl.intersects_segment(c_start, c_end, margin=2.0) == ordered_cyl.intersects_segment(
        c_start, c_end, margin=2.0
    )

    mgr = GeofenceManager(zones=[swapped_box], safety_margin=2.0)
    route = mgr.reroute_waypoint(start, end)
    assert len(route) > 1
    assert route[-1] == end


def test_cylinder_rejects_clipped_span_squared_at_or_below_floor() -> None:
    """Degenerate clipped horizontal spans at the ss floor must raise, not point-check."""
    cyl = NoFlyCylinder(0.0, 0.0, 1.0, 0.0, 10.0)
    assert (
        cyl.intersects_segment(Vec3(1.000001, 0.0, 0.0), Vec3(1.000001, 0.0, 10.0))
        is False
    )
    with pytest.raises(ValueError, match="clipped span squared must exceed 1e-12"):
        cyl.intersects_segment(Vec3(1.000001, 0.0, 0.0), Vec3(1.0, 0.0, 10.0))
    assert (
        cyl.intersects_segment(Vec3(1.00000099, 0.0, 0.0), Vec3(0.99999999, 0.0, 10.0))
        is True
    )
    assert (
        cyl.intersects_segment(Vec3(1.000001, 0.0, 0.0), Vec3(0.99999, 0.0, 10.0))
        is True
    )


def test_box_intersects_segment_rejects_tiny_axis_span_outside_slab() -> None:
    """Lock axis-span floor for degenerate segments outside the no-fly box."""
    box = NoFlyBox(Vec3(0, 0, 0), Vec3(10, 10, 10))
    assert box.intersects_segment(Vec3(-1, 5, 5), Vec3(-1, 5, 5)) is False
    assert box.intersects_segment(Vec3(5, 5, 5), Vec3(5, 5, 5)) is True
    x0 = -5e-13
    with pytest.raises(ValueError, match="axis span must exceed 1e-12"):
        box.intersects_segment(Vec3(x0, 5, 5), Vec3(x0 + 1e-12, 5, 5))
    assert (
        box.intersects_segment(Vec3(x0, 5, 5), Vec3(x0 + 1.000001e-12, 5, 5))
        is True
    )
    assert box.intersects_segment(Vec3(x0, 5, 5), Vec3(x0 + 1e-9, 5, 5)) is True


def test_is_safe_rejects_non_finite_positions_without_bounds() -> None:
    """is_safe must return False for NaN or infinite coordinates even when bounds are unset."""
    mgr = GeofenceManager()
    assert not mgr.is_safe(Vec3(float("nan"), 0.0, 0.0))
    assert not mgr.is_safe(Vec3(0.0, float("inf"), 0.0))
    assert not mgr.is_safe(Vec3(0.0, 0.0, float("-inf")))


