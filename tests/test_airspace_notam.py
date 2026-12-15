"""Unit tests for dynamic NOTAM and time-windowed TFR geofence."""

import pytest

from swarm_net.airspace_notam import (
    NotamAirspaceGuard,
    NotamWindow,
    NotamZone,
    RerouteAction,
    TfrBox,
    TfrCylinder,
    TfrSeverity,
)


def test_window_and_geometry_validation() -> None:
    win = NotamWindow(100.0, 200.0)
    assert win.is_active(100.0) is True
    assert win.is_active(199.9) is True
    assert win.is_active(200.0) is False
    assert win.overlaps(190.0, 250.0) is True
    assert win.overlaps(200.0, 250.0) is False
    with pytest.raises(ValueError):
        NotamWindow(100.0, 100.0)
    with pytest.raises(ValueError):
        NotamWindow(0.0, float("inf"))
    with pytest.raises(ValueError):
        TfrCylinder(0.0, 0.0, radius_m=0.0)
    with pytest.raises(ValueError):
        TfrBox((10.0, 0.0, 0.0), (5.0, 10.0, 10.0))


def test_active_window_filtering_and_prune() -> None:
    guard = NotamAirspaceGuard(safety_margin_m=2.0)
    z1 = NotamZone("N-01", TfrCylinder(0.0, 0.0, 20.0), NotamWindow(10.0, 30.0), TfrSeverity.PROHIBITED, "VIP")
    z2 = NotamZone("N-02", TfrBox((50.0, 50.0, 0.0), (80.0, 80.0, 40.0)), NotamWindow(25.0, 60.0))
    guard.add_notam(z2)
    guard.add_notam(z1)
    assert [z.notam_id for z in guard.active_notams(15.0)] == ["N-01"]
    assert [z.notam_id for z in guard.active_notams(25.0)] == ["N-01", "N-02"]
    assert guard.prune_expired(30.0) == 1
    assert [z.notam_id for z in guard.active_notams(30.0)] == ["N-02"]
    assert guard.remove_notam("N-02") is True
    assert guard.remove_notam("N-02") is False


def test_cylinder_and_box_point_violations() -> None:
    guard = NotamAirspaceGuard(safety_margin_m=3.0)
    cyl = NotamZone("CYL", TfrCylinder(10.0, 0.0, 10.0, 5.0, 30.0), NotamWindow(0.0, 50.0), reason="Tower")
    box = NotamZone("BOX", TfrBox((40.0, -10.0, 0.0), (60.0, 10.0, 25.0)), NotamWindow(20.0, 40.0))
    guard.add_notam(cyl)
    guard.add_notam(box)

    hits = guard.check_point((22.0, 0.0, 15.0), t_s=10.0)
    assert len(hits) == 1 and hits[0].notam_id == "CYL" and hits[0].expires_in_s == pytest.approx(40.0)
    assert guard.check_point((24.0, 0.0, 15.0), t_s=10.0) == []
    assert guard.check_point((50.0, 0.0, 10.0), t_s=10.0) == []
    assert [v.notam_id for v in guard.check_point((50.0, 0.0, 10.0), t_s=25.0)] == ["BOX"]


def test_segment_intersection_across_time_and_altitude() -> None:
    guard = NotamAirspaceGuard(safety_margin_m=2.0)
    guard.add_notam(NotamZone("N-CYL", TfrCylinder(50.0, 0.0, 10.0, 0.0, 30.0), NotamWindow(10.0, 50.0)))
    guard.add_notam(NotamZone("N-BOX", TfrBox((80.0, -5.0, 0.0), (95.0, 5.0, 20.0)), NotamWindow(40.0, 70.0)))

    assert [v.notam_id for v in guard.check_segment((0.0, 0.0, 15.0), (100.0, 0.0, 15.0), 15.0)] == ["N-CYL"]
    assert [v.notam_id for v in guard.check_segment((0.0, 0.0, 15.0), (100.0, 0.0, 15.0), 35.0, 45.0)] == ["N-BOX", "N-CYL"]
    assert guard.check_segment((0.0, 0.0, 35.0), (100.0, 0.0, 35.0), 15.0) == []
    assert guard.check_segment((50.0, 0.0, 15.0), (50.0, 0.0, 15.0), 15.0)[0].notam_id == "N-CYL"
    assert guard.check_segment((0.0, 0.0, 15.0), (100.0, 0.0, 15.0), 80.0) == []


def test_reroute_advisory_clear_lateral_and_climb() -> None:
    guard = NotamAirspaceGuard(safety_margin_m=2.0)
    clear_adv = guard.advise_reroute((0.0, 0.0, 15.0), (100.0, 0.0, 15.0), t_start=10.0)
    assert clear_adv.action == RerouteAction.CLEAR and clear_adv.waypoints == ((100.0, 0.0, 15.0),)

    guard.add_notam(NotamZone("WALL", TfrBox((40.0, -25.0, 0.0), (60.0, 25.0, 100.0)), NotamWindow(0.0, 50.0)))
    lat_adv = guard.advise_reroute((0.0, 0.0, 20.0), (100.0, 0.0, 20.0), t_start=10.0, detour_step_m=30.0)
    assert lat_adv.action == RerouteAction.DETOUR_LATERAL and lat_adv.blocked_by == ("WALL",)
    assert guard.check_segment((0.0, 0.0, 20.0), lat_adv.waypoints[0], 10.0) == []
    assert guard.check_segment(lat_adv.waypoints[0], lat_adv.waypoints[1], 10.0) == []

    wide_guard = NotamAirspaceGuard(safety_margin_m=2.0)
    wide_guard.add_notam(NotamZone("LOW-CAP", TfrBox((20.0, -500.0, 0.0), (80.0, 500.0, 25.0)), NotamWindow(0.0, 50.0)))
    climb_adv = wide_guard.advise_reroute((0.0, 0.0, 10.0), (100.0, 0.0, 10.0), t_start=5.0, detour_step_m=20.0)
    assert climb_adv.action == RerouteAction.CLIMB_ABOVE
    prev = (0.0, 0.0, 10.0)
    for wp in climb_adv.waypoints:
        assert wide_guard.check_segment(prev, wp, 5.0) == []
        prev = wp


def test_reroute_advisory_hold_for_expiry_and_abort() -> None:
    guard = NotamAirspaceGuard(safety_margin_m=2.0)
    guard.add_notam(NotamZone("DEST-LOCK", TfrCylinder(100.0, 0.0, 15.0), NotamWindow(0.0, 45.0)))
    hold_adv = guard.advise_reroute((0.0, 0.0, 15.0), (100.0, 0.0, 15.0), t_start=20.0, max_hold_s=30.0)
    assert hold_adv.action == RerouteAction.HOLD_FOR_EXPIRY
    assert hold_adv.earliest_clear_s == pytest.approx(45.0) and hold_adv.waypoints == ()

    abort_adv = guard.advise_reroute((0.0, 0.0, 15.0), (100.0, 0.0, 15.0), t_start=5.0, max_hold_s=20.0)
    assert abort_adv.action == RerouteAction.ABORT_BLOCKED and abort_adv.blocked_by == ("DEST-LOCK",)


@pytest.mark.parametrize("ceiling", [float("nan"), float("-inf"), 9.0])
def test_cylinder_rejects_invalid_ceiling(ceiling: float) -> None:
    with pytest.raises(ValueError):
        TfrCylinder(0.0, 0.0, 1.0, min_z_m=10.0, max_z_m=ceiling)


@pytest.mark.parametrize("ceiling", [10.0, float("inf")])
def test_cylinder_accepts_equal_or_unbounded_ceiling(ceiling: float) -> None:
    volume = TfrCylinder(0.0, 0.0, 1.0, min_z_m=10.0, max_z_m=ceiling)
    assert volume.max_z_m == ceiling


@pytest.mark.parametrize("margin", [float("nan"), float("inf"), float("-inf")])
def test_non_finite_margin_rejects_interior_query(margin: float) -> None:
    box = TfrBox((0.0, 0.0, 0.0), (100.0, 100.0, 100.0))
    cyl = TfrCylinder(center_x=0.0, center_y=0.0, radius_m=50.0, min_z_m=0.0, max_z_m=100.0)
    assert box.contains((50.0, 50.0, 50.0), 0.0) is True
    assert box.intersects_segment((50.0, 50.0, 50.0), (60.0, 50.0, 50.0), 0.0) is True
    assert cyl.contains((0.0, 0.0, 50.0), 0.0) is True
    assert cyl.intersects_segment((0.0, 0.0, 50.0), (10.0, 0.0, 50.0), 0.0) is True
    with pytest.raises(ValueError):
        box.contains((50.0, 50.0, 50.0), margin)
    with pytest.raises(ValueError):
        box.intersects_segment((50.0, 50.0, 50.0), (60.0, 50.0, 50.0), margin)
    with pytest.raises(ValueError):
        cyl.contains((0.0, 0.0, 50.0), margin)
    with pytest.raises(ValueError):
        cyl.intersects_segment((0.0, 0.0, 50.0), (10.0, 0.0, 50.0), margin)


def test_climb_offset_below_two_metres_is_rejected() -> None:
    wide_guard = NotamAirspaceGuard(safety_margin_m=2.0)
    wide_guard.add_notam(
        NotamZone("LOW-CAP", TfrBox((20.0, -500.0, 0.0), (80.0, 500.0, 25.0)), NotamWindow(0.0, 50.0))
    )
    allowed = {
        20.0: ((0.0, 0.0, 31.0), (100.0, 0.0, 31.0), (100.0, 0.0, 10.0)),
        10.0: ((0.0, 0.0, 29.0), (100.0, 0.0, 29.0), (100.0, 0.0, 10.0)),
    }
    for step, waypoints in allowed.items():
        adv = wide_guard.advise_reroute((0.0, 0.0, 10.0), (100.0, 0.0, 10.0), t_start=5.0, detour_step_m=step)
        assert adv.action == RerouteAction.CLIMB_ABOVE
        assert adv.waypoints == waypoints
    with pytest.raises(ValueError, match="climb offset must be at least 2"):
        wide_guard.advise_reroute((0.0, 0.0, 10.0), (100.0, 0.0, 10.0), t_start=5.0, detour_step_m=9.0)


def test_tfr_box_intersects_segment_rejects_tiny_axis_span_outside_slab() -> None:
    """Lock axis-span floor for degenerate segments outside the TFR box."""
    box = TfrBox((0, 0, 0), (10, 10, 10))
    assert box.intersects_segment((-1, 5, 5), (-1, 5, 5)) is False
    assert box.intersects_segment((5, 5, 5), (5, 5, 5)) is True
    x0 = -5e-13
    with pytest.raises(ValueError, match="axis span must exceed 1e-12"):
        box.intersects_segment((x0, 5, 5), (x0 + 1e-12, 5, 5))
    assert box.intersects_segment((x0, 5, 5), (x0 + 1.000001e-12, 5, 5)) is True
    assert box.intersects_segment((x0, 5, 5), (x0 + 1e-9, 5, 5)) is True


def test_horizontal_span_at_or_below_one_e_minus_nine() -> None:
    g = NotamAirspaceGuard(0.0)
    g.add_notam(NotamZone("z", TfrCylinder(1000, 1000, 1, 0, 10), NotamWindow(0, 10)))

    def first_lateral_wp(dx: float) -> tuple[float, float, float]:
        return g._detour_options((0.0, 0.0, 0.0), (dx, 0.0, 10.0), ("z",), 25.0)[0][1][0]

    assert first_lateral_wp(0.0) == (25.0, 0.0, 5.0)
    with pytest.raises(ValueError, match="horizontal span must exceed 1e-9"):
        g._detour_options((0.0, 0.0, 0.0), (1e-9, 0.0, 10.0), ("z",), 25.0)
    assert first_lateral_wp(1.000001e-9) == (5.000005e-10, 25.0, 5.0)
    assert first_lateral_wp(1e-8) == (5e-09, 25.0, 5.0)


def test_tfr_cylinder_intersects_segment_clipped_span_floor() -> None:
    """Lock clipped horizontal span floor for TfrCylinder segment tests."""
    cyl = TfrCylinder(0, 0, 1, 0, 10)
    assert cyl.intersects_segment((1.000001, 0, 0), (1.000001, 0, 10)) is False
    assert cyl.intersects_segment((2, 0, 5), (2, 0, 5)) is False
    with pytest.raises(ValueError, match="clipped span squared must exceed 1e-12"):
        cyl.intersects_segment((1.000001, 0, 0), (1.0, 0, 10))
    assert cyl.intersects_segment((1.00000099, 0, 0), (0.99999999, 0, 10)) is True
    assert cyl.intersects_segment((1.000001, 0, 0), (0.99999, 0, 10)) is True


def test_path_length_reports_equal_hops() -> None:
    p0 = (0.0, 0.0, 0.0)
    hop_near = (0.1, 0.0, 0.0)
    hop_far = (0.0, 0.0, 0.0)
    ten_hops = tuple(hop_near if i % 2 == 0 else hop_far for i in range(10))
    assert NotamAirspaceGuard._path_length(p0, ten_hops) == 1.0
    hop_near_37 = (3.7, 0.0, 0.0)
    ten_hops_37 = tuple(hop_near_37 if i % 2 == 0 else hop_far for i in range(10))
    assert NotamAirspaceGuard._path_length(p0, ten_hops_37) == 37.0
    assert NotamAirspaceGuard._path_length(p0, (hop_near,)) == 0.1
    assert NotamAirspaceGuard._path_length(p0, (hop_near, (0.1 + 0.2, 0.0, 0.0))) == 0.30000000000000004
    assert NotamAirspaceGuard._path_length(p0, ()) == 0.0
