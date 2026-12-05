"""Unit tests for dynamic NOTAM and time-windowed TFR geofence."""

import math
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
