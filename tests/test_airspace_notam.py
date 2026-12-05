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
