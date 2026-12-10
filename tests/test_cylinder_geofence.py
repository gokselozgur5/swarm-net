import math
import pytest
from swarm_net.cylinder_geofence import CylinderGeofence, GeofenceStatus


def _fence() -> CylinderGeofence:
    return CylinderGeofence(center_x=10.0, center_y=-5.0, radius=50.0, min_alt=10.0, max_alt=100.0, brake_margin=5.0)


def test_rejects_invalid_configs() -> None:
    with pytest.raises(ValueError):
        CylinderGeofence(0.0, 0.0, 0.0, 10.0, 100.0)
    with pytest.raises(ValueError):
        CylinderGeofence(0.0, 0.0, 50.0, 100.0, 100.0)
    with pytest.raises(ValueError):
        CylinderGeofence(0.0, 0.0, 50.0, 10.0, 100.0, brake_margin=50.0)
    with pytest.raises(ValueError):
        CylinderGeofence(math.nan, 0.0, 50.0, 10.0, 100.0)


def test_classifies_inside_warning_and_breached() -> None:
    f = _fence()
    assert f.classify(10.0, -5.0, 50.0) == GeofenceStatus.INSIDE
    assert f.classify(57.0, -5.0, 50.0) == GeofenceStatus.WARNING
    assert f.classify(10.0, -5.0, 12.0) == GeofenceStatus.WARNING
    assert f.classify(65.0, -5.0, 50.0) == GeofenceStatus.BREACHED
    assert f.classify(10.0, -5.0, 105.0) == GeofenceStatus.BREACHED


def test_clamps_radial_and_altitude_breaches() -> None:
    f = _fence()
    assert f.clamp(15.0, -5.0, 50.0) == (15.0, -5.0, 50.0)
    cx, cy, calt = f.clamp(110.0, -5.0, 150.0)
    assert math.isclose(cx, 60.0)
    assert math.isclose(cy, -5.0)
    assert math.isclose(calt, 100.0)
