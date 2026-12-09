import math
import pytest

from swarm_net.waypoint_loiter_orbit import (
    LoiterOrbitConfig,
    OrbitDirection,
    compute_loiter_orbit,
)


def _cfg(direction: OrbitDirection = OrbitDirection.CCW) -> LoiterOrbitConfig:
    return LoiterOrbitConfig(0.0, 0.0, 100.0, 50.0, direction, 1.0, 0.5, 5.0)


def test_on_orbit_tangent_ccw_and_cw() -> None:
    ccw = compute_loiter_orbit(_cfg(OrbitDirection.CCW), 50.0, 0.0, 100.0)
    assert math.isclose(ccw.heading_rad, math.pi / 2.0, abs_tol=1e-9)
    assert math.isclose(ccw.cross_track_error, 0.0, abs_tol=1e-9)
    cw = compute_loiter_orbit(_cfg(OrbitDirection.CW), 50.0, 0.0, 100.0)
    assert math.isclose(cw.heading_rad, -math.pi / 2.0, abs_tol=1e-9)


def test_radial_convergence_and_altitude_clamp() -> None:
    cmd = compute_loiter_orbit(_cfg(OrbitDirection.CCW), 100.0, 0.0, 50.0)
    assert math.isclose(cmd.cross_track_error, 50.0, abs_tol=1e-9)
    assert cmd.heading_rad > math.pi / 2.0
    assert math.isclose(cmd.vertical_rate, 5.0, abs_tol=1e-9)


def test_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        compute_loiter_orbit(_cfg(), float("nan"), 0.0, 0.0)
    with pytest.raises(ValueError):
        compute_loiter_orbit(LoiterOrbitConfig(0.0, 0.0, 0.0, 0.0), 10.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        compute_loiter_orbit(LoiterOrbitConfig(0.0, 0.0, 0.0, 50.0, k_orbit=0.0), 10.0, 0.0, 0.0)
