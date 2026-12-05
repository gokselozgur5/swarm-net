"""Unit tests for tethered drone/UGV winch tension and catenary envelope."""

import math
import pytest

from swarm_net.models import Vec3
from swarm_net.tether_winch import (
    TetherState,
    WinchConfig,
    check_tether_envelope,
    compute_wind_drag_n,
    estimate_catenary_and_tension,
    recommended_winch_payout_m,
    validate_winch_config,
)


def test_validate_winch_config_rejects_invalid_bounds() -> None:
    validate_winch_config(WinchConfig())
    for bad in (
        WinchConfig(max_tether_length_m=0.0),
        WinchConfig(min_tension_n=200.0, max_tension_n=180.0),
        WinchConfig(linear_mass_kg_per_m=-0.1),
        WinchConfig(min_elevation_deg=95.0),
    ):
        with pytest.raises(ValueError):
            validate_winch_config(bad)


def test_compute_wind_drag_ignores_parallel_wind_and_scales_quadratically() -> None:
    anchor = Vec3(0.0, 0.0, 0.0)
    drone = Vec3(0.0, 0.0, 40.0)
    parallel = compute_wind_drag_n(40.0, anchor, drone, Vec3(0.0, 0.0, 15.0))
    cross_5 = compute_wind_drag_n(40.0, anchor, drone, Vec3(5.0, 0.0, 0.0))
    cross_10 = compute_wind_drag_n(40.0, anchor, drone, Vec3(10.0, 0.0, 0.0))
    assert math.isclose(parallel, 0.0, abs_tol=1e-9)
    assert math.isclose(cross_10 / cross_5, 4.0, rel_tol=1e-6)
    assert math.isclose(compute_wind_drag_n(0.0, anchor, drone, Vec3(10.0, 0.0, 0.0)), 0.0)
