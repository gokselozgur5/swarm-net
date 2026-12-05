"""Unit tests for ballistic parachute descent and 2-sigma footprint prediction."""

import math

import pytest

from swarm_net.models import Vec3
from swarm_net.parabolic_landing import (
    HazardCircleZone,
    ParachuteConfig,
    ReleaseState,
    SafeCircleZone,
    SafePolygonZone,
    WindLayer,
    compute_descent_profile,
    compute_terminal_sink_speed,
    evaluate_landing_safety,
    predict_parabolic_landing,
)


def test_validation_rejects_invalid_config_release_and_wind_layers() -> None:
    with pytest.raises(ValueError):
        ParachuteConfig(mass_kg=0.0)
    with pytest.raises(ValueError):
        ParachuteConfig(deployment_drag_factor=1.2)
    with pytest.raises(ValueError):
        ReleaseState(Vec3(0.0, 0.0, 10.0), Vec3(0.0, 0.0, 0.0), ground_elevation_m=10.0)
    with pytest.raises(ValueError):
        WindLayer(50.0, 40.0, 3.0, 0.0)


def test_descent_profile_covers_terminal_sink_and_low_altitude_ballistic_impact() -> None:
    cfg = ParachuteConfig(mass_kg=4.5, canopy_area_m2=2.5, drag_coefficient=1.35, opening_delay_s=1.0)
    expected_sink = math.sqrt((2.0 * 4.5 * cfg.gravity_mps2) / (1.225 * 2.5 * 1.35))
    assert compute_terminal_sink_speed(cfg) == pytest.approx(expected_sink)

    high = ReleaseState(Vec3(0.0, 0.0, 120.0), Vec3(10.0, 0.0, 0.0), ground_elevation_m=20.0)
    res = compute_descent_profile(high, cfg)
    assert not res.deployed_below_ground
    assert res.opening_duration_s == pytest.approx(1.0)
    assert res.opening_altitude_agl_m == pytest.approx(100.0 - 0.5 * cfg.gravity_mps2)
    assert res.total_descent_time_s == pytest.approx(1.0 + res.opening_altitude_agl_m / expected_sink)
    assert res.impact_vertical_speed_mps == pytest.approx(expected_sink)

    low = ReleaseState(Vec3(0.0, 0.0, 3.0), Vec3(5.0, 0.0, -2.0))
    impact = compute_descent_profile(low, cfg)
    assert impact.deployed_below_ground
    assert impact.canopy_descent_time_s == 0.0
    assert impact.impact_vertical_speed_mps > expected_sink


def test_wind_drift_and_ballistic_coasting_determine_landing_center() -> None:
    cfg = ParachuteConfig(opening_delay_s=1.0, deployment_drag_factor=0.5)
    release = ReleaseState(Vec3(10.0, -5.0, 100.0), Vec3(12.0, 4.0, 0.0), ground_elevation_m=0.0)
    pred = predict_parabolic_landing(release, default_wind=(3.0, -2.0), cfg=cfg)
    assert pred.ballistic_drift_m == pytest.approx((6.0, 2.0))
    t_canopy = pred.descent.canopy_descent_time_s
    assert pred.wind_drift_m == pytest.approx((3.0 * t_canopy, -2.0 * t_canopy))
    assert pred.landing_center.x == pytest.approx(10.0 + 6.0 + 3.0 * t_canopy)
    assert pred.landing_center.y == pytest.approx(-5.0 + 2.0 - 2.0 * t_canopy)
    assert pred.landing_center.z == pytest.approx(0.0)


def test_layered_wind_profile_integrates_altitude_bands_and_rejects_overlaps() -> None:
    cfg = ParachuteConfig(opening_delay_s=0.0)
    release = ReleaseState(Vec3(0.0, 0.0, 100.0), Vec3(0.0, 0.0, 0.0))
    layers = (
        WindLayer(0.0, 40.0, 2.0, 0.0),
        WindLayer(40.0, 100.0, 6.0, 3.0),
    )
    pred = predict_parabolic_landing(release, default_wind=(0.0, 0.0), wind_layers=layers, cfg=cfg)
    sink = pred.descent.terminal_sink_mps
    expected_dx = (40.0 / sink) * 2.0 + (60.0 / sink) * 6.0
    expected_dy = (60.0 / sink) * 3.0
    assert pred.wind_drift_m == pytest.approx((expected_dx, expected_dy))

    bad_layers = (WindLayer(0.0, 50.0, 1.0, 0.0), WindLayer(45.0, 90.0, 2.0, 0.0))
    with pytest.raises(ValueError):
        predict_parabolic_landing(release, wind_layers=bad_layers, cfg=cfg)
