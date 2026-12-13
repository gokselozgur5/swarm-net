"""Unit tests for ballistic parachute descent and 2-sigma footprint prediction."""

from dataclasses import replace
import math

import pytest

from swarm_net.models import Vec3
from swarm_net.parabolic_landing import (
    DescentPrediction,
    DispersionEllipse,
    HazardCircleZone,
    ParachuteConfig,
    ReleaseState,
    SafeCircleZone,
    SafePolygonZone,
    WindLayer,
    _point_to_ellipse_distance,
    _point_to_segment_distance,
    _polygon_enters_ellipse,
    compute_ballistic_drift,
    compute_descent_profile,
    compute_dispersion_ellipse,
    compute_terminal_sink_speed,
    compute_wind_drift,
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


def test_wind_layer_rejects_infinite_ceiling() -> None:
    with pytest.raises(ValueError):
        WindLayer(0.0, float("inf"), 0.0, 0.0)
    drift_x, _drift_y = compute_wind_drift(
        100.0,
        1.0,
        default_wind=(1.0, 0.0),
        wind_layers=(WindLayer(0.0, 10.0, 0.0, 0.0),),
    )
    assert drift_x == 90.0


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


def test_compute_ballistic_drift_rejects_non_finite_opening_duration() -> None:
    cfg = ParachuteConfig()
    rel = ReleaseState(Vec3(0.0, 0.0, 80.0), Vec3(10.0, 0.0, 0.0))
    descent = predict_parabolic_landing(rel).descent
    assert descent.opening_duration_s == pytest.approx(1.0)
    assert compute_ballistic_drift(rel, descent, cfg) == (5.0, 0.0)
    bad = replace(descent, opening_duration_s=float("nan"))
    with pytest.raises(ValueError):
        compute_ballistic_drift(rel, bad, cfg)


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


def test_dispersion_ellipse_scales_to_2_sigma_and_aligns_with_wind_axis() -> None:
    iso_cfg = ParachuteConfig(wind_sigma_mps=1.0, position_sigma_m=2.0, delay_sigma_s=0.0, sink_sigma_fraction=0.0)
    iso_pred = predict_parabolic_landing(ReleaseState(Vec3(0.0, 0.0, 80.0), Vec3(0.0, 0.0, 0.0)), cfg=iso_cfg)
    iso_ell = iso_pred.dispersion
    expected_sigma = math.hypot(2.0, iso_pred.descent.total_descent_time_s * 1.0)
    assert iso_ell.semi_major_m == pytest.approx(2.0 * expected_sigma)
    assert iso_ell.semi_minor_m == pytest.approx(2.0 * expected_sigma)
    assert iso_ell.area_m2 == pytest.approx(math.pi * iso_ell.semi_major_m * iso_ell.semi_minor_m)

    aniso_cfg = ParachuteConfig(wind_sigma_mps=0.5, position_sigma_m=1.0, delay_sigma_s=0.0, sink_sigma_fraction=0.2)
    diag_pred = predict_parabolic_landing(
        ReleaseState(Vec3(0.0, 0.0, 120.0), Vec3(0.0, 0.0, 0.0)),
        default_wind=(8.0, 8.0),
        cfg=aniso_cfg,
    )
    ell = diag_pred.dispersion
    assert ell.semi_major_m > ell.semi_minor_m
    assert ell.orientation_rad == pytest.approx(math.pi / 4.0)
    assert ell.contains_point(ell.center_x_m, ell.center_y_m)
    boundary = ell.sample_boundary(16)
    assert len(boundary) == 16
    assert all(ell.contains_point(px, py) for px, py in boundary)
    assert not ell.contains_point(ell.center_x_m + ell.semi_major_m * 1.05, ell.center_y_m + ell.semi_major_m * 1.05)


def test_compute_dispersion_ellipse_rejects_non_finite_center_x() -> None:
    release = ReleaseState(Vec3(0.0, 0.0, 80.0), Vec3(0.0, 0.0, 0.0))
    descent = predict_parabolic_landing(release).descent
    locked = compute_dispersion_ellipse((0.0, 0.0), release, descent, (0.0, 0.0))
    assert locked.center_x_m == 0.0
    assert locked.semi_major_m == pytest.approx(51.91450928237146)
    with pytest.raises(ValueError):
        compute_dispersion_ellipse((float("nan"), 0.0), release, descent, (0.0, 0.0))
    with pytest.raises(ValueError):
        compute_dispersion_ellipse((float("inf"), 0.0), release, descent, (0.0, 0.0))


def test_compute_dispersion_ellipse_rejects_non_finite_center_y() -> None:
    release = ReleaseState(Vec3(0.0, 0.0, 80.0), Vec3(0.0, 0.0, 0.0))
    descent = predict_parabolic_landing(release).descent
    locked = compute_dispersion_ellipse((0.0, 0.0), release, descent, (0.0, 0.0))
    assert locked.center_y_m == 0.0
    assert locked.semi_major_m == pytest.approx(51.91450928237146)
    with pytest.raises(ValueError):
        compute_dispersion_ellipse((0.0, float("nan")), release, descent, (0.0, 0.0))
    with pytest.raises(ValueError):
        compute_dispersion_ellipse((0.0, float("inf")), release, descent, (0.0, 0.0))


def test_compute_dispersion_ellipse_rejects_non_finite_wind_drift_x() -> None:
    release = ReleaseState(Vec3(0.0, 0.0, 80.0), Vec3(0.0, 0.0, 0.0))
    descent = predict_parabolic_landing(release).descent
    locked = compute_dispersion_ellipse((0.0, 0.0), release, descent, (0.0, 0.0))
    assert locked.center_x_m == 0.0
    assert locked.center_y_m == 0.0
    assert locked.semi_major_m == pytest.approx(51.91450928237146)
    with pytest.raises(ValueError):
        compute_dispersion_ellipse((0.0, 0.0), release, descent, (float("nan"), 0.0))


def test_compute_dispersion_ellipse_rejects_non_finite_wind_drift_y() -> None:
    release = ReleaseState(Vec3(0.0, 0.0, 80.0), Vec3(0.0, 0.0, 0.0))
    descent = predict_parabolic_landing(release).descent
    locked = compute_dispersion_ellipse((0.0, 0.0), release, descent, (0.0, 0.0))
    assert locked.center_x_m == 0.0
    assert locked.center_y_m == 0.0
    assert locked.semi_major_m == pytest.approx(51.91450928237146)
    with pytest.raises(ValueError):
        compute_dispersion_ellipse((0.0, 0.0), release, descent, (0.0, float("nan")))


def test_compute_dispersion_ellipse_rejects_discriminant_at_or_below_floor() -> None:
    cfg = ParachuteConfig(
        wind_sigma_mps=0.0,
        position_sigma_m=0.0,
        deployment_drag_factor=1.0,
        delay_sigma_s=1.0,
    )
    descent = DescentPrediction(0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, False)
    release_zero = ReleaseState(Vec3(0.0, 0.0, 10.0), Vec3(0.0, 0.0, 0.0))
    ellipse_zero = compute_dispersion_ellipse((0.0, 0.0), release_zero, descent, (0.0, 0.0), cfg)
    assert ellipse_zero.orientation_rad == 0.0
    assert ellipse_zero.semi_major_m == 0.0
    assert ellipse_zero.semi_minor_m == 0.0
    v_floor = math.sqrt(5e-13)
    release_floor = ReleaseState(Vec3(0.0, 0.0, 10.0), Vec3(v_floor, v_floor, 0.0))
    with pytest.raises(ValueError, match="dispersion discriminant must exceed 1e-12"):
        compute_dispersion_ellipse((0.0, 0.0), release_floor, descent, (0.0, 0.0), cfg)
    v_above = math.sqrt(5.000001e-13)
    release_above = ReleaseState(Vec3(0.0, 0.0, 10.0), Vec3(v_above, v_above, 0.0))
    ellipse_above = compute_dispersion_ellipse((0.0, 0.0), release_above, descent, (0.0, 0.0), cfg)
    assert ellipse_above.orientation_rad == 0.7853981633974483
    assert ellipse_above.semi_major_m == 2.00000019999999e-06
    assert ellipse_above.semi_minor_m == 0.0
    v_large = math.sqrt(5e-12)
    release_large = ReleaseState(Vec3(0.0, 0.0, 10.0), Vec3(v_large, v_large, 0.0))
    ellipse_large = compute_dispersion_ellipse((0.0, 0.0), release_large, descent, (0.0, 0.0), cfg)
    assert ellipse_large.orientation_rad == 0.7853981633974483
    assert ellipse_large.semi_major_m == 6.324555320336758e-06
    assert ellipse_large.semi_minor_m == 0.0


def test_compute_dispersion_ellipse_rejects_non_finite_total_descent_time() -> None:
    release = ReleaseState(Vec3(0.0, 0.0, 80.0), Vec3(0.0, 0.0, 0.0))
    descent = predict_parabolic_landing(release).descent
    locked = compute_dispersion_ellipse((0.0, 0.0), release, descent, (0.0, 0.0))
    assert locked.center_x_m == 0.0
    assert locked.center_y_m == 0.0
    assert locked.semi_major_m == pytest.approx(51.91450928237146)
    bad = replace(descent, total_descent_time_s=float("nan"))
    with pytest.raises(ValueError):
        compute_dispersion_ellipse((0.0, 0.0), release, bad, (0.0, 0.0))


def test_dispersion_ellipse_rejects_non_finite_orientation() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.contains_point(0.0, 0.0)
    assert locked.contains_point(10.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, 10.0, 5.0, float("nan")).contains_point(0.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, 10.0, 5.0, float("inf")).contains_point(0.0, 0.0)


def test_dispersion_ellipse_rejects_non_finite_semi_major() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.contains_point(0.0, 0.0)
    assert locked.contains_point(10.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, float("nan"), 5.0, 0.0).contains_point(10.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, float("nan"), 5.0, 0.0).contains_point(0.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, float("inf"), 5.0, 0.0).contains_point(0.0, 0.0)


def test_dispersion_ellipse_rejects_semi_major_below_axis_floor() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.contains_point(10.0, 0.0) is True
    assert locked.contains_point(10.5, 0.0) is False
    for semi_major in (1e-12, 0.0, -1.0):
        with pytest.raises(ValueError, match="semi_major_m must be at least 1e-9"):
            DispersionEllipse(0.0, 0.0, semi_major, 5.0, 0.0).contains_point(5e-10, 0.0)
    floor = DispersionEllipse(0.0, 0.0, 1e-9, 5.0, 0.0)
    assert floor.contains_point(5e-10, 0.0) is True


def test_dispersion_ellipse_rejects_semi_minor_below_axis_floor() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.contains_point(0.0, 5.0) is True
    assert locked.contains_point(0.0, 5.25) is False
    for semi_minor in (1e-12, 0.0, -1.0):
        with pytest.raises(ValueError, match="semi_minor_m must be at least 1e-9"):
            DispersionEllipse(0.0, 0.0, 10.0, semi_minor, 0.0).contains_point(0.0, 5e-10)
    floor = DispersionEllipse(0.0, 0.0, 10.0, 1e-9, 0.0)
    assert floor.contains_point(0.0, 5e-10) is True


def test_dispersion_ellipse_rejects_non_finite_semi_minor() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.contains_point(0.0, 0.0)
    assert locked.contains_point(0.0, 5.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, 10.0, float("nan"), 0.0).contains_point(0.0, 5.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, 10.0, float("nan"), 0.0).contains_point(0.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, 10.0, float("inf"), 0.0).contains_point(0.0, 0.0)


def test_dispersion_ellipse_rejects_non_finite_center_x() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.contains_point(0.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(float("nan"), 0.0, 10.0, 5.0, 0.0).contains_point(0.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(float("inf"), 0.0, 10.0, 5.0, 0.0).contains_point(0.0, 0.0)


def test_dispersion_ellipse_rejects_non_finite_center_y() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.contains_point(0.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, float("nan"), 10.0, 5.0, 0.0).contains_point(0.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, float("inf"), 10.0, 5.0, 0.0).contains_point(0.0, 0.0)


def test_dispersion_ellipse_rejects_non_finite_query_x() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.contains_point(0.0, 0.0)
    with pytest.raises(ValueError):
        locked.contains_point(float("nan"), 0.0)
    with pytest.raises(ValueError):
        locked.contains_point(float("inf"), 0.0)


def test_point_to_ellipse_distance_rejects_non_finite_px() -> None:
    ellipse = DispersionEllipse(0, 0, 10, 5, 0)
    assert _point_to_ellipse_distance(ellipse, 0, 0) == 0.0
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(ellipse, float("nan"), 0)
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(ellipse, float("inf"), 0)


def test_point_to_ellipse_distance_rejects_non_finite_py() -> None:
    ellipse = DispersionEllipse(0, 0, 10, 5, 0)
    assert _point_to_ellipse_distance(ellipse, 0, 0) == 0.0
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(ellipse, 0, float("nan"))
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(ellipse, 0, float("inf"))


def test_point_to_ellipse_distance_rejects_non_finite_orientation() -> None:
    assert _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, 5, 0), 0, 0) == 0.0
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, 5, float("nan")), 0, 0)
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, 5, float("inf")), 0, 0)


def test_point_to_ellipse_distance_rejects_non_finite_semi_major() -> None:
    assert _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, 5, 0), 20, 0) == pytest.approx(10)
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(DispersionEllipse(0, 0, float("nan"), 5, 0), 20, 0)
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(DispersionEllipse(0, 0, float("inf"), 5, 0), 20, 0)


def test_point_to_ellipse_distance_rejects_semi_major_below_axis_floor() -> None:
    assert _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, 5, 0), 20, 0) == pytest.approx(10)
    for semi_major in (1e-12, 0.0, -1.0):
        with pytest.raises(ValueError, match="semi_major_m must be at least 1e-9"):
            _point_to_ellipse_distance(DispersionEllipse(0, 0, semi_major, 5, 0), 5e-10, 0)
    assert _point_to_ellipse_distance(DispersionEllipse(0, 0, 1e-9, 5, 0), 5e-10, 0) == 0.0


def test_point_to_ellipse_distance_rejects_non_finite_semi_minor() -> None:
    assert _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, 5, 0), 0, 20) == pytest.approx(15.0)
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, float("nan"), 0), 0, 20)
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, float("inf"), 0), 0, 20)


def test_point_to_ellipse_distance_rejects_semi_minor_below_axis_floor() -> None:
    assert _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, 5, 0), 0, 20) == pytest.approx(15.0)
    for semi_minor in (1e-12, 0.0, -1.0):
        with pytest.raises(ValueError, match="semi_minor_m must be at least 1e-9"):
            _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, semi_minor, 0), 0, 5e-10)
    assert _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, 1e-9, 0), 0, 5e-10) == 0.0


def test_point_to_ellipse_distance_rejects_non_finite_center_x() -> None:
    assert _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, 5, 0), 0, 0) == 0.0
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(DispersionEllipse(float("nan"), 0, 10, 5, 0), 0, 0)
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(DispersionEllipse(float("inf"), 0, 10, 5, 0), 0, 0)


def test_point_to_ellipse_distance_rejects_non_finite_center_y() -> None:
    assert _point_to_ellipse_distance(DispersionEllipse(0, 0, 10, 5, 0), 0, 0) == 0.0
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(DispersionEllipse(0, float("nan"), 10, 5, 0), 0, 0)
    with pytest.raises(ValueError):
        _point_to_ellipse_distance(DispersionEllipse(0, float("inf"), 10, 5, 0), 0, 0)


def test_dispersion_ellipse_rejects_non_finite_query_y() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.contains_point(0.0, 0.0)
    with pytest.raises(ValueError):
        locked.contains_point(0.0, float("nan"))
    with pytest.raises(ValueError):
        locked.contains_point(0.0, float("inf"))


def test_dispersion_ellipse_sample_boundary_rejects_non_finite_orientation() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.sample_boundary(8)[0] == (10.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, 10.0, 5.0, float("nan")).sample_boundary(8)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, 10.0, 5.0, float("inf")).sample_boundary(8)


def test_dispersion_ellipse_sample_boundary_rejects_non_finite_semi_major() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.sample_boundary(8)[0] == (10.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, float("nan"), 5.0, 0.0).sample_boundary(8)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, float("inf"), 5.0, 0.0).sample_boundary(8)


def test_dispersion_ellipse_sample_boundary_rejects_non_finite_semi_minor() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.sample_boundary(8)[0] == (10.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, 10.0, float("nan"), 0.0).sample_boundary(8)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, 0.0, 10.0, float("inf"), 0.0).sample_boundary(8)


def test_dispersion_ellipse_sample_boundary_rejects_non_finite_center_x() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.sample_boundary(8)[0] == (10.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(float("nan"), 0.0, 10.0, 5.0, 0.0).sample_boundary(8)
    with pytest.raises(ValueError):
        DispersionEllipse(float("inf"), 0.0, 10.0, 5.0, 0.0).sample_boundary(8)


def test_dispersion_ellipse_sample_boundary_rejects_non_finite_center_y() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.sample_boundary(8)[0] == (10.0, 0.0)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, float("nan"), 10.0, 5.0, 0.0).sample_boundary(8)
    with pytest.raises(ValueError):
        DispersionEllipse(0.0, float("inf"), 10.0, 5.0, 0.0).sample_boundary(8)


def test_dispersion_ellipse_area_rejects_non_finite_semi_major() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.area_m2 == pytest.approx(math.pi * 10 * 5)
    with pytest.raises(ValueError):
        _ = DispersionEllipse(0.0, 0.0, float("nan"), 5.0, 0.0).area_m2
    with pytest.raises(ValueError):
        _ = DispersionEllipse(0.0, 0.0, float("inf"), 5.0, 0.0).area_m2


def test_dispersion_ellipse_area_rejects_non_finite_semi_minor() -> None:
    locked = DispersionEllipse(0.0, 0.0, 10.0, 5.0, 0.0)
    assert locked.area_m2 == pytest.approx(math.pi * 10 * 5)
    with pytest.raises(ValueError):
        _ = DispersionEllipse(0.0, 0.0, 10.0, float("nan"), 0.0).area_m2
    with pytest.raises(ValueError):
        _ = DispersionEllipse(0.0, 0.0, 10.0, float("inf"), 0.0).area_m2


def test_safe_zone_evaluation_checks_full_2_sigma_footprint_and_hazards() -> None:
    cfg = ParachuteConfig(wind_sigma_mps=0.5, position_sigma_m=1.0, delay_sigma_s=0.0, sink_sigma_fraction=0.0)
    pred = predict_parabolic_landing(ReleaseState(Vec3(0.0, 0.0, 50.0), Vec3(0.0, 0.0, 0.0)), cfg=cfg)
    cx, cy = pred.landing_center.x, pred.landing_center.y
    r_ell = pred.dispersion.semi_major_m

    wide_circle = SafeCircleZone("pad_a", cx, cy, r_ell + 10.0)
    ok = evaluate_landing_safety(pred, [wide_circle])
    assert ok.is_safe
    assert ok.matched_safe_zone_id == "pad_a"
    assert ok.min_boundary_clearance_m == pytest.approx(10.0)

    tight_poly = SafePolygonZone(
        "narrow_poly",
        ((cx - r_ell * 0.5, cy - 50.0), (cx + r_ell * 0.5, cy - 50.0), (cx + r_ell * 0.5, cy + 50.0), (cx - r_ell * 0.5, cy + 50.0)),
    )
    spill = evaluate_landing_safety(pred, [tight_poly])
    assert not spill.is_safe
    assert spill.center_inside_safe_zone
    assert not spill.ellipse_fully_contained
    assert spill.reason == "footprint_exceeds_safe_zone"

    hazard = HazardCircleZone("powerline", cx + r_ell * 0.3, cy, 1.0)
    haz = evaluate_landing_safety(pred, [wide_circle], [hazard])
    assert not haz.is_safe
    assert haz.hazard_overlap
    assert haz.reason == "hazard_overlap"

    empty = evaluate_landing_safety(pred, [])
    assert not empty.is_safe
    assert empty.reason == "no_safe_zones"


def test_non_convex_notch_between_boundary_samples_is_unsafe() -> None:
    pred = predict_parabolic_landing(
        ReleaseState(Vec3(0.0, 0.0, 120.0), Vec3(0.0, 0.0, 0.0)),
        default_wind=(5.0, 0.0),
    )
    cx, cy = pred.landing_center.x, pred.landing_center.y
    notched = SafePolygonZone(
        "notched_pad",
        (
            (cx - 200.0, cy - 200.0),
            (cx + 1.0, cy - 200.0),
            (cx + 1.0, cy + 15.0),
            (cx + 5.0, cy + 15.0),
            (cx + 5.0, cy - 200.0),
            (cx + 200.0, cy - 200.0),
            (cx + 200.0, cy + 200.0),
            (cx - 200.0, cy + 200.0),
        ),
    )
    res = evaluate_landing_safety(pred, [notched])
    assert not res.is_safe
    assert not res.ellipse_fully_contained
    assert res.min_boundary_clearance_m < 0.0


def test_small_hazard_between_boundary_samples_is_detected() -> None:
    pred = predict_parabolic_landing(ReleaseState(Vec3(0.0, 0.0, 150.0), Vec3(0.0, 0.0, 0.0)))
    cx, cy = pred.landing_center.x, pred.landing_center.y
    r = pred.dispersion.semi_major_m
    angle = math.pi / 64.0
    pole = HazardCircleZone("pole", cx + (r + 0.4) * math.cos(angle), cy + (r + 0.4) * math.sin(angle), 3.0)
    safe = SafeCircleZone("pad", cx, cy, r + 20.0)
    res = evaluate_landing_safety(pred, [safe], [pole])
    assert not res.is_safe
    assert res.hazard_overlap
    assert res.reason == "hazard_overlap"
    assert res.min_boundary_clearance_m == pytest.approx(-2.6, abs=0.05)


def test_east_slit_in_safe_polygon_between_samples_is_unsafe() -> None:
    pred = predict_parabolic_landing(ReleaseState(Vec3(0.0, 0.0, 150.0), Vec3(0.0, 0.0, 0.0)))
    cx, cy = pred.landing_center.x, pred.landing_center.y
    slit = SafePolygonZone(
        "slit_pad",
        (
            (cx - 200.0, cy - 200.0),
            (cx + 200.0, cy - 200.0),
            (cx + 200.0, cy + 3.0),
            (cx + 50.0, cy + 3.0),
            (cx + 50.0, cy + 6.0),
            (cx + 200.0, cy + 6.0),
            (cx + 200.0, cy + 200.0),
            (cx - 200.0, cy + 200.0),
        ),
    )
    res = evaluate_landing_safety(pred, [slit])
    assert not res.is_safe
    assert not res.ellipse_fully_contained
    assert res.min_boundary_clearance_m < 0.0


def test_safe_circle_signed_clearance_rejects_non_finite_x() -> None:
    zone = SafeCircleZone("a", 0, 0, 10)
    assert zone.signed_clearance(0, 0) == 10.0
    with pytest.raises(ValueError):
        zone.signed_clearance(float("nan"), 0)
    with pytest.raises(ValueError):
        zone.signed_clearance(float("inf"), 0)


def test_safe_circle_signed_clearance_rejects_non_finite_y() -> None:
    zone = SafeCircleZone("a", 0, 0, 10)
    assert zone.signed_clearance(0, 0) == 10.0
    with pytest.raises(ValueError):
        zone.signed_clearance(0, float("nan"))
    with pytest.raises(ValueError):
        zone.signed_clearance(0, float("inf"))


def test_hazard_circle_clearance_rejects_non_finite_x() -> None:
    zone = HazardCircleZone("h", 0, 0, 10)
    assert zone.clearance_from(20, 0) == 10.0
    with pytest.raises(ValueError):
        zone.clearance_from(float("nan"), 0)
    with pytest.raises(ValueError):
        zone.clearance_from(float("inf"), 0)


def test_hazard_circle_clearance_rejects_non_finite_y() -> None:
    zone = HazardCircleZone("h", 0, 0, 10)
    assert zone.clearance_from(20, 0) == 10.0
    with pytest.raises(ValueError):
        zone.clearance_from(20, float("nan"))
    with pytest.raises(ValueError):
        zone.clearance_from(20, float("inf"))


def test_safe_polygon_signed_clearance_rejects_non_finite_x() -> None:
    zone = SafePolygonZone(
        "p",
        ((0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)),
    )
    assert zone.signed_clearance(5.0, 5.0) == 5.0
    with pytest.raises(ValueError):
        zone.signed_clearance(float("nan"), 5.0)
    with pytest.raises(ValueError):
        zone.signed_clearance(float("inf"), 5.0)


def test_polygon_enters_ellipse_rejects_non_finite_orientation() -> None:
    box = ((9.0, -0.2), (11.0, -0.2), (11.0, 0.2), (9.0, 0.2))
    assert _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, 5, 0), box) is True
    with pytest.raises(ValueError):
        _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, 5, float("nan")), box)
    with pytest.raises(ValueError):
        _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, 5, float("inf")), box)


def test_polygon_enters_ellipse_rejects_non_finite_semi_major() -> None:
    box = ((9.0, -0.2), (11.0, -0.2), (11.0, 0.2), (9.0, 0.2))
    assert _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, 5, 0), box) is True
    with pytest.raises(ValueError):
        _polygon_enters_ellipse(DispersionEllipse(0, 0, float("nan"), 5, 0), box)
    with pytest.raises(ValueError):
        _polygon_enters_ellipse(DispersionEllipse(0, 0, float("inf"), 5, 0), box)


def test_polygon_enters_ellipse_rejects_semi_major_below_axis_floor() -> None:
    east = ((9.0, -0.2), (11.0, -0.2), (11.0, 0.2), (9.0, 0.2))
    assert _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, 5, 0), east) is True
    one_m = ((1.0, -0.1), (1.2, -0.1), (1.2, 0.1), (1.0, 0.1))
    assert _polygon_enters_ellipse(DispersionEllipse(0, 0, 1e-9, 5, 0), one_m) is False
    near = ((5e-10, -1e-12), (2e-9, -1e-12), (2e-9, 1e-12), (5e-10, 1e-12))
    for semi_major in (1e-12, 0.0, -1.0):
        with pytest.raises(ValueError, match="semi_major_m must be at least 1e-9"):
            _polygon_enters_ellipse(DispersionEllipse(0, 0, semi_major, 5, 0), near)
    assert _polygon_enters_ellipse(DispersionEllipse(0, 0, 1e-9, 5, 0), near) is True


def test_polygon_enters_ellipse_rejects_semi_minor_below_axis_floor() -> None:
    north = ((-0.2, 4.0), (0.2, 4.0), (0.2, 6.0), (-0.2, 6.0))
    assert _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, 5, 0), north) is True
    one_m = ((-0.1, 1.0), (0.1, 1.0), (0.1, 1.2), (-0.1, 1.2))
    assert _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, 1e-9, 0), one_m) is False
    near = ((-1e-12, 5e-10), (1e-12, 5e-10), (1e-12, 2e-9), (-1e-12, 2e-9))
    for semi_minor in (1e-12, 0.0, -1.0):
        with pytest.raises(ValueError, match="semi_minor_m must be at least 1e-9"):
            _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, semi_minor, 0), near)
    assert _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, 1e-9, 0), near) is True


def test_polygon_enters_ellipse_rejects_non_finite_semi_minor() -> None:
    box = ((9.0, -0.2), (11.0, -0.2), (11.0, 0.2), (9.0, 0.2))
    assert _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, 5, 0), box) is True
    with pytest.raises(ValueError):
        _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, float("nan"), 0), box)
    with pytest.raises(ValueError):
        _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, float("inf"), 0), box)


def test_polygon_enters_ellipse_rejects_non_finite_center_x() -> None:
    box = ((9.0, -0.2), (11.0, -0.2), (11.0, 0.2), (9.0, 0.2))
    assert _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, 5, 0), box) is True
    with pytest.raises(ValueError):
        _polygon_enters_ellipse(DispersionEllipse(float("nan"), 0, 10, 5, 0), box)
    with pytest.raises(ValueError):
        _polygon_enters_ellipse(DispersionEllipse(float("inf"), 0, 10, 5, 0), box)


def test_polygon_enters_ellipse_rejects_non_finite_center_y() -> None:
    box = ((9.0, -0.2), (11.0, -0.2), (11.0, 0.2), (9.0, 0.2))
    assert _polygon_enters_ellipse(DispersionEllipse(0, 0, 10, 5, 0), box) is True
    with pytest.raises(ValueError):
        _polygon_enters_ellipse(DispersionEllipse(0, float("nan"), 10, 5, 0), box)
    with pytest.raises(ValueError):
        _polygon_enters_ellipse(DispersionEllipse(0, float("inf"), 10, 5, 0), box)


def test_safe_polygon_signed_clearance_rejects_non_finite_y() -> None:
    zone = SafePolygonZone(
        "p",
        ((0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)),
    )
    assert zone.signed_clearance(5.0, 5.0) == 5.0
    with pytest.raises(ValueError):
        zone.signed_clearance(5.0, float("nan"))
    with pytest.raises(ValueError):
        zone.signed_clearance(5.0, float("inf"))


def test_point_to_segment_distance_rejects_non_finite_px() -> None:
    assert _point_to_segment_distance(0, 0, 0, 0, 10, 0) == 0.0
    with pytest.raises(ValueError):
        _point_to_segment_distance(float("nan"), 0, 0, 0, 10, 0)
    with pytest.raises(ValueError):
        _point_to_segment_distance(float("inf"), 0, 0, 0, 10, 0)


def test_point_to_segment_distance_rejects_non_finite_py() -> None:
    assert _point_to_segment_distance(0, 0, 0, 0, 10, 0) == 0.0
    with pytest.raises(ValueError):
        _point_to_segment_distance(0, float("nan"), 0, 0, 10, 0)
    with pytest.raises(ValueError):
        _point_to_segment_distance(0, float("inf"), 0, 0, 10, 0)


def test_point_to_segment_distance_rejects_non_finite_ax() -> None:
    assert _point_to_segment_distance(5, 0, 0, 0, 10, 0) == 0.0
    with pytest.raises(ValueError):
        _point_to_segment_distance(5, 0, float("nan"), 0, 10, 0)
    with pytest.raises(ValueError):
        _point_to_segment_distance(5, 0, float("inf"), 0, 10, 0)


def test_point_to_segment_distance_rejects_non_finite_ay() -> None:
    assert _point_to_segment_distance(5, 0, 0, 0, 10, 0) == 0.0
    with pytest.raises(ValueError):
        _point_to_segment_distance(5, 0, 0, float("nan"), 10, 0)
    with pytest.raises(ValueError):
        _point_to_segment_distance(5, 0, 0, float("inf"), 10, 0)


def test_point_to_segment_distance_rejects_non_finite_bx() -> None:
    assert _point_to_segment_distance(5, 0, 0, 0, 10, 0) == 0.0
    with pytest.raises(ValueError):
        _point_to_segment_distance(5, 0, 0, 0, float("nan"), 0)
    with pytest.raises(ValueError):
        _point_to_segment_distance(5, 0, 0, 0, float("inf"), 0)


def test_point_to_segment_distance_rejects_non_finite_by() -> None:
    assert _point_to_segment_distance(5, 0, 0, 0, 10, 0) == 0.0
    with pytest.raises(ValueError):
        _point_to_segment_distance(5, 0, 0, 0, 10, float("nan"))
    with pytest.raises(ValueError):
        _point_to_segment_distance(5, 0, 0, 0, 10, float("inf"))
