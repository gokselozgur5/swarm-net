"""Unit tests for celestial sun-compass True North heading estimator."""

from datetime import datetime, timezone
import math

import pytest

from swarm_net.sun_heading import (
    SunCompassConfig,
    SunHeadingTracker,
    SunObservation,
    compute_solar_position,
    estimate_sun_heading,
    fuse_sun_headings,
    validate_sun_compass_config,
    wrap_deg_180,
    wrap_deg_360,
)


def test_validation_and_angle_wrapping() -> None:
    validate_sun_compass_config(SunCompassConfig())
    assert wrap_deg_360(-30.0) == pytest.approx(330.0)
    assert wrap_deg_180(350.0) == pytest.approx(-10.0)
    with pytest.raises(ValueError):
        validate_sun_compass_config(SunCompassConfig(min_elevation_deg=30.0, max_elevation_deg=20.0))
    with pytest.raises(ValueError):
        validate_sun_compass_config(SunCompassConfig(max_elevation_error_deg=0.0))
    with pytest.raises(ValueError):
        compute_solar_position(95.0, 0.0, datetime(2026, 3, 20, 12, 0, tzinfo=timezone.utc))


def test_wrap_deg_180_stays_below_positive_180() -> None:
    below = math.nextafter(-180.0, -math.inf)
    assert wrap_deg_180(below) == -180.0
    assert wrap_deg_180(below) < 180.0
    assert wrap_deg_180(180.0) == -180.0
    assert wrap_deg_180(-180.0) == -180.0


def test_wrap_deg_180_rejects_non_finite_and_keeps_branch_cut() -> None:
    assert wrap_deg_180(180.0) == -180.0
    assert wrap_deg_180(181.0) == -179.0
    assert wrap_deg_180(-180.0) == -180.0
    with pytest.raises(ValueError, match="angle_deg must be finite"):
        wrap_deg_180(float("nan"))


def test_in_range_degree_wrap_stays_exact() -> None:
    assert wrap_deg_180(0.1) == 0.1
    assert wrap_deg_180(-0.1) == -0.1
    assert wrap_deg_180(180.0) == -180.0
    assert wrap_deg_180(-180.0) == -180.0
    assert wrap_deg_180(0.1 + 360.0) != 0.1


def test_wrap_deg_360_stays_inside_half_open_range() -> None:
    for angle in (-1e-15, -1e-16, -2.8e-14, 360.0, -360.0):
        assert wrap_deg_360(angle) == 0.0
    assert wrap_deg_360(-30.0) == pytest.approx(330.0)
    for angle in (float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError):
            wrap_deg_360(angle)


def test_solar_longitude_rejects_outside_closed_180() -> None:
    noon = datetime(2026, 3, 20, 12, 0, tzinfo=timezone.utc)
    compute_solar_position(0.0, 180.0, noon)
    compute_solar_position(0.0, -180.0, noon)
    for lon in (180.1, 360.0, float("nan"), float("inf"), float("-inf")):
        with pytest.raises(ValueError):
            compute_solar_position(0.0, lon, noon)


def test_solar_ephemeris_cardinal_noon_morning_and_afternoon() -> None:
    noon_eq = datetime(2026, 3, 20, 12, 7, tzinfo=timezone.utc)
    sun_north_hemi = compute_solar_position(45.0, 0.0, noon_eq)
    assert sun_north_hemi.azimuth_deg == pytest.approx(180.0, abs=1.0)
    assert sun_north_hemi.elevation_deg == pytest.approx(45.0, abs=1.0)
    sun_south_hemi = compute_solar_position(-45.0, 0.0, noon_eq)
    assert min(sun_south_hemi.azimuth_deg, 360.0 - sun_south_hemi.azimuth_deg) < 1.0
    morning = compute_solar_position(40.0, 0.0, datetime(2026, 6, 21, 7, 0, tzinfo=timezone.utc))
    afternoon = compute_solar_position(40.0, 0.0, datetime(2026, 6, 21, 17, 0, tzinfo=timezone.utc))
    assert 60.0 < morning.azimuth_deg < 110.0
    assert 250.0 < afternoon.azimuth_deg < 300.0
    assert morning.declination_deg > 23.0


def _tilted_body_obs(
    solar_az_deg: float, solar_el_deg: float, true_heading_deg: float, roll_deg: float, pitch_deg: float,
) -> SunObservation:
    rel_az, el = math.radians(solar_az_deg - true_heading_deg), math.radians(solar_el_deg)
    xl, yl, zl = math.cos(el) * math.cos(rel_az), math.cos(el) * math.sin(rel_az), -math.sin(el)
    phi, theta = math.radians(roll_deg), math.radians(pitch_deg)
    x1, z1 = xl * math.cos(theta) - zl * math.sin(theta), xl * math.sin(theta) + zl * math.cos(theta)
    yb = yl * math.cos(phi) + z1 * math.sin(phi)
    zb = -yl * math.sin(phi) + z1 * math.cos(phi)
    return SunObservation(
        body_azimuth_deg=wrap_deg_360(math.degrees(math.atan2(yb, x1))),
        body_elevation_deg=math.degrees(math.asin(max(-1.0, min(1.0, -zb)))),
        roll_deg=roll_deg,
        pitch_deg=pitch_deg,
    )


def test_heading_recovery_and_tilt_compensation() -> None:
    dt = datetime(2026, 5, 10, 9, 30, tzinfo=timezone.utc)
    solar = compute_solar_position(39.9, 32.8, dt)
    for true_hdg in (0.0, 73.5, 180.0, 312.2):
        est = estimate_sun_heading(39.9, 32.8, dt, _tilted_body_obs(solar.azimuth_deg, solar.elevation_deg, true_hdg, 14.0, -9.5))
        assert est.valid and est.reason == "ok" and est.confidence > 0.0
        assert abs(wrap_deg_180(est.heading_deg - true_hdg)) < 1e-6


def test_horizon_zenith_and_elevation_mismatch_rejection() -> None:
    night_dt = datetime(2026, 3, 20, 23, 0, tzinfo=timezone.utc)
    night_est = estimate_sun_heading(40.0, 0.0, night_dt, SunObservation(45.0, 10.0))
    assert not night_est.valid and night_est.reason == "sun_below_min_elevation" and night_est.confidence == 0.0
    zenith_dt = datetime(2026, 3, 20, 12, 7, tzinfo=timezone.utc)
    zenith_est = estimate_sun_heading(0.0, 0.0, zenith_dt, SunObservation(0.0, 89.0))
    assert not zenith_est.valid and zenith_est.reason == "sun_near_zenith"
    day_dt = datetime(2026, 5, 10, 9, 30, tzinfo=timezone.utc)
    solar = compute_solar_position(39.9, 32.8, day_dt)
    bad_el = estimate_sun_heading(39.9, 32.8, day_dt, SunObservation(0.0, solar.elevation_deg + 25.0))
    assert not bad_el.valid and bad_el.reason == "elevation_mismatch"


def test_circular_fusion_across_north_boundary() -> None:
    dt = datetime(2026, 5, 10, 9, 30, tzinfo=timezone.utc)
    solar = compute_solar_position(39.9, 32.8, dt)
    e1 = estimate_sun_heading(39.9, 32.8, dt, _tilted_body_obs(solar.azimuth_deg, solar.elevation_deg, 358.0, 0.0, 0.0))
    e2 = estimate_sun_heading(39.9, 32.8, dt, _tilted_body_obs(solar.azimuth_deg, solar.elevation_deg, 2.0, 0.0, 0.0))
    bad = estimate_sun_heading(39.9, 32.8, dt, SunObservation(0.0, solar.elevation_deg + 30.0))
    fused = fuse_sun_headings([e1, bad, e2])
    assert fused.used_count == 2
    assert min(fused.heading_deg, 360.0 - fused.heading_deg) < 1e-6
    assert fused.resultant_length > 0.999
    with pytest.raises(ValueError):
        fuse_sun_headings([bad])


def test_sun_heading_tracker_smoothing_hold_and_reset() -> None:
    dt = datetime(2026, 5, 10, 9, 30, tzinfo=timezone.utc)
    solar = compute_solar_position(39.9, 32.8, dt)
    tracker = SunHeadingTracker(alpha=0.5)
    assert tracker.heading_deg is None


def test_validate_sun_compass_config_rejects_non_finite_error_threshold() -> None:
    """Non-finite max_elevation_error_deg must be rejected."""
    for bad in (float("nan"), float("inf")):
        with pytest.raises(ValueError, match="max_elevation_error_deg"):
            validate_sun_compass_config(SunCompassConfig(max_elevation_error_deg=bad))
    first = tracker.update(39.9, 32.8, dt, _tilted_body_obs(solar.azimuth_deg, solar.elevation_deg, 355.0, 0.0, 0.0))
    assert first.valid and tracker.heading_deg == pytest.approx(355.0, abs=1e-6)
    bad = tracker.update(39.9, 32.8, dt, SunObservation(0.0, solar.elevation_deg + 25.0))
    assert not bad.valid and tracker.heading_deg == pytest.approx(355.0, abs=1e-6)
    second = tracker.update(39.9, 32.8, dt, _tilted_body_obs(solar.azimuth_deg, solar.elevation_deg, 5.0, 0.0, 0.0))
    assert second.valid and (second.heading_deg > 355.0 or second.heading_deg < 5.0)
    tracker.reset()
    assert tracker.heading_deg is None


def test_validate_sun_compass_config_rejects_non_finite_error_threshold() -> None:
    """Non-finite max_elevation_error_deg must be rejected."""
    for bad in (float("nan"), float("inf")):
        with pytest.raises(ValueError, match="max_elevation_error_deg"):
            validate_sun_compass_config(SunCompassConfig(max_elevation_error_deg=bad))
