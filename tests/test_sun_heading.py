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
