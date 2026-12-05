"""Unit tests for feedforward wind gust rejection and tilt compensation."""

import math
import pytest

from swarm_net.models import Vec3
from swarm_net.wind_gust_rejector import (
    SensorMeasurement,
    WindGustRejector,
    WindRejectorConfig,
    accel_enu_to_body_tilt,
    compute_specific_force_residual,
    estimate_wind_from_velocity,
)


def test_validation_and_static_estimators() -> None:
    with pytest.raises(ValueError):
        WindRejectorConfig(mass_kg=0.0)
    with pytest.raises(ValueError):
        WindRejectorConfig(max_tilt_rad=math.pi / 2.0)
    with pytest.raises(ValueError):
        WindRejectorConfig(feedforward_gain=-0.1)
    with pytest.raises(ValueError):
        SensorMeasurement(Vec3(math.nan, 0.0, 0.0), Vec3(0.0, 0.0, 9.81))

    wind = estimate_wind_from_velocity(Vec3(12.0, -3.0, 0.5), Vec3(8.0, 1.0, 0.5))
    assert (wind.x, wind.y, wind.z) == pytest.approx((4.0, -4.0, 0.0), abs=1e-9)

    residual = compute_specific_force_residual(
        imu_specific_force_enu=Vec3(2.5, -1.0, 10.30665),
        commanded_accel_enu=Vec3(0.5, 0.0, 0.5),
        gravity_mps2=9.80665,
    )
    assert (residual.x, residual.y, residual.z) == pytest.approx((2.0, -1.0, 0.0), abs=1e-9)
