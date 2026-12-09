"""Unit tests for swarm_net.wind_estimator_ekf."""

import math

from swarm_net.wind_estimator_ekf import WindConfig, WindEstimatorEkf, WindSample


def test_converges_to_constant_2d_wind() -> None:
    est = WindEstimatorEkf()
    sample = WindSample(ground_vel=(15.0, 4.0, 0.0), airspeed=10.0, heading_rad=0.0)
    wind = (0.0, 0.0, 0.0)
    for _ in range(25):
        res = est.update(sample)
        assert res is not None
        wind = res
    assert abs(wind[0] - 5.0) < 0.05
    assert abs(wind[1] - 4.0) < 0.05
    assert abs(wind[2]) < 0.05
    assert est.sample_count == 25


def test_rejects_non_finite_and_negative_airspeed() -> None:
    est = WindEstimatorEkf()
    assert est.update(WindSample((math.nan, 0.0, 0.0), 10.0, 0.0)) is None
    assert est.update(WindSample((10.0, 0.0, 0.0), -1.0, 0.0)) is None


def test_clamps_wind_to_max_speed() -> None:
    est = WindEstimatorEkf(WindConfig(max_wind_speed=20.0, alpha=1.0))
    wind = est.update(WindSample((50.0, -50.0, 0.0), 0.0, 0.0))
    assert wind == (20.0, -20.0, 0.0)
