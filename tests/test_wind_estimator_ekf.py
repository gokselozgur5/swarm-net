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


def test_equal_east_wind_stays_exact() -> None:
    sample_at_rest = WindSample(
        ground_vel=(0.1, 0.0, 0.0),
        airspeed=0.0,
        heading_rad=0.0,
        pitch_rad=0.0,
    )
    est = WindEstimatorEkf(WindConfig(alpha=0.3))
    est.wind = [0.1, 0.0, 0.0]
    for _ in range(10):
        res = est.update(sample_at_rest)
    assert res == (0.1, 0.0, 0.0)

    sample_half = WindSample(
        ground_vel=(0.5, 0.0, 0.0),
        airspeed=0.0,
        heading_rad=0.0,
        pitch_rad=0.0,
    )
    est = WindEstimatorEkf(WindConfig(alpha=0.3))
    est.wind = [0.5, 0.0, 0.0]
    for _ in range(10):
        res = est.update(sample_half)
    assert res == (0.5, 0.0, 0.0)

    sample_mismatch = WindSample(
        ground_vel=(0.2, 0.0, 0.0),
        airspeed=0.0,
        heading_rad=0.0,
        pitch_rad=0.0,
    )
    est = WindEstimatorEkf(WindConfig(alpha=0.3))
    est.wind = [0.1, 0.0, 0.0]
    res = est.update(sample_mismatch)
    assert res == (0.1774193548387097, 0.0, 0.0)


def test_equal_north_wind_stays_exact() -> None:
    sample_at_rest = WindSample(
        ground_vel=(0.0, 0.1, 0.0),
        airspeed=0.0,
        heading_rad=0.0,
        pitch_rad=0.0,
    )
    est = WindEstimatorEkf(WindConfig(alpha=0.3))
    est.wind = [0.0, 0.1, 0.0]
    for _ in range(10):
        res = est.update(sample_at_rest)
    assert res == (0.0, 0.1, 0.0)

    sample_half = WindSample(
        ground_vel=(0.0, 0.5, 0.0),
        airspeed=0.0,
        heading_rad=0.0,
        pitch_rad=0.0,
    )
    est = WindEstimatorEkf(WindConfig(alpha=0.3))
    est.wind = [0.0, 0.5, 0.0]
    for _ in range(10):
        res = est.update(sample_half)
    assert res == (0.0, 0.5, 0.0)

    sample_mismatch = WindSample(
        ground_vel=(0.0, 0.2, 0.0),
        airspeed=0.0,
        heading_rad=0.0,
        pitch_rad=0.0,
    )
    est = WindEstimatorEkf(WindConfig(alpha=0.3))
    est.wind = [0.0, 0.1, 0.0]
    res = est.update(sample_mismatch)
    assert res == (0.0, 0.1774193548387097, 0.0)


def test_equal_vertical_wind_stays_exact() -> None:
    sample_at_rest = WindSample(
        ground_vel=(0.0, 0.0, 0.1),
        airspeed=0.0,
        heading_rad=0.0,
        pitch_rad=0.0,
    )
    est = WindEstimatorEkf(WindConfig(alpha=0.3))
    est.wind = [0.0, 0.0, 0.1]
    for _ in range(10):
        res = est.update(sample_at_rest)
    assert res == (0.0, 0.0, 0.1)

    sample_half = WindSample(
        ground_vel=(0.0, 0.0, 0.5),
        airspeed=0.0,
        heading_rad=0.0,
        pitch_rad=0.0,
    )
    est = WindEstimatorEkf(WindConfig(alpha=0.3))
    est.wind = [0.0, 0.0, 0.5]
    for _ in range(10):
        res = est.update(sample_half)
    assert res == (0.0, 0.0, 0.5)

    sample_mismatch = WindSample(
        ground_vel=(0.0, 0.0, 0.2),
        airspeed=0.0,
        heading_rad=0.0,
        pitch_rad=0.0,
    )
    est = WindEstimatorEkf(WindConfig(alpha=0.3))
    est.wind = [0.0, 0.0, 0.1]
    res = est.update(sample_mismatch)
    assert res == (0.0, 0.0, 0.1774193548387097)
