"""Unit tests for DoubleExpSmooth."""

import math
import pytest

from swarm_net.double_exp_smooth import DoubleExpSmooth


def test_rejects_invalid_params_and_samples() -> None:
    for bad in (0.0, -0.1, 1.1, math.nan, math.inf):
        with pytest.raises(ValueError):
            DoubleExpSmooth(bad, 0.5)
        with pytest.raises(ValueError):
            DoubleExpSmooth(0.5, bad)
    f = DoubleExpSmooth(0.5, 0.5)
    assert f.forecast(1) is None
    for bad in (math.nan, math.inf, -math.inf):
        with pytest.raises(ValueError):
            f.update(bad)


def test_tracks_linear_trend_and_forecasts() -> None:
    f = DoubleExpSmooth(0.5, 0.4)
    assert f.update(10.0) == (10.0, 0.0)
    assert f.initialized is True
    assert f.update(12.0) == (12.0, 2.0)
    lvl, trd = f.update(14.0)
    assert math.isclose(lvl, 14.0, abs_tol=1e-12)
    assert math.isclose(trd, 2.0, abs_tol=1e-12)
    fc = f.forecast(3)
    assert fc is not None and math.isclose(fc, 20.0, abs_tol=1e-12)


def test_equal_samples_keep_level() -> None:
    f = DoubleExpSmooth(0.3, 0.1)
    for _ in range(10):
        level, trend = f.update(0.1)
    assert level == 0.1
    assert trend == 0.0
    f = DoubleExpSmooth(0.3, 0.1)
    for _ in range(10):
        level, trend = f.update(0.5)
    assert level == 0.5
    assert trend == 0.0
    f = DoubleExpSmooth(0.3, 0.1)
    level, _ = f.update(0.1)
    assert level == 0.1
    f = DoubleExpSmooth(0.3, 0.1)
    f.update(0.1)
    f.update(0.1)
    level, trend = f.update(0.2)
    assert level == 0.13
    assert trend == 0.003


def test_forecast_rejects_non_finite_steps_after_two_updates() -> None:
    f = DoubleExpSmooth(0.5, 0.5)
    f.update(0.0)
    f.update(2.0)
    assert f.forecast(1) == 4.0
    with pytest.raises(ValueError):
        f.forecast(float("nan"))
