"""Unit tests for swarm_net.linear_regression_2d."""

import math
import pytest

from swarm_net.linear_regression_2d import fit_linear_regression, predict_y


def test_exact_linear_fit_and_predict() -> None:
    res = fit_linear_regression([(0.0, 3.0), (1.0, 5.0), (2.0, 7.0), (3.0, 9.0)])
    assert res.slope == pytest.approx(2.0, abs=1e-12)
    assert res.intercept == pytest.approx(3.0, abs=1e-12)
    assert res.r_squared == pytest.approx(1.0, abs=1e-12)
    assert res.rmse < 1e-12
    assert res.sample_count == 4
    assert predict_y(res, 5.0) == pytest.approx(13.0, abs=1e-12)


def test_noisy_battery_drain_trend() -> None:
    res = fit_linear_regression([(0.0, 100.0), (10.0, 94.5), (20.0, 90.2), (30.0, 84.8)])
    assert -0.55 < res.slope < -0.45
    assert 0.99 < res.r_squared < 1.0
    assert 0.0 < res.rmse < 1.0


def test_constant_y_returns_unit_r_squared() -> None:
    res = fit_linear_regression([(1.0, 4.0), (2.0, 4.0), (3.0, 4.0)])
    assert res.slope == pytest.approx(0.0, abs=1e-12)
    assert res.intercept == pytest.approx(4.0, abs=1e-12)
    assert res.r_squared == pytest.approx(1.0, abs=1e-12)
    assert res.rmse < 1e-12


def test_guards_invalid_inputs() -> None:
    with pytest.raises(ValueError, match="at least two"):
        fit_linear_regression([(1.0, 2.0)])
    with pytest.raises(ValueError, match="finite"):
        fit_linear_regression([(0.0, math.nan), (1.0, 2.0)])
    with pytest.raises(ValueError, match="variance"):
        fit_linear_regression([(2.0, 1.0), (2.0, 3.0)])
    model = fit_linear_regression([(0.0, 0.0), (1.0, 1.0)])
    with pytest.raises(ValueError, match="finite"):
        predict_y(model, math.inf)


def test_tiny_y_spread_is_not_a_perfect_fit() -> None:
    res = fit_linear_regression([(0.0, 0.0), (1.0, 3e-8), (2.0, 0.0)])
    assert res.r_squared == pytest.approx(0.0, abs=1e-9)


def test_small_real_x_spread_is_fit() -> None:
    res = fit_linear_regression([(0.0, 0.0), (3e-8, 1.0)])
    assert res.slope == pytest.approx(1.0 / 3e-8, rel=1e-9)
