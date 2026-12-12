import math
import pytest

from swarm_net.hover_thrust_estimator import HoverThrustConfig, HoverThrustEstimator


def test_converges_to_true_hover_thrust() -> None:
    est = HoverThrustEstimator()
    for _ in range(80):
        est.update(0.62, 0.0)
    assert abs(est.hover_thrust - 0.62) < 0.01
    assert est.variance < 0.05


def test_clamps_within_configured_bounds() -> None:
    est = HoverThrustEstimator()
    for _ in range(50):
        est.update(0.99, -9.0)
    assert abs(est.hover_thrust - 0.9) < 1e-6

    for _ in range(50):
        est.update(0.05, 9.0)
    assert abs(est.hover_thrust - 0.1) < 1e-6


def test_rejects_invalid_inputs_and_configs() -> None:
    with pytest.raises(ValueError):
        HoverThrustEstimator(HoverThrustConfig(min_hover_thrust=0.8, max_hover_thrust=0.2))

    est = HoverThrustEstimator()
    with pytest.raises(ValueError):
        est.update(math.nan, 0.0)
    with pytest.raises(ValueError):
        est.update(0.5, math.inf)
    with pytest.raises(ValueError):
        est.update(0.0, 0.0)
    with pytest.raises(ValueError):
        est.update(1.1, 0.0)


def test_rejects_hover_variance_below_floor() -> None:
    allowed = (
        (1e-6, 2.59955275083712e-09),
        (3.8468154706095003e-07, 1.0000000105758744e-09),
    )
    for noise, variance in allowed:
        est = HoverThrustEstimator(
            HoverThrustConfig(measurement_noise=noise, process_noise=0.0)
        )
        hover = est.update(0.5, 0.0)
        assert hover == pytest.approx(0.5)
        assert est.variance == pytest.approx(variance)

    est = HoverThrustEstimator(
        HoverThrustConfig(measurement_noise=1e-12, process_noise=0.0)
    )
    with pytest.raises(ValueError, match="variance must be at least 1e-9"):
        est.update(0.5, 0.0)
