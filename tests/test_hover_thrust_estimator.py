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
