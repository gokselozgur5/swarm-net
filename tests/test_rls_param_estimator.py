"""Unit tests for swarm_net.rls_param_estimator."""

import math
import pytest

from swarm_net.rls_param_estimator import RlsConfig, RlsParamEstimator


def test_rejects_invalid_config_and_non_finite_inputs() -> None:
    with pytest.raises(ValueError):
        RlsParamEstimator(RlsConfig(forgetting_factor=0.0))
    with pytest.raises(ValueError):
        RlsParamEstimator(RlsConfig(forgetting_factor=1.1))
    with pytest.raises(ValueError):
        RlsParamEstimator(RlsConfig(initial_p=-5.0))

    est = RlsParamEstimator()
    with pytest.raises(ValueError):
        est.update((math.nan, 1.0), 0.0)
    with pytest.raises(ValueError):
        est.update((1.0, 1.0), math.inf)


def test_identifies_two_parameter_linear_model() -> None:
    est = RlsParamEstimator(RlsConfig(forgetting_factor=0.99, initial_p=100.0))
    for i in range(1, 41):
        x1 = i * 0.1
        x2 = math.sin(i * 0.3)
        y = 2.5 * x1 - 1.2 * x2
        est.update((x1, x2), y)

    assert abs(est.theta[0] - 2.5) < 1e-3
    assert abs(est.theta[1] + 1.2) < 1e-3
    assert est.updates == 40
