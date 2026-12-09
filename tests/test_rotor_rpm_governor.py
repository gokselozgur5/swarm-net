"""Unit tests for swarm_net.rotor_rpm_governor."""

import math
import pytest
from swarm_net.rotor_rpm_governor import GovernorConfig, RotorRpmGovernor


def _cfg() -> GovernorConfig:
    return GovernorConfig(
        kp=0.01, ki=0.005, min_throttle=0.1, max_throttle=1.0, max_slew_per_sec=0.5
    )


def test_rejects_invalid_config_and_inputs() -> None:
    with pytest.raises(ValueError):
        RotorRpmGovernor(GovernorConfig(-1.0, 0.0, 0.1, 1.0, 0.5), 0.5)
    gov = RotorRpmGovernor(_cfg(), 0.5)
    with pytest.raises(ValueError):
        gov.step(math.nan, 100.0, 0.5, 0.1)
    with pytest.raises(ValueError):
        gov.step(100.0, 90.0, 0.5, 0.0)


def test_slew_rate_and_anti_windup() -> None:
    gov = RotorRpmGovernor(_cfg(), 0.2)
    out = gov.step(2000.0, 1000.0, 0.2, 0.1)
    assert math.isclose(out, 0.25, abs_tol=1e-9)
    for _ in range(20):
        gov.step(2000.0, 1000.0, 0.9, 0.1)
    assert gov.integral <= 0.1
