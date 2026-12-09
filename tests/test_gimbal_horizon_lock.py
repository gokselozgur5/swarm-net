"""Unit tests for gimbal_horizon_lock."""

import math
import pytest

from swarm_net.gimbal_horizon_lock import GimbalLimits, compute_horizon_lock


def test_limits_validation() -> None:
    with pytest.raises(ValueError):
        GimbalLimits(math.nan, 30.0, -30.0, 30.0)
    with pytest.raises(ValueError):
        GimbalLimits(-30.0, 30.0, 10.0, 5.0)
    lim = GimbalLimits(-30.0, 30.0, -45.0, 45.0)
    assert lim.roll_max_deg == 30.0


def test_horizon_lock_nominal() -> None:
    lim = GimbalLimits(-35.0, 35.0, -45.0, 45.0)
    cmd = compute_horizon_lock(12.0, -8.0, 0.0, -10.0, lim)
    assert cmd.roll_deg == -12.0
    assert cmd.pitch_deg == -2.0
    assert not cmd.roll_saturated
    assert not cmd.pitch_saturated


def test_horizon_lock_saturation_and_nonfinite() -> None:
    lim = GimbalLimits(-30.0, 30.0, -25.0, 25.0)
    cmd = compute_horizon_lock(-40.0, 30.0, 0.0, 0.0, lim)
    assert cmd.roll_deg == 30.0
    assert cmd.pitch_deg == -25.0
    assert cmd.roll_saturated
    assert cmd.pitch_saturated
    with pytest.raises(ValueError):
        compute_horizon_lock(math.inf, 0.0, 0.0, 0.0, lim)
