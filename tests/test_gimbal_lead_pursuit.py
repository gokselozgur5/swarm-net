import math
import pytest

from swarm_net.gimbal_lead_pursuit import (
    GimbalLeadConfig,
    TargetState3d,
    compute_gimbal_lead_pursuit,
)


def test_stationary_target_points_with_zero_rate() -> None:
    target = TargetState3d(pos_m=(100.0, 0.0, 0.0), vel_mps=(0.0, 0.0, 0.0))
    cmd = compute_gimbal_lead_pursuit(target)
    assert math.isclose(cmd.azimuth_rad, 0.0, abs_tol=1e-9)
    assert math.isclose(cmd.elevation_rad, 0.0, abs_tol=1e-9)
    assert cmd.azimuth_rate_rad_s == 0.0
    assert cmd.elevation_rate_rad_s == 0.0
    assert math.isclose(cmd.slant_range_m, 100.0, abs_tol=1e-9)


def test_moving_target_applies_lead_and_rate() -> None:
    cfg = GimbalLeadConfig(lead_time_s=0.5, max_rate_rad_s=2.0, min_range_m=1e-3)
    target = TargetState3d(pos_m=(100.0, 0.0, 0.0), vel_mps=(0.0, 20.0, 10.0))
    cmd = compute_gimbal_lead_pursuit(target, cfg)
    assert math.isclose(cmd.azimuth_rad, math.atan2(10.0, 100.0), abs_tol=1e-9)
    assert cmd.azimuth_rate_rad_s > 0.0
    assert cmd.elevation_rate_rad_s > 0.0


def test_rejects_non_finite_and_zero_range() -> None:
    with pytest.raises(ValueError, match="non-finite"):
        compute_gimbal_lead_pursuit(TargetState3d((math.nan, 1.0, 0.0), (0.0, 0.0, 0.0)))
    with pytest.raises(ValueError, match="below minimum"):
        compute_gimbal_lead_pursuit(TargetState3d((0.0, 0.0, 0.0), (0.0, 0.0, 0.0)))
