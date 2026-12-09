import math
import pytest

from swarm_net.l1_lateral_guidance import (
    L1GuidanceConfig,
    compute_l1_distance,
    compute_l1_guidance,
)


def test_on_track_produces_zero_lateral_accel_and_bank():
    cfg = L1GuidanceConfig()
    cmd = compute_l1_guidance(cfg, (50.0, 0.0), (20.0, 0.0), (0.0, 0.0), (500.0, 0.0))
    assert abs(cmd.eta_rad) < 1e-9
    assert abs(cmd.lateral_accel_mps2) < 1e-9
    assert abs(cmd.bank_angle_rad) < 1e-9


def test_cross_track_offset_steers_toward_path_and_clamps_bank():
    cfg = L1GuidanceConfig(max_bank_rad=0.35)
    cmd = compute_l1_guidance(cfg, (50.0, -80.0), (25.0, 0.0), (0.0, 0.0), (500.0, 0.0))
    assert cmd.eta_rad > 0.0
    assert cmd.lateral_accel_mps2 > 0.0
    assert math.isclose(cmd.bank_angle_rad, 0.35, rel_tol=0.0, abs_tol=1e-9)


def test_rejects_invalid_config_and_non_positive_groundspeed():
    with pytest.raises(ValueError, match="period_sec"):
        compute_l1_distance(L1GuidanceConfig(period_sec=0.0), 15.0)
    with pytest.raises(ValueError, match="groundspeed_mps"):
        compute_l1_distance(L1GuidanceConfig(), 0.0)
    with pytest.raises(ValueError, match="finite"):
        compute_l1_guidance(L1GuidanceConfig(), (math.nan, 0.0), (15.0, 0.0), (0.0, 0.0), (10.0, 0.0))
