"""Unit tests for 6-position static accelerometer calibrator."""
import math
import pytest

from swarm_net.accel_six_point_cal import (
    AccelSixPointConfig,
    SixPointReadings,
    apply_accel_cal,
    calibrate_six_point,
)


def _make_readings(bias, scale, g=9.80665):
    def enc(v):
        return (v[0] / scale[0] + bias[0], v[1] / scale[1] + bias[1], v[2] / scale[2] + bias[2])

    return SixPointReadings(
        pos_x=enc((g, 0.0, 0.0)),
        neg_x=enc((-g, 0.0, 0.0)),
        pos_y=enc((0.0, g, 0.0)),
        neg_y=enc((0.0, -g, 0.0)),
        pos_z=enc((0.0, 0.0, g)),
        neg_z=enc((0.0, 0.0, -g)),
    )


def test_nominal_calibration_and_apply():
    cfg = AccelSixPointConfig()
    r = _make_readings((0.12, -0.08, 0.25), (1.02, 0.98, 1.05), cfg.gravity_mps2)
    p = calibrate_six_point(r, cfg)
    assert abs(p.bias[0] - 0.12) < 1e-9
    assert abs(p.scale[1] - 0.98) < 1e-9
    assert p.max_residual_mps2 < 1e-9
    c = apply_accel_cal(p, r.pos_z)
    assert abs(c[2] - cfg.gravity_mps2) < 1e-9


def test_rejects_invalid_inputs():
    cfg = AccelSixPointConfig()
    r = _make_readings((0.0, 0.0, 0.0), (1.0, 1.0, 1.0), cfg.gravity_mps2)
    with pytest.raises(ValueError, match="non-finite"):
        calibrate_six_point(SixPointReadings(pos_x=(math.nan, 0.0, 0.0), neg_x=r.neg_x, pos_y=r.pos_y, neg_y=r.neg_y, pos_z=r.pos_z, neg_z=r.neg_z), cfg)
    with pytest.raises(ValueError, match="degenerate"):
        calibrate_six_point(SixPointReadings(pos_x=(1.0, 0.0, 0.0), neg_x=(0.0, 0.0, 0.0), pos_y=r.pos_y, neg_y=r.neg_y, pos_z=r.pos_z, neg_z=r.neg_z), cfg)
    with pytest.raises(ValueError, match="residual"):
        calibrate_six_point(SixPointReadings(pos_x=(r.pos_x[0], 2.5, 0.0), neg_x=r.neg_x, pos_y=r.pos_y, neg_y=r.neg_y, pos_z=r.pos_z, neg_z=r.neg_z), cfg)
