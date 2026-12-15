"""Unit tests for baro_qnh_calibrator."""

import math
from swarm_net.baro_qnh_calibrator import BaroQnhCalibrator, BaroQnhConfig


def test_qnh_calibration_and_roundtrip() -> None:
    cal = BaroQnhCalibrator()
    qnh = cal.calibrate_qnh(95_461.0, 500.0)
    assert qnh is not None
    assert abs(qnh - 101_325.0) < 15.0
    alt = cal.corrected_altitude(95_461.0)
    assert alt is not None
    assert abs(alt - 500.0) < 0.5


def test_gps_bias_ema_and_clamp() -> None:
    cal = BaroQnhCalibrator(BaroQnhConfig(std_sea_level_pa=101_325.0, bias_alpha=0.5, max_bias_m=10.0))
    b1 = cal.update_gps_bias(101_325.0, 4.0)
    assert b1 is not None
    assert abs(b1 - 2.0) < 1e-6
    b2 = cal.update_gps_bias(101_325.0, 50.0)
    assert b2 is not None
    assert abs(b2 - 10.0) < 1e-6


def test_equal_gps_bias_stays_exact() -> None:
    cal = BaroQnhCalibrator(BaroQnhConfig(bias_alpha=0.3))
    cal.gps_bias_m = 0.1
    for _ in range(10):
        assert cal.update_gps_bias(101_325.0, 0.1) == 0.1

    cal = BaroQnhCalibrator(BaroQnhConfig(bias_alpha=0.3))
    cal.gps_bias_m = 0.5
    for _ in range(10):
        assert cal.update_gps_bias(101_325.0, 0.5) == 0.5

    cal = BaroQnhCalibrator(BaroQnhConfig(bias_alpha=0.3))
    cal.gps_bias_m = 0.1
    assert cal.update_gps_bias(101_325.0, 0.2) == 0.13


def test_guards_reject_invalid_inputs() -> None:
    cal = BaroQnhCalibrator()
    assert cal.calibrate_qnh(0.0, 100.0) is None
    assert cal.calibrate_qnh(-100.0, 100.0) is None
    assert cal.calibrate_qnh(math.nan, 100.0) is None
    assert cal.calibrate_qnh(101_325.0, math.inf) is None
    assert cal.update_gps_bias(101_325.0, math.nan) is None
    assert cal.corrected_altitude(-1.0) is None
