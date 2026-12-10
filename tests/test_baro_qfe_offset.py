import math
import pytest

from swarm_net.baro_qfe_offset import BaroQfeCalibrator, BaroQfeConfig


def test_tare_and_zero_agl_at_takeoff() -> None:
    cal = BaroQfeCalibrator()
    with pytest.raises(RuntimeError):
        cal.agl_meters(101_325.0, 15.0)
    cal.tare(101_325.0, 15.0)
    assert abs(cal.agl_meters(101_325.0, 15.0)) < 1e-9


def test_hypsometric_climb_and_drift_compensation() -> None:
    cfg = BaroQfeConfig(temp_drift_pa_per_c=2.0, max_bias_shift_pa=50.0)
    cal = BaroQfeCalibrator(cfg)
    cal.tare(100_000.0, 20.0)
    climb = cal.agl_meters(98_800.0, 20.0)
    assert 95.0 < climb < 110.0
    assert cal.apply_bias_shift(80.0) == 50.0
    assert abs(cal.agl_meters(100_070.0, 30.0)) < 1e-6


def test_rejects_invalid_inputs() -> None:
    cal = BaroQfeCalibrator()
    with pytest.raises(ValueError):
        cal.tare(math.nan, 15.0)
    with pytest.raises(ValueError):
        cal.tare(0.0, 15.0)
    with pytest.raises(ValueError):
        cal.tare(101_325.0, -273.15)
    with pytest.raises(ValueError):
        cal.apply_bias_shift(math.inf)
