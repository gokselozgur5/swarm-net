"""Unit tests for swarm_net.compass_soft_iron."""

import math
import pytest
from swarm_net.compass_soft_iron import MagCalibrationConfig, MagCalibrator


def _base_cfg() -> MagCalibrationConfig:
    return MagCalibrationConfig(
        hard_iron=(10.0, -5.0, 2.0),
        soft_iron=((1.0, 0.0, 0.0), (0.0, 2.0, 0.0), (0.0, 0.0, 0.5)),
        expected_norm_ut=50.0,
        max_norm_dev_ut=5.0,
    )


def test_calibrates_and_detects_anomaly() -> None:
    cal = MagCalibrator(_base_cfg())
    res = cal.calibrate((40.0, 15.0, 2.0))
    assert math.isclose(res.calibrated[0], 30.0, abs_tol=1e-9)
    assert math.isclose(res.calibrated[1], 40.0, abs_tol=1e-9)
    assert math.isclose(res.norm_ut, 50.0, abs_tol=1e-9)
    assert not res.anomaly

    anom = cal.calibrate((80.0, 15.0, 2.0))
    assert anom.anomaly


def test_rejects_invalid_config_and_non_finite_input() -> None:
    bad = MagCalibrationConfig(
        hard_iron=(0.0, 0.0, 0.0),
        soft_iron=((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0)),
        expected_norm_ut=0.0,
        max_norm_dev_ut=5.0,
    )
    with pytest.raises(ValueError):
        MagCalibrator(bad)

    cal = MagCalibrator(_base_cfg())
    with pytest.raises(ValueError):
        cal.calibrate((math.nan, 0.0, 0.0))
