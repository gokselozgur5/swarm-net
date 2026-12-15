"""Unit tests for swarm_net.pitot_static_calibrator."""

import math
import pytest

from swarm_net.pitot_static_calibrator import (
    PitotCalibratorConfig,
    PitotStaticCalibrator,
)


def test_rejects_invalid_config_parameters() -> None:
    with pytest.raises(ValueError):
        PitotStaticCalibrator(PitotCalibratorConfig(air_density_kg_m3=0.0))
    with pytest.raises(ValueError):
        PitotStaticCalibrator(PitotCalibratorConfig(installation_scale=-0.5))
    with pytest.raises(ValueError):
        PitotStaticCalibrator(PitotCalibratorConfig(zero_offset_pa=math.nan))


def test_calibrates_zero_offset_clamps_and_converts_ias_cas() -> None:
    cal = PitotStaticCalibrator(
        PitotCalibratorConfig(
            air_density_kg_m3=1.225,
            installation_scale=1.04,
            zero_offset_pa=0.0,
        )
    )
    bias = cal.calibrate_zero_offset([10.0, 14.0, 12.0])
    assert bias == pytest.approx(12.0)
    assert cal.corrected_dynamic_pressure_pa(5.0) == 0.0
    ias = cal.indicated_airspeed_mps(624.5)
    cas = cal.calibrated_airspeed_mps(624.5)
    assert ias == pytest.approx(math.sqrt(2.0 * 612.5 / 1.225))
    assert cas == pytest.approx(math.sqrt(2.0 * 612.5 * 1.04 / 1.225))


def test_rejects_non_finite_runtime_inputs() -> None:
    cal = PitotStaticCalibrator()
    with pytest.raises(ValueError):
        cal.calibrate_zero_offset([])
    with pytest.raises(ValueError):
        cal.corrected_dynamic_pressure_pa(math.inf)


def test_calibrate_zero_offset_reports_equal_sample_pressure() -> None:
    cal = PitotStaticCalibrator()
    assert cal.calibrate_zero_offset([0.1] * 10) == 0.1
    assert cal.calibrate_zero_offset([3.7] * 10) == 3.7
    assert cal.calibrate_zero_offset([0.1]) == 0.1
    assert cal.calibrate_zero_offset([0.1, 0.2]) == 0.15000000000000002
