"""Unit tests for 3-axis magnetometer hard-iron calibrator."""

import math
import pytest

from swarm_net.mag_hard_iron_cal import apply_mag_calibration, calibrate_magnetometer


def test_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError, match="empty"):
        calibrate_magnetometer([])
    with pytest.raises(ValueError, match="non-finite"):
        calibrate_magnetometer([(math.nan, 0.0, 0.0)])
    with pytest.raises(ValueError, match="degenerate"):
        calibrate_magnetometer([(1.0, 1.0, 1.0), (2.0, 2.0, 1.0)])
    with pytest.raises(ValueError, match="min_span"):
        calibrate_magnetometer([(0.0, 0.0, 0.0), (1.0, 1.0, 1.0)], min_span=0.0)


def test_calibrates_offset_scale_and_sphericity() -> None:
    samples = [
        (-8.0, 4.0, -2.0),
        (12.0, 4.0, -2.0),
        (2.0, -1.0, -2.0),
        (2.0, 9.0, -2.0),
        (2.0, 4.0, -7.0),
        (2.0, 4.0, 3.0),
    ]
    res = calibrate_magnetometer(samples)
    assert res.offset == (2.0, 4.0, -2.0)
    assert math.isclose(res.sphericity, 0.5, rel_tol=1e-12)
    corrected = apply_mag_calibration((12.0, 9.0, 3.0), res)
    for v in corrected:
        assert math.isclose(v, 20.0 / 3.0, rel_tol=1e-12)


def test_equal_half_spans_report_unit_scale() -> None:
    res_01 = calibrate_magnetometer([(-0.1, -0.1, -0.1), (0.1, 0.1, 0.1)])
    assert res_01.scale == (1.0, 1.0, 1.0)

    res_37 = calibrate_magnetometer([(-3.7, -3.7, -3.7), (3.7, 3.7, 3.7)])
    assert res_37.scale == (1.0, 1.0, 1.0)

    res_10 = calibrate_magnetometer([(-1.0, -1.0, -1.0), (1.0, 1.0, 1.0)])
    assert res_10.scale == (1.0, 1.0, 1.0)

    res_mixed = calibrate_magnetometer([(-0.1, -0.2, -0.3), (0.1, 0.2, 0.3)])
    assert res_mixed.scale[0] > res_mixed.scale[1] > res_mixed.scale[2]
