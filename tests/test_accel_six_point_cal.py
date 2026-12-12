import math

import pytest

from swarm_net.accel_six_point_cal import (
    AccelCal,
    AccelSample,
    SixPointSamples,
    calibrate,
    correct,
    gravity_residual,
)

G = 9.80665


def sample(x: float, y: float, z: float) -> AccelSample:
    return AccelSample(x, y, z)


def nominal() -> SixPointSamples:
    return SixPointSamples(
        pos_x=sample(10.0, 0.1, -0.1),
        neg_x=sample(-9.6, 0.1, -0.1),
        pos_y=sample(0.0, 10.2, 0.0),
        neg_y=sample(0.0, -9.4, 0.0),
        pos_z=sample(0.0, 0.0, 9.9),
        neg_z=sample(0.0, 0.0, -9.7),
    )


def near(value: float, expected: float) -> None:
    assert abs(value - expected) < 1e-9


def test_rejects_bad_gravity_nan_and_zero_scale() -> None:
    with pytest.raises(ValueError):
        calibrate(nominal(), 0.0)
    with pytest.raises(ValueError):
        calibrate(nominal(), math.nan)
    bad = nominal()
    bad.pos_x.x = 1.0
    bad.neg_x.x = 1.0
    with pytest.raises(ValueError):
        calibrate(bad, G)


def test_nominal_bias_scale_correct_and_residual() -> None:
    cal = calibrate(nominal(), G)
    near(cal.bias_x, 0.2)
    near(cal.bias_y, 0.4)
    near(cal.bias_z, 0.1)
    near(cal.scale_x, 0.9993218887183698)
    near(cal.scale_y, 0.9993218887183698)
    near(cal.scale_z, 0.9993218887183698)
    corrected = correct(cal, sample(10.0, 0.1, -0.1))
    near(corrected.x, 9.80665)
    near(corrected.y, -0.3002035714285709)
    near(corrected.z, -0.2001357142857148)
    near(gravity_residual(corrected, G), 0.006634909291644675)


def test_correct_rejects_non_finite_sample() -> None:
    """A NaN sample component must not pass through bias and scale."""
    cal = AccelCal(0.0, 0.0, 0.0, 1.0, 1.0, 1.0)
    finite = correct(cal, AccelSample(9.81, 0.0, 0.0))
    assert finite == AccelSample(x=9.81, y=0.0, z=0.0)
    with pytest.raises(ValueError):
        correct(cal, AccelSample(float("nan"), 0.0, 0.0))


def test_correct_rejects_non_finite_scale() -> None:
    """A NaN scale must not divide the corrected axis into NaN."""
    finite = correct(
        AccelCal(0.0, 0.0, 0.0, 1.0, 1.0, 1.0),
        AccelSample(9.81, 0.0, 0.0),
    )
    assert finite == AccelSample(x=9.81, y=0.0, z=0.0)
    with pytest.raises(ValueError):
        correct(
            AccelCal(0.0, 0.0, 0.0, float("nan"), 1.0, 1.0),
            AccelSample(9.81, 0.0, 0.0),
        )


def test_gravity_residual_rejects_non_finite_gravity() -> None:
    """A NaN gravity reference must not turn the residual into NaN."""
    assert gravity_residual(AccelSample(0.0, 0.0, 9.81), 9.81) == 0.0
    with pytest.raises(ValueError):
        gravity_residual(AccelSample(0.0, 0.0, 9.81), float("nan"))


def test_gravity_residual_rejects_non_finite_sample() -> None:
    """A NaN sample component must not turn the residual into NaN."""
    assert gravity_residual(AccelSample(0.0, 0.0, 9.81), 9.81) == 0.0
    with pytest.raises(ValueError):
        gravity_residual(AccelSample(float("nan"), 0.0, 9.81), 9.81)


def test_correct_rejects_non_finite_bias() -> None:
    """A NaN bias must not subtract into a NaN corrected axis."""
    finite = correct(
        AccelCal(0.0, 0.0, 0.0, 1.0, 1.0, 1.0),
        AccelSample(9.81, 0.0, 0.0),
    )
    assert finite == AccelSample(x=9.81, y=0.0, z=0.0)
    with pytest.raises(ValueError):
        correct(
            AccelCal(float("nan"), 0.0, 0.0, 1.0, 1.0, 1.0),
            AccelSample(9.81, 0.0, 0.0),
        )
