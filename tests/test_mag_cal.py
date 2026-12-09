"""Unit tests for 3-axis magnetometer hard-iron and soft-iron calibration."""

import numpy as np
import pytest

from swarm_net.mag_cal import calibrate_hard_iron, calibrate_magnetometer


def _fibonacci_sphere(n: int) -> np.ndarray:
    idx = np.arange(0, n, dtype=float) + 0.5
    phi = np.arccos(1.0 - 2.0 * idx / n)
    theta = np.pi * (1.0 + 5.0 ** 0.5) * idx
    return np.column_stack([
        np.cos(theta) * np.sin(phi),
        np.sin(theta) * np.sin(phi),
        np.cos(phi),
    ])


def test_hard_iron_and_soft_iron_recovery() -> None:
    sphere = _fibonacci_sphere(200)
    true_hard = np.array([15.0, -8.5, 4.2])
    true_soft = np.diag([1.8, 0.7, 1.2])
    raw = sphere @ true_soft.T + true_hard

    assert np.allclose(calibrate_hard_iron(raw), true_hard, atol=0.1)
    cal = calibrate_magnetometer(raw, target_field=1.0)
    corrected = cal.apply(raw)
    radii = np.linalg.norm(corrected, axis=1)
    assert np.allclose(radii, 1.0, atol=0.05)


def test_invalid_inputs_raise() -> None:
    with pytest.raises(ValueError):
        calibrate_hard_iron(np.zeros((1, 3)))
    with pytest.raises(ValueError):
        calibrate_magnetometer(np.zeros((5, 3)), target_field=-1.0)
    with pytest.raises(ValueError):
        calibrate_magnetometer(np.ones((6, 3)))


def test_non_finite_inputs_raise() -> None:
    sphere = _fibonacci_sphere(10)
    nan_samples = sphere.copy()
    nan_samples[0, 0] = np.nan
    with pytest.raises(ValueError):
        calibrate_hard_iron(nan_samples)
    with pytest.raises(ValueError):
        calibrate_magnetometer(nan_samples)

    inf_samples = sphere.copy()
    inf_samples[0, 1] = np.inf
    with pytest.raises(ValueError):
        calibrate_hard_iron(inf_samples)
    with pytest.raises(ValueError):
        calibrate_magnetometer(inf_samples)

    with pytest.raises(ValueError):
        calibrate_magnetometer(sphere, target_field=float("nan"))
    with pytest.raises(ValueError):
        calibrate_magnetometer(sphere, target_field=float("inf"))
