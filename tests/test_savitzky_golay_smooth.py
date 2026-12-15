"""Unit tests for 5-point and 7-point Savitzky-Golay smoother and derivative filter."""

import math
import pytest

from swarm_net.savitzky_golay_smooth import SavgolResult, savitzky_golay_smooth


def test_quadratic_preservation_and_derivative_5pt() -> None:
    dt = 0.5
    samples = [(i * dt) ** 2 + 2.0 * (i * dt) + 1.0 for i in range(10)]
    res = savitzky_golay_smooth(samples, window=5, dt=dt)
    assert isinstance(res, SavgolResult)
    for i in range(2, 8):
        t = i * dt
        assert res.smoothed[i] == pytest.approx(samples[i], abs=1e-10)
        assert res.derivative[i] == pytest.approx(2.0 * t + 2.0, abs=1e-10)


def test_quadratic_preservation_and_derivative_7pt() -> None:
    dt = 0.25
    samples = [3.0 * (i * dt) ** 2 - (i * dt) + 5.0 for i in range(12)]
    res = savitzky_golay_smooth(samples, window=7, dt=dt)
    for i in range(3, 9):
        t = i * dt
        assert res.smoothed[i] == pytest.approx(samples[i], abs=1e-10)
        assert res.derivative[i] == pytest.approx(6.0 * t - 1.0, abs=1e-10)


def test_error_guards_and_empty() -> None:
    with pytest.raises(ValueError, match="window"):
        savitzky_golay_smooth([1.0, 2.0], window=3, dt=0.1)
    with pytest.raises(ValueError, match="dt"):
        savitzky_golay_smooth([1.0, 2.0], window=5, dt=0.0)
    with pytest.raises(ValueError, match="finite"):
        savitzky_golay_smooth([1.0, math.nan], window=5, dt=0.1)
    empty = savitzky_golay_smooth([], window=5, dt=0.1)
    assert empty.smoothed == []
    assert empty.derivative == []


def test_flat_window_stays_exact() -> None:
    res_01 = savitzky_golay_smooth([0.1] * 5, window=5)
    assert all(s == 0.1 for s in res_01.smoothed)
    assert all(d == 0.0 for d in res_01.derivative)

    res_05 = savitzky_golay_smooth([0.5] * 5, window=5)
    assert res_05.smoothed[2] == 0.5
    assert res_05.derivative[2] == 0.0

    res_ramp = savitzky_golay_smooth([0, 1, 2, 3, 4], window=5)
    assert res_ramp.smoothed[2] == 1.9999999999999996
    assert res_ramp.derivative[2] == 1.0
