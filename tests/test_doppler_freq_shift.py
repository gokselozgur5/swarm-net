"""Unit tests for 3D RF Doppler frequency shift and pre-compensation."""

import math
import pytest
from swarm_net.doppler_freq_shift import SPEED_OF_LIGHT_MPS, compute_doppler_shift


def test_approaching_and_receding_shifts() -> None:
    f0 = 2.4e9
    app = compute_doppler_shift((0.0, 0.0, 0.0), (50.0, 0.0, 0.0), (1000.0, 0.0, 0.0), (-50.0, 0.0, 0.0), f0)
    assert math.isclose(app.radial_velocity_mps, 100.0, abs_tol=1e-9)
    assert app.doppler_shift_hz > 0.0
    assert math.isclose(app.received_freq_hz, f0 + app.doppler_shift_hz, rel_tol=1e-12)
    assert math.isclose(app.precomp_tx_freq_hz, f0 - app.doppler_shift_hz, rel_tol=1e-12)

    rec = compute_doppler_shift((0.0, 0.0, 0.0), (-30.0, 0.0, 0.0), (1000.0, 0.0, 0.0), (20.0, 0.0, 0.0), f0)
    assert math.isclose(rec.radial_velocity_mps, -50.0, abs_tol=1e-9)
    assert rec.doppler_shift_hz < 0.0
    assert math.isclose(rec.doppler_shift_hz, f0 * (-50.0 / SPEED_OF_LIGHT_MPS), rel_tol=1e-12)


def test_transverse_and_error_guards() -> None:
    f0 = 5.8e9
    tr = compute_doppler_shift((0.0, 0.0, 0.0), (0.0, 40.0, 0.0), (500.0, 0.0, 0.0), (0.0, -20.0, 0.0), f0)
    assert math.isclose(tr.doppler_shift_hz, 0.0, abs_tol=1e-12)

    with pytest.raises(ValueError):
        compute_doppler_shift((math.nan, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 0.0), f0)
    with pytest.raises(ValueError):
        compute_doppler_shift((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0)
    with pytest.raises(ValueError):
        compute_doppler_shift((1.0, 2.0, 3.0), (0.0, 0.0, 0.0), (1.0, 2.0, 3.0), (0.0, 0.0, 0.0), f0)
