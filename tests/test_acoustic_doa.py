"""Unit tests for TDOA direction-of-arrival acoustic localizer."""

import math
import pytest
from swarm_net.acoustic_doa import SPEED_OF_SOUND_MPS, MicNode, estimate_doa


def _simulate_mics(coords, az_deg: float, c: float = SPEED_OF_SOUND_MPS):
    rad = math.radians(az_deg)
    ux, uy = math.cos(rad), math.sin(rad)
    t0 = 1.0
    return [MicNode(x, y, t0 - (x * ux + y * uy) / c) for x, y in coords]


def test_cardinal_directions():
    coords = [(0.0, 0.0), (1.0, 0.0), (0.0, 1.0), (1.0, 1.0)]
    for az in (0.0, 90.0, 180.0, 270.0):
        res = estimate_doa(_simulate_mics(coords, az))
        assert math.isclose(res.azimuth_deg % 360.0, az % 360.0, abs_tol=1e-4)
        assert res.residual < 1e-6


def test_diagonal_direction():
    coords = [(0.0, 0.0), (2.0, 0.0), (0.0, 2.0), (-1.0, 1.0)]
    res = estimate_doa(_simulate_mics(coords, 135.0))
    assert math.isclose(res.azimuth_deg, 135.0, abs_tol=1e-4)
    assert math.isclose(res.ux, -math.sqrt(0.5), abs_tol=1e-5)
    assert math.isclose(res.uy, math.sqrt(0.5), abs_tol=1e-5)


def test_insufficient_mics_raises():
    with pytest.raises(ValueError, match="At least 3"):
        estimate_doa([MicNode(0, 0, 0.0), MicNode(1, 0, 0.0)])


def test_collinear_mics_raises():
    with pytest.raises(ValueError, match="collinear"):
        estimate_doa([MicNode(0, 0, 0.0), MicNode(1, 0, 0.0), MicNode(2, 0, 0.0)])


def test_invalid_inputs_raise():
    valid = _simulate_mics([(0.0, 0.0), (1.0, 0.0), (0.0, 1.0)], 45.0)
    with pytest.raises(ValueError):
        estimate_doa(valid, c=0.0)
    with pytest.raises(ValueError):
        estimate_doa(valid, c=float("nan"))
    with pytest.raises(ValueError):
        estimate_doa([MicNode(0, 0, float("nan")), MicNode(1, 0, 0.0), MicNode(0, 1, 0.0)])
    with pytest.raises(ValueError):
        estimate_doa([MicNode(0, 0, 1.0), MicNode(1, 0, 1.0), MicNode(0, 1, 1.0)])


def test_tiny_negative_azimuth_degrees_stay_below_360():
    c = 343.0
    ux, uy = 1.0, -1e-16
    mics = [MicNode(x, y, -(ux * x + uy * y) / c) for x, y in ((0.0, 0.0), (1.0, 0.0), (0.0, 1.0))]
    result = estimate_doa(mics, c)
    assert result.azimuth_rad < 0.0
    assert result.azimuth_deg == 0.0
    assert result.azimuth_deg < 360.0
