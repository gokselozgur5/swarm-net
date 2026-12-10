import math
import pytest

from swarm_net.piecewise_linear_lut import BoundaryMode, PiecewiseLinearLut


def test_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        PiecewiseLinearLut([(0.0, 1.0)])
    with pytest.raises(ValueError):
        PiecewiseLinearLut([(0.0, math.nan), (1.0, 2.0)])
    with pytest.raises(ValueError):
        PiecewiseLinearLut([(1.0, 0.0), (1.0, 2.0)])


def test_clamp_and_extrapolate_modes() -> None:
    pts = [(0.0, 0.0), (10.0, 20.0), (20.0, 60.0)]
    clamped = PiecewiseLinearLut(pts, BoundaryMode.CLAMP)
    assert clamped.lookup(-5.0) == 0.0
    assert clamped.lookup(25.0) == 60.0
    assert clamped.lookup(15.0) == pytest.approx(40.0)

    extrap = PiecewiseLinearLut(pts, BoundaryMode.EXTRAPOLATE)
    assert extrap.lookup(-5.0) == pytest.approx(-10.0)
    assert extrap.lookup(25.0) == pytest.approx(80.0)


def test_inverse_lookup_and_non_monotonic_y() -> None:
    ocv = PiecewiseLinearLut([(0.0, 3.2), (50.0, 3.8), (100.0, 4.2)], BoundaryMode.CLAMP)
    assert ocv.inverse_lookup(3.5) == pytest.approx(25.0)
    with pytest.raises(ValueError):
        ocv.lookup(math.inf)

    flat = PiecewiseLinearLut([(0.0, 1.0), (1.0, 1.0)], BoundaryMode.CLAMP)
    with pytest.raises(ValueError):
        flat.inverse_lookup(1.0)
