"""Unit tests for swarm_net.tilt_comp_compass."""

import math
import pytest

from swarm_net.tilt_comp_compass import TiltCompCompass, TiltCompConfig


def test_cardinal_headings_flat() -> None:
    c = TiltCompCompass()
    assert abs(c.estimate((1.0, 0.0, 0.0), 0.0, 0.0).heading_rad) < 1e-12
    assert abs(c.estimate((0.0, -1.0, 0.0), 0.0, 0.0).heading_rad - math.pi / 2) < 1e-12
    assert abs(c.estimate((-1.0, 0.0, 0.0), 0.0, 0.0).heading_rad - math.pi) < 1e-12


def test_tilt_compensation_preserves_north() -> None:
    c = TiltCompCompass()
    roll, pitch = 0.35, -0.25
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)
    ex, ey, ez = 1.0, 0.0, 0.5
    mx = ex * cp - ez * sp
    my = ex * sr * sp + ey * cr + ez * sr * cp
    mz = ex * cr * sp - ey * sr + ez * cr * cp
    out = c.estimate((mx, my, mz), roll, pitch)
    assert abs(out.heading_rad) < 1e-12 or abs(out.heading_rad - math.tau) < 1e-12
    assert abs(out.horiz_norm - 1.0) < 1e-12


def test_tiny_negative_declination_wraps_north_to_zero() -> None:
    c = TiltCompCompass(TiltCompConfig(declination_rad=-1e-16))
    heading = c.estimate((1.0, 0.0, 0.0), 0.0, 0.0).heading_rad
    assert heading == 0.0
    assert heading < math.tau


def test_non_finite_min_horiz_norm_raises_and_default_floor_holds() -> None:
    weak = TiltCompCompass(TiltCompConfig(min_horiz_norm=float("nan")))
    with pytest.raises(ValueError):
        weak.estimate((1e-9, 0.0, 0.0), 0.0, 0.0)

    strong = TiltCompCompass().estimate((1.0, 0.0, 0.0), 0.0, 0.0)
    assert strong.heading_rad == 0.0
    assert strong.horiz_norm == 1.0


def test_declination_and_error_guards() -> None:
    c = TiltCompCompass(TiltCompConfig(declination_rad=-0.2, min_horiz_norm=1e-3))
    out = c.estimate((1.0, 0.0, 0.0), 0.0, 0.0)
    assert abs(out.heading_rad - (math.tau - 0.2)) < 1e-12
    with pytest.raises(ValueError):
        c.estimate((float("nan"), 0.0, 0.0), 0.0, 0.0)
    with pytest.raises(ValueError):
        c.estimate((0.0, 0.0, 1.0), 0.0, 0.0)
