"""Unit tests for min_snap_segment."""

import math
import pytest

from swarm_net.min_snap_segment import Boundary1D, Quintic1D, Quintic3D


def test_1d_boundary_conditions() -> None:
    b = Boundary1D(p0=1.0, v0=0.5, a0=-0.2, p1=5.0, v1=-0.3, a1=0.4)
    seg = Quintic1D.solve(b, 2.0)
    s0, s1 = seg.eval(0.0), seg.eval(2.0)
    assert math.isclose(s0.pos, 1.0, abs_tol=1e-10)
    assert math.isclose(s0.vel, 0.5, abs_tol=1e-10)
    assert math.isclose(s0.acc, -0.2, abs_tol=1e-10)
    assert math.isclose(s1.pos, 5.0, abs_tol=1e-10)
    assert math.isclose(s1.vel, -0.3, abs_tol=1e-10)
    assert math.isclose(s1.acc, 0.4, abs_tol=1e-10)


def test_1d_clamping_and_errors() -> None:
    b = Boundary1D(p0=0.0, v0=0.0, a0=0.0, p1=3.0, v1=0.0, a1=0.0)
    seg = Quintic1D.solve(b, 1.5)
    assert seg.eval(-1.0).pos == seg.eval(0.0).pos
    assert seg.eval(5.0).pos == seg.eval(1.5).pos
    with pytest.raises(ValueError):
        Quintic1D.solve(b, 0.0)
    with pytest.raises(ValueError):
        Quintic1D.solve(b, float("nan"))
    with pytest.raises(ValueError):
        Quintic1D.solve(Boundary1D(p0=float("inf"), v0=0.0, a0=0.0, p1=1.0, v1=0.0, a1=0.0), 1.0)


def test_3d_midpoint() -> None:
    bx = Boundary1D(0.0, 0.0, 0.0, 4.0, 0.0, 0.0)
    by = Boundary1D(1.0, 0.0, 0.0, 5.0, 0.0, 0.0)
    bz = Boundary1D(2.0, 0.0, 0.0, 6.0, 0.0, 0.0)
    seg = Quintic3D.solve(bx, by, bz, 2.0)
    mid = seg.eval(1.0)
    assert math.isclose(mid.pos[0], 2.0, abs_tol=1e-10)
    assert math.isclose(mid.pos[1], 3.0, abs_tol=1e-10)
    assert math.isclose(mid.pos[2], 4.0, abs_tol=1e-10)
