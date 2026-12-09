import math
import pytest

from swarm_net.trapezoid_vel_profile import TrapezoidProfile, TrapezoidState


def test_invalid_inputs():
    with pytest.raises(ValueError):
        TrapezoidProfile(float("nan"), 2.0, 1.0)
    with pytest.raises(ValueError):
        TrapezoidProfile(1.0, 0.0, 1.0)
    with pytest.raises(ValueError):
        TrapezoidProfile(1.0, 1.0, float("inf"))


def test_trapezoidal_phases():
    p = TrapezoidProfile(10.0, 2.0, 2.0)
    assert math.isclose(p.t_acc, 1.0)
    assert math.isclose(p.t_cruise, 4.0)
    assert math.isclose(p.t_total, 6.0)
    assert p.evaluate(0.5) == TrapezoidState(0.25, 1.0, 2.0)
    assert p.evaluate(3.0) == TrapezoidState(5.0, 2.0, 0.0)
    assert p.evaluate(5.5) == TrapezoidState(9.75, 1.0, -2.0)
    assert p.evaluate(10.0) == TrapezoidState(10.0, 0.0, 0.0)


def test_triangular_negative_and_zero():
    tri = TrapezoidProfile(2.0, 10.0, 2.0)
    assert math.isclose(tri.t_cruise, 0.0)
    assert math.isclose(tri.v_peak, 2.0)
    assert math.isclose(tri.t_total, 2.0)
    assert math.isclose(tri.evaluate(1.0).pos, 1.0)
    assert math.isclose(tri.evaluate(1.0).vel, 2.0)

    neg = TrapezoidProfile(-10.0, 2.0, 2.0)
    assert neg.evaluate(3.0) == TrapezoidState(-5.0, -2.0, 0.0)

    zero = TrapezoidProfile(0.0, 2.0, 2.0)
    assert zero.evaluate(1.0) == TrapezoidState(0.0, 0.0, 0.0)
