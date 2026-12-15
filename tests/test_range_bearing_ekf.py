"""Unit tests for 2D range-bearing EKF measurement update."""

import math
import pytest

from swarm_net.range_bearing_ekf import (
    EkfState2D,
    RangeBearingMeas,
    update_range_bearing,
    wrap_angle,
)


def _base_state() -> EkfState2D:
    return EkfState2D(x=0.0, y=0.0, cov=((1.0, 0.0), (0.0, 1.0)))


def test_update_converges_and_shrinks_cov() -> None:
    s = _base_state()
    m = RangeBearingMeas(10.0, 0.0, 9.0, 0.0, 0.25, 0.01)
    nxt = update_range_bearing(s, m)
    assert 0.5 < nxt.x < 1.0
    assert abs(nxt.y) < 1e-12
    assert nxt.cov[0][0] < s.cov[0][0]


def test_bearing_wrap_across_pi() -> None:
    s = _base_state()
    m = RangeBearingMeas(-5.0, 0.0, 5.0, -math.pi + 0.05, 0.1, 0.01)
    nxt = update_range_bearing(s, m)
    assert 0.0 < nxt.y < 0.5


def test_in_range_range_bearing_wrap_stays_exact() -> None:
    assert wrap_angle(0.1) == 0.1
    assert wrap_angle(-0.1) == -0.1
    assert wrap_angle(math.pi) == math.pi
    assert wrap_angle(-math.pi) == math.pi
    assert wrap_angle(0.1 + 2 * math.pi) != 0.1


def test_wrap_angle_rejects_non_finite_and_keeps_closed_pi() -> None:
    assert wrap_angle(math.pi) == math.pi
    assert wrap_angle(-math.pi) == math.pi
    assert wrap_angle(0.0) == 0.0
    with pytest.raises(ValueError, match="angle must be finite"):
        wrap_angle(float("nan"))
    with pytest.raises(ValueError, match="angle must be finite"):
        wrap_angle(float("inf"))


def test_guards_reject_invalid_inputs() -> None:
    s = _base_state()
    with pytest.raises(ValueError):
        update_range_bearing(s, RangeBearingMeas(0.0, 0.0, 1.0, 0.0, 0.1, 0.1))
    with pytest.raises(ValueError):
        update_range_bearing(s, RangeBearingMeas(1.0, 0.0, 1.0, 0.0, 0.0, 0.1))
    with pytest.raises(ValueError):
        update_range_bearing(s, RangeBearingMeas(1.0, 0.0, 1.0, 0.0, float("nan"), 0.1))
