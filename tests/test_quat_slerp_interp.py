"""Unit tests for swarm_net.quat_slerp_interp."""

import math
import pytest

from swarm_net.quat_slerp_interp import (
    normalize_quat,
    quat_geodesic_angle,
    quat_slerp,
    quat_slew_step,
)


def test_slerp_midpoint_and_antipodal() -> None:
    q0 = (1.0, 0.0, 0.0, 0.0)
    q1 = (-math.cos(math.pi / 2), 0.0, 0.0, -math.sin(math.pi / 2))
    mid = quat_slerp(q0, q1, 0.5)
    assert math.isclose(quat_geodesic_angle(q0, mid), math.pi / 2, abs_tol=1e-6)


def test_slerp_nlerp_fallback() -> None:
    q0 = (1.0, 0.0, 0.0, 0.0)
    q1 = (1.0, 1e-5, 0.0, 0.0)
    res = quat_slerp(q0, q1, 0.5)
    norm = math.sqrt(sum(v * v for v in res))
    assert math.isclose(norm, 1.0, abs_tol=1e-12)


def test_geodesic_angle_and_slew_step() -> None:
    q0 = (1.0, 0.0, 0.0, 0.0)
    q1 = (0.0, 0.0, 0.0, 1.0)
    assert math.isclose(quat_geodesic_angle(q0, q1), math.pi, abs_tol=1e-9)
    step = quat_slew_step(q0, q1, 1.0, 0.5)
    assert math.isclose(quat_geodesic_angle(q0, step), 0.5, abs_tol=1e-6)
    done = quat_slew_step(q0, q1, 10.0, 1.0)
    assert math.isclose(quat_geodesic_angle(done, q1), 0.0, abs_tol=1e-9)


def test_equal_quaternion_geodesic_is_zero() -> None:
    q = (0.1, 0.2, 0.3, 0.4)
    assert quat_geodesic_angle(q, q) == 0.0
    assert quat_geodesic_angle(q, (-q[0], -q[1], -q[2], -q[3])) == 0.0
    assert quat_geodesic_angle((1.0, 0.0, 0.0, 0.0), (0.0, 0.0, 0.0, 1.0)) != 0.0


def test_equal_quaternion_stays_normalized() -> None:
    q = (0.1, 0.2, 0.3, 0.4)
    assert quat_slerp(q, q, 0.3) == normalize_quat(q)
    other = (0.2, 0.1, 0.0, 0.9)
    mixed = quat_slerp(q, other, 0.5)
    assert mixed != normalize_quat(q)
    assert mixed != normalize_quat(other)
    assert quat_slerp((1.0, 0.0, 0.0, 0.0), (1.0, 0.0, 0.0, 0.0), 0.3) == (
        1.0,
        0.0,
        0.0,
        0.0,
    )


def test_guards_reject_invalid_inputs() -> None:
    q0 = (1.0, 0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        normalize_quat((float("nan"), 0.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        normalize_quat((0.0, 0.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        quat_slerp(q0, q0, -0.1)
    with pytest.raises(ValueError):
        quat_slew_step(q0, q0, -1.0, 0.1)
