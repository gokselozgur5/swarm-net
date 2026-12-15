"""Unit tests for the 2D Dubins shortest-path planner."""

import math
import pytest

from swarm_net.dubins import (
    DubinsPath,
    DubinsWord,
    _mod2pi,
    plan_dubins_path,
    sample_dubins_path,
)


def _angle_diff(a: float, b: float) -> float:
    return abs((a - b + math.pi) % (2.0 * math.pi) - math.pi)


def test_straight_line_lsl_and_rsr() -> None:
    path = plan_dubins_path((0.0, 0.0, 0.0), (10.0, 0.0, 0.0), turn_radius=2.0)
    assert math.isclose(path.total_length, 10.0, abs_tol=1e-6)
    poses = sample_dubins_path((0.0, 0.0, 0.0), path, step_size=0.5)
    assert math.isclose(poses[-1][0], 10.0, abs_tol=1e-5)
    assert math.isclose(poses[-1][1], 0.0, abs_tol=1e-5)
    assert _angle_diff(poses[-1][2], 0.0) < 1e-5


@pytest.mark.parametrize(
    "start,goal,radius",
    [
        ((0.0, 0.0, 0.0), (5.0, 5.0, math.pi / 2.0), 1.5),
        ((1.0, -2.0, math.pi / 3.0), (-4.0, 3.0, -math.pi / 4.0), 2.0),
        ((0.0, 0.0, 0.0), (0.5, 0.0, math.pi), 3.0),
        ((0.0, 0.0, math.pi), (0.5, 0.0, 0.0), 3.0),
    ],
)
def test_sampled_endpoint_matches_goal(
    start: tuple[float, float, float],
    goal: tuple[float, float, float],
    radius: float,
) -> None:
    path = plan_dubins_path(start, goal, turn_radius=radius)
    assert path.word in tuple(DubinsWord)
    poses = sample_dubins_path(start, path, step_size=0.25)
    assert math.isclose(poses[-1][0], goal[0], abs_tol=1e-4)
    assert math.isclose(poses[-1][1], goal[1], abs_tol=1e-4)
    assert _angle_diff(poses[-1][2], goal[2]) < 1e-4


def test_zero_distance_and_invalid_inputs() -> None:
    path = plan_dubins_path((1.0, 2.0, 0.5), (1.0, 2.0, 0.5), turn_radius=1.0)
    assert math.isclose(path.total_length, 0.0, abs_tol=1e-6)
    with pytest.raises(ValueError):
        plan_dubins_path((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), turn_radius=0.0)
    with pytest.raises(ValueError):
        sample_dubins_path((0.0, 0.0, 0.0), path, step_size=-1.0)


@pytest.mark.parametrize("bad_val", [float("nan"), float("inf"), float("-inf")])
def test_nonfinite_inputs_raise_value_error(bad_val: float) -> None:
    """Non-finite radius, step_size, or pose values must raise ValueError."""
    with pytest.raises(ValueError, match="turn_radius"):
        plan_dubins_path((0.0, 0.0, 0.0), (5.0, 0.0, 0.0), turn_radius=bad_val)
    with pytest.raises(ValueError, match="finite"):
        plan_dubins_path((bad_val, 0.0, 0.0), (5.0, 0.0, 0.0), turn_radius=1.0)
    with pytest.raises(ValueError, match="finite"):
        plan_dubins_path((0.0, 0.0, 0.0), (5.0, bad_val, 0.0), turn_radius=1.0)
    path = plan_dubins_path((0.0, 0.0, 0.0), (5.0, 0.0, 0.0), turn_radius=1.0)
    with pytest.raises(ValueError, match="step_size"):
        sample_dubins_path((0.0, 0.0, 0.0), path, step_size=bad_val)
    with pytest.raises(ValueError, match="finite"):
        sample_dubins_path((0.0, 0.0, bad_val), path, step_size=0.5)


def test_mod2pi_negative_epsilon_and_full_turns_are_zero() -> None:
    two_pi = 2.0 * math.pi
    assert _mod2pi(-1e-16) == 0.0
    assert _mod2pi(two_pi) == 0.0
    assert _mod2pi(-two_pi) == 0.0


def test_mod2pi_rejects_nan_and_keeps_finite_wrap() -> None:
    two_pi = 2.0 * math.pi
    assert _mod2pi(0.0) == 0.0
    assert _mod2pi(two_pi) == 0.0
    assert _mod2pi(two_pi + 0.5) == 0.5
    with pytest.raises(ValueError, match="angle must be finite"):
        _mod2pi(float("nan"))


def test_plan_dubins_path_rejects_heading_gap_inside_slop() -> None:
    zero = plan_dubins_path((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 1.0)
    assert (
        zero.word == DubinsWord.LSL
        and zero.lengths == (0.0, 0.0, 0.0)
        and zero.total_length == 0.0
    )
    with pytest.raises(ValueError, match="heading gap must exceed 1e-12"):
        plan_dubins_path((0.0, 0.0, 0.0), (0.0, 0.0, 1e-12), 1.0)
    nxt = plan_dubins_path(
        (0.0, 0.0, 0.0), (0.0, 0.0, 1.0000000000000002e-12), 1.0
    )
    assert (
        nxt.word == DubinsWord.RSR
        and nxt.lengths == (0.0, 0.0, 6.283185307178586)
        and nxt.total_length == 6.283185307178586
    )


def test_sample_dubins_path_drops_extra_pose_past_integer() -> None:
    """Do not ceil total/step_size when ratio is one ULP above an integer."""
    start = (0.0, 0.0, 0.0)
    radius = 1.0
    sum_path = DubinsPath(DubinsWord.LSL, (0.1, 0.1, 0.1), radius)
    assert sum_path.total_length == 0.30000000000000004
    poses_sum = sample_dubins_path(start, sum_path, step_size=0.1)
    assert len(poses_sum) == 4

    arc_path = DubinsPath(DubinsWord.LSL, (0.3, 0.0, 0.0), radius)
    poses_01 = sample_dubins_path(start, arc_path, step_size=0.1)
    assert len(poses_01) == 4
    poses_03 = sample_dubins_path(start, arc_path, step_size=0.3)
    assert len(poses_03) == 2
