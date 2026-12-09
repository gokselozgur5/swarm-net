"""Deterministic geometric invariant tests for swarm_net.dubins."""

from __future__ import annotations

import math

import pytest

from swarm_net.dubins import plan_dubins_path, sample_dubins_path


def _angle_diff(a: float, b: float) -> float:
    return abs((a - b + math.pi) % (2.0 * math.pi) - math.pi)


@pytest.mark.parametrize(
    ("start", "goal", "radius"),
    [
        ((0.0, 0.0, 0.0), (10.0, 0.0, 0.0), 2.0),
        ((0.0, 0.0, 0.5), (8.0, 6.0, 1.2), 1.5),
        ((-3.0, 4.0, math.pi), (5.0, -2.0, -math.pi / 2.0), 3.0),
        ((1.0, 1.0, 0.0), (1.5, 1.5, math.pi), 4.0),
    ],
)
def test_path_length_lower_bound_euclidean(
    start: tuple[float, float, float],
    goal: tuple[float, float, float],
    radius: float,
) -> None:
    path = plan_dubins_path(start, goal, radius)
    euclid = math.hypot(goal[0] - start[0], goal[1] - start[1])
    assert path.total_length >= euclid - 1e-9


@pytest.mark.parametrize(
    ("start", "goal", "radius"),
    [
        ((0.0, 0.0, 0.0), (12.0, 5.0, 0.7), 2.0),
        ((2.0, -3.0, 1.1), (-4.0, 7.0, -0.8), 1.5),
        ((0.0, 0.0, 0.0), (0.5, 0.0, math.pi), 2.5),
    ],
)
def test_endpoint_pose_accuracy(
    start: tuple[float, float, float],
    goal: tuple[float, float, float],
    radius: float,
) -> None:
    path = plan_dubins_path(start, goal, radius)
    samples = sample_dubins_path(start, path, step_size=0.25)
    end_x, end_y, end_yaw = samples[-1]
    assert math.isclose(end_x, goal[0], abs_tol=1e-6)
    assert math.isclose(end_y, goal[1], abs_tol=1e-6)
    assert _angle_diff(end_yaw, goal[2]) < 1e-6


@pytest.mark.parametrize("k_start,k_goal", [(1, -1), (-2, 3), (4, 0)])
def test_angle_wrapping_invariance(k_start: int, k_goal: int) -> None:
    base_start = (1.0, -2.0, 0.4)
    base_goal = (9.0, 5.0, -1.1)
    wrapped_start = (base_start[0], base_start[1], base_start[2] + 2.0 * math.pi * k_start)
    wrapped_goal = (base_goal[0], base_goal[1], base_goal[2] + 2.0 * math.pi * k_goal)
    p_base = plan_dubins_path(base_start, base_goal, turn_radius=2.0)
    p_wrap = plan_dubins_path(wrapped_start, wrapped_goal, turn_radius=2.0)
    assert p_base.word == p_wrap.word
    assert math.isclose(p_base.total_length, p_wrap.total_length, rel_tol=1e-9, abs_tol=1e-9)


@pytest.mark.parametrize("scale", [0.5, 2.5, 10.0])
def test_scale_invariance_with_turn_radius(scale: float) -> None:
    start = (1.5, -1.0, 0.3)
    goal = (7.5, 4.0, 1.9)
    radius = 2.0
    p_base = plan_dubins_path(start, goal, radius)
    p_scaled = plan_dubins_path(
        (start[0] * scale, start[1] * scale, start[2]),
        (goal[0] * scale, goal[1] * scale, goal[2]),
        radius * scale,
    )
    assert p_base.word == p_scaled.word
    assert math.isclose(p_scaled.total_length, p_base.total_length * scale, rel_tol=1e-9)


def test_coincident_poses_degenerate_cases() -> None:
    pose = (3.0, -4.0, 0.8)
    same = plan_dubins_path(pose, pose, turn_radius=2.0)
    assert math.isclose(same.total_length, 0.0, abs_tol=1e-9)
    samples = sample_dubins_path(pose, same, step_size=0.5)
    assert len(samples) == 1
    assert math.isclose(samples[0][0], pose[0], abs_tol=1e-9)
    assert math.isclose(samples[0][1], pose[1], abs_tol=1e-9)

    flipped = (pose[0], pose[1], pose[2] + math.pi)
    turn_in_place = plan_dubins_path(pose, flipped, turn_radius=2.0)
    assert turn_in_place.total_length > 0.0
    end_x, end_y, end_yaw = sample_dubins_path(pose, turn_in_place, step_size=0.2)[-1]
    assert math.isclose(end_x, flipped[0], abs_tol=1e-6)
    assert math.isclose(end_y, flipped[1], abs_tol=1e-6)
    assert _angle_diff(end_yaw, flipped[2]) < 1e-6


@pytest.mark.parametrize("bad_radius", [0.0, -1.0, float("nan"), float("inf")])
def test_invalid_turn_radius_raises(bad_radius: float) -> None:
    with pytest.raises(ValueError, match="turn_radius"):
        plan_dubins_path((0.0, 0.0, 0.0), (1.0, 0.0, 0.0), bad_radius)
