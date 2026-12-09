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
