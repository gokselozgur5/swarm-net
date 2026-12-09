"""Unit tests for the Hungarian task-to-drone assignment solver."""

import math

import pytest

from swarm_net.hungarian import AssignmentResult, solve_assignment


def test_empty_cost_matrix() -> None:
    assert solve_assignment([]) == AssignmentResult(assignments=(), total_cost=0.0)
    assert solve_assignment([[]]) == AssignmentResult(assignments=(), total_cost=0.0)


def test_square_cost_matrix() -> None:
    cost = [
        [4.0, 1.0, 3.0],
        [2.0, 0.0, 5.0],
        [3.0, 2.0, 2.0],
    ]
    res = solve_assignment(cost)
    assert res.total_cost == 5.0
    assert len(res.assignments) == 3
    assert len({c for _, c in res.assignments}) == 3


def test_rectangular_more_drones_than_tasks() -> None:
    cost = [
        [10.0, 2.0, 8.0, 1.0],
        [3.0, 7.0, 5.0, 9.0],
    ]
    res = solve_assignment(cost)
    assert res.total_cost == 4.0
    assert set(res.assignments) == {(0, 3), (1, 0)}


def test_rectangular_more_tasks_than_drones() -> None:
    cost = [
        [1.0, 5.0],
        [4.0, 2.0],
        [3.0, 6.0],
    ]
    res = solve_assignment(cost)
    assert res.total_cost == 3.0
    assert set(res.assignments) == {(0, 0), (1, 1)}


def test_ragged_matrix_raises() -> None:
    with pytest.raises(ValueError, match="rectangular"):
        solve_assignment([[1.0, 2.0], [3.0]])


@pytest.mark.parametrize(
    "matrix",
    [
        [[1.0, 2.0], [math.nan, 3.0]],
        [[-math.inf]],
        [[math.inf]],
        [[1.0, 2.0], [math.nan, math.nan]],
        [[math.inf, 1.0], [math.inf, 2.0]],
    ],
)
def test_non_finite_cost_matrix_raises(matrix: list[list[float]]) -> None:
    with pytest.raises(ValueError, match="finite"):
        solve_assignment(matrix)
