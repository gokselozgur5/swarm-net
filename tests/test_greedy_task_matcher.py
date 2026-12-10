"""Unit tests for greedy_task_matcher."""

import math
import pytest

from swarm_net.greedy_task_matcher import TaskAssignment, greedy_match


def test_basic_square_matching() -> None:
    res = greedy_match([[10.0, 2.0], [3.0, 8.0]])
    assert len(res.assignments) == 2
    assert res.total_cost == 5.0
    assert res.unassigned_tasks == []


def test_max_cost_gating_leaves_unassigned() -> None:
    res = greedy_match([[1.0, 12.0], [15.0, 20.0]], max_cost=5.0)
    assert res.assignments == [TaskAssignment(uav_idx=0, task_idx=0, cost=1.0)]
    assert res.total_cost == 1.0
    assert res.unassigned_tasks == [1]


def test_rectangular_more_tasks_than_uavs() -> None:
    res = greedy_match([[4.0, 1.0, 3.0]])
    assert len(res.assignments) == 1
    assert res.assignments[0].task_idx == 1
    assert res.unassigned_tasks == [0, 2]


def test_empty_matrix() -> None:
    res = greedy_match([])
    assert res.assignments == []
    assert res.total_cost == 0.0
    assert res.unassigned_tasks == []


@pytest.mark.parametrize(
    "matrix,max_cost",
    [
        ([[1.0], [1.0, 2.0]], None),
        ([[math.nan]], None),
        ([[math.inf]], None),
        ([[-1.0]], None),
        ([[1.0]], 0.0),
    ],
)
def test_validation_errors(matrix: list[list[float]], max_cost: float | None) -> None:
    with pytest.raises(ValueError):
        greedy_match(matrix, max_cost=max_cost)
