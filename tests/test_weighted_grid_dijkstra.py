"""Unit tests for swarm_net.weighted_grid_dijkstra."""

import math
import pytest

from swarm_net.weighted_grid_dijkstra import weighted_grid_dijkstra


def test_lowest_risk_path_around_obstacles() -> None:
    grid = [
        [1.0, 9.0, 1.0],
        [1.0, math.inf, 1.0],
        [1.0, 1.0, 1.0],
    ]
    path, cost = weighted_grid_dijkstra(grid, (0, 0), (0, 2))
    assert path == [(0, 0), (1, 0), (2, 0), (2, 1), (2, 2), (1, 2), (0, 2)]
    assert cost == pytest.approx(6.0)


def test_start_equals_goal() -> None:
    path, cost = weighted_grid_dijkstra([[5.0, 1.0], [1.0, 1.0]], (0, 0), (0, 0))
    assert path == [(0, 0)]
    assert cost == 0.0


@pytest.mark.parametrize(
    "grid,start,goal",
    [
        ([], (0, 0), (0, 0)),
        ([[1.0], [1.0, 2.0]], (0, 0), (0, 0)),
        ([[-1.0]], (0, 0), (0, 0)),
        ([[math.nan]], (0, 0), (0, 0)),
        ([[1.0]], (0, 0), (1, 0)),
        ([[math.inf]], (0, 0), (0, 0)),
        ([[1.0, math.inf], [math.inf, 1.0]], (0, 0), (1, 1)),
    ],
)
def test_invalid_inputs_and_unreachable_raise(grid, start, goal) -> None:
    with pytest.raises(ValueError):
        weighted_grid_dijkstra(grid, start, goal)
