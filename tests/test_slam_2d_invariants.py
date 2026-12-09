"""Deterministic invariant and boundary tests for 2D SLAM."""

from __future__ import annotations

import math

from swarm_net.slam_2d import OccupancyGrid2D, Slam2D


def test_empty_scan_is_noop() -> None:
    """Empty scan leaves all grid cells at zero log-odds."""
    grid = OccupancyGrid2D(width=10, height=10, resolution=1.0)
    slam = Slam2D(grid=grid, max_range=5.0)
    slam.update_scan((2.0, 2.0, 0.0), [])
    assert all(cell == 0.0 for row in grid.grid for cell in row)
    assert slam.occupied_cells() == []


def test_occupied_cell_log_odds_monotonicity() -> None:
    """Repeated hits monotonically increase log-odds up to l_max."""
    grid = OccupancyGrid2D(width=10, height=10, resolution=1.0)
    slam = Slam2D(grid=grid, max_range=8.0)
    prev = grid.grid[2][5]
    for _ in range(10):
        slam.update_scan((2.0, 2.0, 0.0), [(0.0, 3.0)])
        curr = grid.grid[2][5]
        assert curr >= prev
        assert curr <= grid.l_max
        prev = curr
    assert grid.grid[2][5] == grid.l_max
    assert (5, 2) in slam.occupied_cells()


def test_out_of_bounds_clamping() -> None:
    """Out-of-bounds rays do not raise and clamp in-bounds cells."""
    grid = OccupancyGrid2D(width=5, height=5, resolution=1.0)
    slam = Slam2D(grid=grid, max_range=20.0)
    slam.update_scan((2.0, 2.0, 0.0), [(0.0, 15.0), (math.pi, 15.0)])
    assert grid.probability(-1, 0) == 0.5
    assert grid.probability(5, 5) == 0.5
    assert grid.l_min <= grid.grid[2][2] <= grid.l_max


def test_nan_and_inf_ray_rejection() -> None:
    """Non-finite angles, NaN/non-positive ranges, and non-finite poses are ignored."""
    grid = OccupancyGrid2D(width=6, height=6, resolution=1.0)
    slam = Slam2D(grid=grid, max_range=5.0)
    slam.update_scan((math.nan, 2.0, 0.0), [(0.0, 2.0)])
    slam.update_scan(
        (2.0, 2.0, 0.0),
        [(math.nan, 2.0), (math.inf, 2.0), (0.0, math.nan), (0.0, -1.0), (0.0, 0.0)],
    )
    assert all(cell == 0.0 for row in grid.grid for cell in row)


def test_grid_reset_consistency() -> None:
    """Re-initializing a fresh grid produces identical state after updates."""
    grid_a = OccupancyGrid2D(width=8, height=8, resolution=1.0)
    slam_a = Slam2D(grid=grid_a, max_range=6.0)
    slam_a.update_scan((1.0, 1.0, 0.0), [(0.0, 3.0)])
    assert slam_a.occupied_cells() == [(4, 1)]

    grid_b = OccupancyGrid2D(width=8, height=8, resolution=1.0)
    slam_b = Slam2D(grid=grid_b, max_range=6.0)
    assert slam_b.occupied_cells() == []
    assert all(cell == 0.0 for row in grid_b.grid for cell in row)
    slam_b.update_scan((1.0, 1.0, 0.0), [(0.0, 3.0)])
    assert grid_a.grid == grid_b.grid
