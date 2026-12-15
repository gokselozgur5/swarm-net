"""Tests for 2D occupancy grid and log-odds ray-cast SLAM."""

import pytest

from swarm_net.slam_2d import OccupancyGrid2D, Slam2D, bresenham_ray


def test_bresenham_ray_endpoints():
    ray = bresenham_ray(0, 0, 3, 2)
    assert ray[0] == (0, 0)
    assert ray[-1] == (3, 2)
    assert len(ray) == 4


def test_world_to_grid_counts_cell_when_ratio_is_an_ulp_under_an_integer():
    grid = OccupancyGrid2D(20, 20, 0.1)
    assert grid.world_to_grid(0.3, 0.0) == (3, 0)
    assert grid.world_to_grid(0.1 + 0.1 + 0.1, 0.0) == (3, 0)
    assert grid.world_to_grid(0.1, 0.0) == (1, 0)
    assert grid.world_to_grid(0.2, 0.0) == (2, 0)
    assert grid.world_to_grid(0.25, 0.0) == (2, 0)
    assert grid.world_to_grid(-0.3, 0.0) == (-3, 0)


def test_occupancy_grid_log_odds_clamping():
    grid = OccupancyGrid2D(width=10, height=10, resolution=0.5, l_min=-2.0, l_max=2.0)
    for _ in range(10):
        grid.update_cell(2, 2, 1.0)
    assert grid.grid[2][2] == 2.0
    assert grid.probability(2, 2) > 0.85


def test_slam_2d_marks_free_and_occupied():
    grid = OccupancyGrid2D(width=20, height=20, resolution=0.5)
    slam = Slam2D(grid=grid, max_range=8.0)
    for _ in range(3):
        slam.update_scan((1.0, 1.0, 0.0), [(0.0, 3.0)])
    # Origin (2, 2) and intermediate cells should be free; endpoint (8, 2) occupied.
    assert grid.probability(2, 2) < 0.5
    assert grid.probability(5, 2) < 0.5
    assert grid.probability(8, 2) >= 0.7
    assert (8, 2) in slam.occupied_cells(threshold=0.7)


def test_slam_2d_max_range_no_hit():
    grid = OccupancyGrid2D(width=20, height=20, resolution=1.0)
    slam = Slam2D(grid=grid, max_range=5.0)
    slam.update_scan((0.5, 0.5, 0.0), [(0.0, 5.0)])
    assert slam.occupied_cells(threshold=0.6) == []
    assert grid.probability(5, 0) < 0.5


def test_slam_2d_ignores_invalid_ranges():
    grid = OccupancyGrid2D(width=20, height=20, resolution=0.5)
    slam = Slam2D(grid=grid, max_range=8.0)
    for _ in range(3):
        slam.update_scan((1.0, 1.0, 0.0), [(0.0, 3.0)])
    before = [row[:] for row in grid.grid]
    for invalid in (0.0, -1.0, float("nan"), float("-inf")):
        for _ in range(5):
            slam.update_scan((1.0, 1.0, 0.0), [(0.0, invalid)])
    assert grid.grid == before
    assert (8, 2) in slam.occupied_cells(threshold=0.7)
    assert grid.probability(17, 2) == 0.5


def test_slam_2d_pos_inf_is_miss_and_marks_endpoint_free():
    grid = OccupancyGrid2D(width=20, height=20, resolution=1.0)
    slam = Slam2D(grid=grid, max_range=5.0)
    slam.update_scan((0.5, 0.5, 0.0), [(0.0, float("inf"))])
    assert slam.occupied_cells(threshold=0.6) == []
    assert grid.probability(5, 0) < 0.5


def test_occupied_cells_rejects_nonfinite_threshold():
    grid = OccupancyGrid2D(100, 100)
    slam = Slam2D(grid, max_range=10.0)
    slam.update_scan((0.0, 0.0, 0.0), [(0.0, 5.0)])
    assert slam.occupied_cells(0.7) == [(50, 0)]
    with pytest.raises(ValueError):
        slam.occupied_cells(float("nan"))


def test_occupancy_grid_rejects_nonfinite_l_occ():
    with pytest.raises(ValueError):
        OccupancyGrid2D(2, 2, l_occ=float("nan"))
    grid = OccupancyGrid2D(2, 2)
    grid.update_cell(0, 0, grid.l_occ)
    assert grid.grid[0][0] == 0.85


def test_occupancy_grid_rejects_nonfinite_l_max():
    with pytest.raises(ValueError):
        OccupancyGrid2D(2, 2, l_max=float("nan"))
    grid = OccupancyGrid2D(2, 2)
    grid.update_cell(0, 0, grid.l_occ)
    assert grid.grid[0][0] == 0.85


def test_occupancy_grid_rejects_nonfinite_l_free():
    with pytest.raises(ValueError):
        OccupancyGrid2D(2, 2, l_free=float("nan"))
    grid = OccupancyGrid2D(2, 2)
    grid.update_cell(0, 0, grid.l_free)
    assert grid.grid[0][0] == -0.4


def test_occupancy_grid_rejects_nonfinite_l_min():
    with pytest.raises(ValueError):
        OccupancyGrid2D(2, 2, l_min=float("nan"))
    grid = OccupancyGrid2D(2, 2)
    grid.update_cell(0, 0, grid.l_occ)
    assert grid.grid[0][0] == 0.85


def test_occupancy_grid_rejects_invalid_resolution_or_dimensions():
    with pytest.raises(ValueError):
        OccupancyGrid2D(width=10, height=10, resolution=0.0)
    with pytest.raises(ValueError):
        OccupancyGrid2D(width=0, height=10, resolution=1.0)


def test_slam_2d_skips_non_finite_pose_and_angle():
    grid = OccupancyGrid2D(width=10, height=10, resolution=1.0)
    slam = Slam2D(grid=grid, max_range=5.0)
    before = [row[:] for row in grid.grid]
    slam.update_scan((float("nan"), 0.5, 0.0), [(0.0, 2.0)])
    slam.update_scan((0.5, 0.5, 0.0), [(float("nan"), 2.0), (float("inf"), 2.0)])
    assert grid.grid == before
