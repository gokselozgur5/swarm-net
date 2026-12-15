"""Unit tests for DEM elevation grid and AGL clearance controller."""

import pytest

from swarm_net.terrain import AGLController, ElevationGrid


def test_elevation_grid_bilinear_and_clamping() -> None:
    grid = ElevationGrid(
        elevations=(
            (0.0, 10.0),
            (20.0, 30.0),
        ),
        origin_x=0.0,
        origin_y=0.0,
        cell_size=10.0,
    )
    assert grid.elevation_at(0.0, 0.0) == pytest.approx(0.0)
    assert grid.elevation_at(10.0, 10.0) == pytest.approx(30.0)
    assert grid.elevation_at(5.0, 5.0) == pytest.approx(15.0)
    assert grid.elevation_at(-5.0, -5.0) == pytest.approx(0.0)
    assert grid.elevation_at(25.0, 25.0) == pytest.approx(30.0)


def test_elevation_grid_validation() -> None:
    with pytest.raises(ValueError):
        ElevationGrid(elevations=((0.0,),), cell_size=0.0)
    with pytest.raises(ValueError):
        ElevationGrid(elevations=())
    with pytest.raises(ValueError):
        ElevationGrid(elevations=((0.0, 1.0), (2.0,)))


def test_agl_controller_clearance_and_command() -> None:
    grid = ElevationGrid(elevations=((100.0, 100.0), (100.0, 100.0)))
    ctrl = AGLController(grid=grid, min_agl=10.0, target_agl=25.0, kp_z=0.5, max_vz=4.0)
    assert ctrl.agl_at(0.5, 0.5, 115.0) == pytest.approx(15.0)
    assert ctrl.is_safe(0.5, 0.5, 110.0) is True
    assert ctrl.is_safe(0.5, 0.5, 109.9) is False
    assert ctrl.target_altitude(0.5, 0.5) == pytest.approx(125.0)
    assert ctrl.vertical_command(0.5, 0.5, 121.0) == pytest.approx(2.0)
    assert ctrl.vertical_command(0.5, 0.5, 100.0) == pytest.approx(4.0)
    assert ctrl.vertical_command(0.5, 0.5, 150.0) == pytest.approx(-4.0)


def test_elevation_grid_rejects_non_finite_origin() -> None:
    grid = ElevationGrid(
        elevations=((0.0, 100.0), (0.0, 0.0)),
        cell_size=1.0,
    )
    assert grid.elevation_at(1.0, 0.0) == pytest.approx(100.0)
    with pytest.raises(ValueError):
        ElevationGrid(
            elevations=((0.0, 100.0), (0.0, 0.0)),
            origin_x=float("inf"),
            cell_size=1.0,
        )


def test_elevation_at_rejects_non_finite_xy() -> None:
    grid = ElevationGrid(
        elevations=((0.0, 100.0), (0.0, 0.0)),
        cell_size=1.0,
    )
    assert grid.elevation_at(0.0, 0.0) == pytest.approx(0.0)
    assert grid.elevation_at(1.0, 0.0) == pytest.approx(100.0)
    with pytest.raises(ValueError, match="finite"):
        grid.elevation_at(float("inf"), 0.0)
    with pytest.raises(ValueError, match="finite"):
        grid.elevation_at(float("nan"), 0.0)


def test_terrain_rejects_nan_inputs() -> None:
    nan = float("nan")
    with pytest.raises(ValueError, match="finite"):
        ElevationGrid(elevations=((0.0,),), cell_size=nan)
    grid = ElevationGrid(elevations=((0.0,),))
    with pytest.raises(ValueError, match="finite"):
        grid.elevation_at(nan, 0.0)
    with pytest.raises(ValueError, match="finite"):
        AGLController(grid=grid, min_agl=nan)
    with pytest.raises(ValueError, match="finite"):
        AGLController(grid=grid, target_agl=nan)
    with pytest.raises(ValueError, match="finite"):
        AGLController(grid=grid, kp_z=nan)
    with pytest.raises(ValueError, match="finite"):
        AGLController(grid=grid, max_vz=nan)


def test_elevation_grid_rejects_non_finite_cell() -> None:
    grid = ElevationGrid(elevations=((0.0, 100.0), (0.0, 0.0)))
    assert grid.elevation_at(0.0, 0.0) == 0.0
    bad = ElevationGrid(elevations=((float("inf"), 0.0), (0.0, 0.0)))
    with pytest.raises(ValueError):
        bad.elevation_at(0.0, 0.0)


def test_elevation_snaps_cell_ratio_an_ulp_off_an_integer() -> None:
    row = tuple(10.0 * c for c in range(6))
    grid = ElevationGrid(elevations=(row, row), cell_size=0.1)
    assert grid.elevation_at(0.3, 0.0) == 30.0
    assert grid.elevation_at(0.1 + 0.1 + 0.1, 0.0) == 30.0
    assert grid.elevation_at(0.2, 0.0) == 20.0
    assert grid.elevation_at(0.25, 0.0) == 25.0
    assert grid.elevation_at(0.4, 0.0) == 40.0


def test_vertical_command_rejects_non_finite_z() -> None:
    grid = ElevationGrid(elevations=((0.0, 0.0), (0.0, 0.0)))
    ctrl = AGLController(grid=grid)
    assert ctrl.vertical_command(0.0, 0.0, 30.0) == pytest.approx(-5.0)
    with pytest.raises(ValueError):
        ctrl.vertical_command(0.0, 0.0, float("nan"))
    with pytest.raises(ValueError):
        ctrl.vertical_command(0.0, 0.0, float("inf"))
