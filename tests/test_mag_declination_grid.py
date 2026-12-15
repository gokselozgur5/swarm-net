"""Unit tests for swarm_net.mag_declination_grid."""

import math
import pytest

from swarm_net.mag_declination_grid import MagDeclinationGrid, wrap_heading_deg


def _sample_grid() -> MagDeclinationGrid:
    return MagDeclinationGrid.from_sequence(40.0, 28.0, 1.0, 1.0, 2, 2, [4.0, 6.0, 8.0, 10.0])


def test_bilinear_interpolation_exact_and_midpoint() -> None:
    grid = _sample_grid()
    assert grid.lookup(40.0, 28.0) == pytest.approx(4.0)
    assert grid.lookup(41.0, 29.0) == pytest.approx(10.0)
    assert grid.lookup(40.5, 28.5) == pytest.approx(7.0)


def test_heading_conversion_wraps_across_zero() -> None:
    grid = _sample_grid()
    assert grid.magnetic_to_true(40.5, 28.5, 356.0) == pytest.approx(3.0)
    assert grid.true_to_magnetic(40.5, 28.5, 3.0) == pytest.approx(356.0)
    assert wrap_heading_deg(-10.0) == pytest.approx(350.0)


def test_lookup_snaps_grid_ratio_an_ulp_off_an_integer() -> None:
    rows, cols = 6, 2
    values = [10.0 * r for r in range(rows) for _ in range(cols)]
    grid = MagDeclinationGrid.from_sequence(0.0, 0.0, 0.1, 0.1, rows, cols, values)
    assert grid.lookup(0.3, 0.0) == 30.0
    assert grid.lookup(0.1 + 0.1 + 0.1, 0.0) == 30.0
    assert grid.lookup(0.2, 0.0) == 20.0
    assert grid.lookup(0.25, 0.0) == 25.0
    assert grid.lookup(0.4, 0.0) == 40.0


def test_rejects_invalid_inputs_and_out_of_bounds() -> None:
    with pytest.raises(ValueError):
        MagDeclinationGrid.from_sequence(0.0, 0.0, 1.0, 1.0, 1, 2, [1.0, 2.0])
    with pytest.raises(ValueError):
        MagDeclinationGrid.from_sequence(0.0, 0.0, 0.0, 1.0, 2, 2, [1.0, 2.0, 3.0, 4.0])
    grid = _sample_grid()
    with pytest.raises(ValueError):
        grid.lookup(39.9, 28.5)
    with pytest.raises(ValueError):
        grid.lookup(math.nan, 28.5)
