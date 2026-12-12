"""Unit tests for 360-degree LaserScan sector binning and repulsive field."""

import math
import pytest

from swarm_net.lidar_avoid import (
    LaserScan,
    SectorBin,
    bin_sectors,
    compute_repulsive_field,
)


def test_bin_sectors_filters_invalid_and_picks_minimum() -> None:
    """Invalid/out-of-range readings are ignored; minimum per sector wins."""
    ranges = [
        math.inf, 0.05, math.nan,
        2.0, 5.0, 3.5,
        4.0, 1.5, 35.0,
        6.0, 4.0, 8.0,
    ]
    scan = LaserScan(ranges=ranges, range_min=0.1, range_max=30.0)
    sectors = bin_sectors(scan, num_sectors=4)
    assert len(sectors) == 4
    assert math.isinf(sectors[0].min_range)
    assert sectors[1].min_range == pytest.approx(2.0)
    assert sectors[2].min_range == pytest.approx(1.5)
    assert sectors[3].min_range == pytest.approx(4.0)


def test_bin_sectors_earlier_minimum_drives_repulsive_field() -> None:
    """An earlier minimum in a sector is not overwritten by a later reading."""
    ranges = [1.0, 5.0] + [math.inf] * 6
    sectors = bin_sectors(LaserScan(ranges=ranges), num_sectors=4)
    assert sectors[0].min_range == pytest.approx(1.0)
    force = compute_repulsive_field(sectors, influence_radius=3.0, gain=1.0)
    expected = -(1.0 - 1.0 / 3.0) * math.cos(math.pi / 4.0)
    assert force.x == pytest.approx(expected)
    assert force.y == pytest.approx(expected)
    assert force.z == 0.0


def test_repulsive_field_pushes_away_from_front_obstacle() -> None:
    """An obstacle at angle 0 produces a negative-X repulsive force."""
    scan = LaserScan(ranges=[1.0, 10.0, 10.0, 10.0])
    sectors = bin_sectors(scan, num_sectors=4)
    force = compute_repulsive_field(sectors, influence_radius=3.0, gain=1.0)
    assert force.x < 0.0
    assert force.z == 0.0


def test_repulsive_field_zero_when_clear() -> None:
    """Asymmetric obstacle beyond influence_radius produces exact zero force."""
    scan = LaserScan(ranges=[5.0] + [math.inf] * 7)
    sectors = bin_sectors(scan, num_sectors=8)
    force = compute_repulsive_field(sectors, influence_radius=3.0, gain=1.0)
    assert (force.x, force.y, force.z) == (0.0, 0.0, 0.0)


def test_repulsive_field_pushes_away_just_inside_influence_radius() -> None:
    """An asymmetric obstacle just inside influence_radius pushes away."""
    scan = LaserScan(ranges=[2.9] + [math.inf] * 7)
    sectors = bin_sectors(scan, num_sectors=8)
    force = compute_repulsive_field(sectors, influence_radius=3.0, gain=1.0)
    assert force.x < 0.0
    assert force.y < 0.0
    assert force.z == 0.0


def test_range_min_must_be_finite() -> None:
    """A non-finite range_min is rejected; a finite floor still drops short returns."""
    with pytest.raises(ValueError, match="range_min must be finite"):
        LaserScan(ranges=[0.05], range_min=float("nan"), range_max=30.0)
    scan = LaserScan(ranges=[1.0], range_min=0.1)
    assert scan.range_min == 0.1
    short = LaserScan(ranges=[0.05], range_min=0.1, range_max=30.0)
    sectors = bin_sectors(short, num_sectors=4)
    assert len(sectors) == 4
    assert all(math.isinf(sector.min_range) for sector in sectors)


def test_range_max_must_be_finite() -> None:
    """A non-finite range_max is rejected; a finite ceiling still drops far returns."""
    with pytest.raises(ValueError, match="range_max must be finite"):
        LaserScan(ranges=[100.0], range_min=0.1, range_max=float("nan"))
    scan = LaserScan(ranges=[1.0], range_max=30.0)
    assert scan.range_max == 30.0
    far = LaserScan(ranges=[100.0], range_min=0.1, range_max=30.0)
    sectors = bin_sectors(far, num_sectors=4)
    assert len(sectors) == 4
    assert all(math.isinf(sector.min_range) for sector in sectors)


def test_influence_radius_must_be_finite() -> None:
    """A non-finite influence_radius is rejected; a finite radius still gates range."""
    outside = compute_repulsive_field(
        [SectorBin(0, 0.0, 10.0)], influence_radius=3.0, gain=1.0
    )
    assert (outside.x, outside.y, outside.z) == (0.0, 0.0, 0.0)
    inside = compute_repulsive_field(
        [SectorBin(0, 0.0, 1.0)], influence_radius=3.0, gain=1.0
    )
    assert inside.x == -0.6666666666666667
    assert (inside.y, inside.z) == (0.0, 0.0)
    with pytest.raises(ValueError, match="influence_radius must be finite"):
        compute_repulsive_field(
            [SectorBin(0, 0.0, 10.0)],
            influence_radius=float("nan"),
            gain=1.0,
        )


def test_gain_must_be_finite() -> None:
    """A non-finite gain is rejected; gain 0 and gain 1 keep the measured force."""
    zero = compute_repulsive_field(
        [SectorBin(0, 0.0, 1.0)], influence_radius=3.0, gain=0.0
    )
    assert (zero.x, zero.y, zero.z) == (0.0, 0.0, 0.0)
    one = compute_repulsive_field(
        [SectorBin(0, 0.0, 1.0)], influence_radius=3.0, gain=1.0
    )
    assert one.x == -0.6666666666666667
    assert (one.y, one.z) == (0.0, 0.0)
    with pytest.raises(ValueError, match="gain must be finite"):
        compute_repulsive_field(
            [SectorBin(0, 0.0, 1.0)],
            influence_radius=3.0,
            gain=float("nan"),
        )


def test_min_range_below_force_floor_is_rejected() -> None:
    """A range below 1e-6 is rejected; the floor and a unit range stay measured."""
    nominal = compute_repulsive_field([SectorBin(0, 0.0, 1.0)], 3.0, 1.0)
    assert nominal.x == pytest.approx(-0.6666666666666667)
    for min_range in (1e-12, 0.0, -1.0):
        with pytest.raises(ValueError, match="min_range must be at least 1e-6"):
            compute_repulsive_field([SectorBin(0, 0.0, min_range)], 3.0, 1.0)
    floor = compute_repulsive_field([SectorBin(0, 0.0, 1e-6)], 3.0, 1.0)
    assert floor.x == pytest.approx(-9.999996666666666e+17)


def test_invalid_parameters_raise() -> None:
    """Invalid scan or binning parameters raise ValueError."""
    with pytest.raises(ValueError):
        LaserScan(ranges=[1.0], range_min=0.0)
    with pytest.raises(ValueError):
        bin_sectors(LaserScan(ranges=[1.0]), num_sectors=0)
    with pytest.raises(ValueError):
        compute_repulsive_field([], influence_radius=-1.0)
