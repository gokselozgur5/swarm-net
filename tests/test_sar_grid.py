"""Unit tests for Search-and-Rescue (SAR) grid coverage planners."""

import pytest

from swarm_net.models import Vec3
from swarm_net.sar_grid import (
    SARConfig,
    path_length,
    plan_expanding_square,
    plan_lawnmower,
)


def test_lawnmower_boustrophedon_order() -> None:
    cfg = SARConfig(origin=Vec3(0.0, 0.0, 10.0), width=100.0, height=50.0, spacing=25.0)
    wps = plan_lawnmower(cfg)
    assert len(wps) == 6
    assert wps[0] == Vec3(0.0, 0.0, 10.0)
    assert wps[1] == Vec3(100.0, 0.0, 10.0)
    assert wps[2] == Vec3(100.0, 25.0, 10.0)
    assert wps[3] == Vec3(0.0, 25.0, 10.0)
    assert wps[4] == Vec3(0.0, 50.0, 10.0)
    assert wps[5] == Vec3(100.0, 50.0, 10.0)
    assert path_length(wps) == pytest.approx(350.0)


def test_lawnmower_rejects_row_count_inside_slop() -> None:
    origin = Vec3(0.0, 0.0, 0.0)
    wps = plan_lawnmower(
        SARConfig(origin=origin, width=1.0, height=1.9999999979999998, spacing=1.0)
    )
    assert len(wps) == 4

    with pytest.raises(ValueError, match="row count must match the spacing ratio"):
        plan_lawnmower(
            SARConfig(origin=origin, width=1.0, height=1.999999998, spacing=1.0)
        )

    assert (
        len(plan_lawnmower(SARConfig(origin=origin, width=1.0, height=2.0, spacing=1.0)))
        == 6
    )
    assert (
        len(plan_lawnmower(SARConfig(origin=origin, width=1.0, height=1.0, spacing=1.0)))
        == 4
    )
    assert (
        len(plan_lawnmower(SARConfig(origin=origin, width=1.0, height=0.5, spacing=1.0)))
        == 2
    )


def test_lawnmower_invalid_config() -> None:
    with pytest.raises(ValueError):
        SARConfig(origin=Vec3(0.0, 0.0, 0.0), width=0.0, height=10.0, spacing=5.0)


def test_lawnmower_preserves_top_edge_at_large_origin() -> None:
    origin_zero = SARConfig(
        origin=Vec3(0.0, 0.0, 10.0), width=100.0, height=22.0, spacing=2.2
    )
    large_origin = SARConfig(
        origin=Vec3(0.0, 4_500_000.0, 10.0), width=100.0, height=22.0, spacing=2.2
    )
    wps_zero = plan_lawnmower(origin_zero)
    wps_large = plan_lawnmower(large_origin)
    assert len(wps_zero) == 22
    assert len(wps_large) == len(wps_zero)
    assert wps_large[-1].y == pytest.approx(4_500_022.0)


def test_expanding_square_geometry() -> None:
    wps = plan_expanding_square(center=Vec3(0.0, 0.0, 20.0), spacing=10.0, rings=2)
    assert len(wps) == 5
    assert wps[0] == Vec3(0.0, 0.0, 20.0)
    assert wps[1] == Vec3(10.0, 0.0, 20.0)
    assert wps[2] == Vec3(10.0, 10.0, 20.0)
    assert wps[3] == Vec3(-10.0, 10.0, 20.0)
    assert wps[4] == Vec3(-10.0, -10.0, 20.0)
    assert path_length(wps) == pytest.approx(60.0)


def test_expanding_square_validation() -> None:
    with pytest.raises(ValueError):
        plan_expanding_square(center=Vec3(0.0, 0.0, 0.0), spacing=-1.0, rings=1)
    with pytest.raises(ValueError):
        plan_expanding_square(center=Vec3(0.0, 0.0, 0.0), spacing=5.0, rings=0)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_sar_config_rejects_non_finite_dimensions(bad: float) -> None:
    origin = Vec3(0.0, 0.0, 0.0)
    with pytest.raises(ValueError):
        SARConfig(origin=origin, width=bad, height=10.0, spacing=5.0)
    with pytest.raises(ValueError):
        SARConfig(origin=origin, width=10.0, height=bad, spacing=5.0)
    with pytest.raises(ValueError):
        SARConfig(origin=origin, width=10.0, height=10.0, spacing=bad)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_expanding_square_rejects_non_finite_spacing(bad: float) -> None:
    with pytest.raises(ValueError):
        plan_expanding_square(center=Vec3(0.0, 0.0, 0.0), spacing=bad, rings=1)


@pytest.mark.parametrize("bad", [float("nan"), float("inf"), float("-inf")])
def test_sar_config_rejects_non_finite_altitude(bad: float) -> None:
    with pytest.raises(ValueError):
        SARConfig(origin=Vec3(0.0, 0.0, 0.0), width=10.0, height=10.0, spacing=5.0, altitude=bad)


def test_path_length_reports_equal_segments() -> None:
    """Equal axis hops must total segment length times count."""
    hop01 = [Vec3(x, 0.0, 0.0) for x in (0.0, 0.1) * 5 + (0.0,)]
    assert path_length(hop01) == 1.0

    hop37 = [Vec3(x, 0.0, 0.0) for x in (0.0, 3.7) * 5 + (0.0,)]
    assert path_length(hop37) == 37.0

    assert path_length([Vec3(0.0, 0.0, 0.0), Vec3(0.1, 0.0, 0.0)]) == 0.1

    unequal = [
        Vec3(0.0, 0.0, 0.0),
        Vec3(0.1, 0.0, 0.0),
        Vec3(0.1 + 0.2, 0.0, 0.0),
    ]
    assert path_length(unequal) == 0.30000000000000004

    assert path_length([Vec3(0.0, 0.0, 0.0)]) == 0.0
    assert path_length([]) == 0.0
