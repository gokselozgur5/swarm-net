"""Tests for Lloyd Voronoi centroidal coverage control."""
import math
import pytest

from swarm_net.voronoi_cov import VoronoiCoverage


def test_invalid_params() -> None:
    with pytest.raises(ValueError):
        VoronoiCoverage(0.0, 10.0)
    with pytest.raises(ValueError):
        VoronoiCoverage(10.0, 10.0, resolution=1)
    vc = VoronoiCoverage(10.0, 10.0)
    with pytest.raises(ValueError):
        vc.step([(1.0, 1.0)], gain=0.0)


def test_empty_positions() -> None:
    vc = VoronoiCoverage(10.0, 10.0, resolution=10)
    assert vc.centroids([]) == []
    assert math.isinf(vc.coverage_cost([]))


def test_single_agent_converges_to_center() -> None:
    vc = VoronoiCoverage(10.0, 10.0, resolution=20)
    pos = [(1.0, 1.0)]
    for _ in range(5):
        pos = vc.step(pos, gain=1.0)
    assert abs(pos[0][0] - 5.0) < 1e-6
    assert abs(pos[0][1] - 5.0) < 1e-6


def test_lloyd_reduces_coverage_cost() -> None:
    vc = VoronoiCoverage(10.0, 10.0, resolution=20)
    pos = [(0.5, 0.5), (1.0, 1.0), (1.5, 1.5), (2.0, 2.0)]
    c0 = vc.coverage_cost(pos)
    for _ in range(10):
        pos = vc.step(pos, gain=0.8)
    c1 = vc.coverage_cost(pos)
    assert c1 < c0


def test_shadowed_outside_agent_joins_coverage() -> None:
    vc = VoronoiCoverage(100.0, 100.0, resolution=20)
    pos = [(-50.0, 50.0), (-60.0, 50.0)]
    for _ in range(200):
        pos = vc.step(pos, gain=0.5)
    assert all(0.0 <= x <= 100.0 and 0.0 <= y <= 100.0 for x, y in pos)
    assert vc.coverage_cost(pos) < 1200.0


def test_nan_agent_at_index_zero_does_not_freeze_finite_agents() -> None:
    vc = VoronoiCoverage(100.0, 100.0, resolution=20)
    pos = [(math.nan, math.nan), (10.0, 10.0), (90.0, 90.0)]
    for _ in range(20):
        pos = vc.step(pos, gain=0.5)
    assert pos[1] != (10.0, 10.0)
    assert pos[2] != (90.0, 90.0)
    assert abs(pos[1][0] - 34.17) < 0.5
    assert abs(pos[2][0] - 67.5) < 0.5


@pytest.mark.parametrize(
    ("width", "height"),
    [
        (math.nan, 10.0),
        (10.0, math.nan),
        (math.inf, 10.0),
        (10.0, math.inf),
    ],
)
def test_non_finite_bounds_raise_value_error(width: float, height: float) -> None:
    with pytest.raises(ValueError):
        VoronoiCoverage(width, height)
