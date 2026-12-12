import math
import pytest

from swarm_net.rdp_path_simplifier import (
    RdpWaypoint,
    point_to_segment_distance_3d,
    simplify_rdp_3d,
)


def test_rejects_negative_and_non_finite_inputs() -> None:
    valid = [RdpWaypoint(0.0, 0.0, 0.0)]
    with pytest.raises(ValueError, match="non-negative"):
        simplify_rdp_3d(valid, -0.5)
    with pytest.raises(ValueError, match="finite"):
        simplify_rdp_3d(valid, math.nan)
    bad = [RdpWaypoint(0.0, 0.0, 0.0), RdpWaypoint(1.0, math.inf, 0.0)]
    with pytest.raises(ValueError, match="non-finite"):
        simplify_rdp_3d(bad, 0.5)


def test_handles_empty_single_and_two_points() -> None:
    assert simplify_rdp_3d([], 1.0) == []
    one = [RdpWaypoint(1.0, 2.0, 3.0)]
    assert simplify_rdp_3d(one, 1.0) == one
    two = [one[0], RdpWaypoint(4.0, 5.0, 6.0)]
    assert simplify_rdp_3d(two, 1.0) == two


def test_simplifies_collinear_3d_line() -> None:
    pts = [RdpWaypoint(float(i), float(i), float(i)) for i in range(4)]
    assert simplify_rdp_3d(pts, 0.01) == [pts[0], pts[-1]]


def test_preserves_sharp_3d_peak_above_epsilon() -> None:
    pts = [
        RdpWaypoint(0.0, 0.0, 0.0),
        RdpWaypoint(5.0, 0.0, 2.5),
        RdpWaypoint(10.0, 0.0, 0.0),
    ]
    assert simplify_rdp_3d(pts, 1.0) == pts
    assert simplify_rdp_3d(pts, 3.0) == [pts[0], pts[-1]]


def test_point_to_segment_distance_3d_degenerate_segment() -> None:
    pt = RdpWaypoint(3.0, 4.0, 0.0)
    origin = RdpWaypoint(0.0, 0.0, 0.0)
    assert math.isclose(point_to_segment_distance_3d(pt, origin, origin), 5.0)


def test_short_segment_distance_uses_closer_end() -> None:
    start = RdpWaypoint(0.0, 0.0, 0.0)
    end = RdpWaypoint(2e-8, 0.0, 0.0)
    point = RdpWaypoint(1.0, 0.0, 0.0)
    dist = point_to_segment_distance_3d(point, start, end)
    assert dist == pytest.approx(1.0 - 2e-8, abs=1e-12)
    kept = simplify_rdp_3d([start, point, end], 0.99999999)
    assert len(kept) == 2
