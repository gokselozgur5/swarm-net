import math
import pytest

from swarm_net.convex_hull_2d import Point2D, convex_hull_2d


def test_rejects_empty_and_non_finite():
    with pytest.raises(ValueError, match="empty"):
        convex_hull_2d([])
    with pytest.raises(ValueError, match="finite"):
        convex_hull_2d([Point2D(math.nan, 0.0)])
    with pytest.raises(ValueError, match="finite"):
        convex_hull_2d([Point2D(0.0, math.inf)])


def test_degenerate_inputs():
    single = convex_hull_2d([Point2D(1.0, 2.0)])
    assert single.vertices == [Point2D(1.0, 2.0)]
    assert single.area == 0.0
    assert single.perimeter == 0.0

    two = convex_hull_2d([Point2D(0.0, 0.0), Point2D(3.0, 4.0)])
    assert two.vertices == [Point2D(0.0, 0.0), Point2D(3.0, 4.0)]
    assert two.area == 0.0
    assert math.isclose(two.perimeter, 10.0)

    collinear = convex_hull_2d([Point2D(0.0, 0.0), Point2D(1.0, 1.0), Point2D(2.0, 2.0)])
    assert collinear.vertices == [Point2D(0.0, 0.0), Point2D(2.0, 2.0)]
    assert collinear.area == 0.0


def test_square_with_interior_and_duplicates():
    pts = [
        Point2D(0.0, 0.0),
        Point2D(2.0, 0.0),
        Point2D(2.0, 2.0),
        Point2D(0.0, 2.0),
        Point2D(1.0, 1.0),
        Point2D(0.5, 1.5),
        Point2D(0.0, 0.0),
    ]
    res = convex_hull_2d(pts)
    assert res.vertices == [
        Point2D(0.0, 0.0),
        Point2D(2.0, 0.0),
        Point2D(2.0, 2.0),
        Point2D(0.0, 2.0),
    ]
    assert math.isclose(res.area, 4.0)
    assert math.isclose(res.perimeter, 8.0)
