import math
import pytest

from swarm_net.corridor_crosstrack_err import (
    CorridorConfig,
    CrossTrackResult,
    Point3D,
    evaluate_corridor,
)

CFG = CorridorConfig(max_horizontal_m=10.0, max_vertical_m=5.0)


def test_on_track_center_has_zero_cte() -> None:
    a = Point3D(0.0, 0.0, 10.0)
    b = Point3D(100.0, 0.0, 10.0)
    res = evaluate_corridor(Point3D(50.0, 0.0, 10.0), a, b, CFG)
    assert res.along_track_ratio == pytest.approx(0.5)
    assert res.horizontal_cte_m == pytest.approx(0.0)
    assert res.vertical_cte_m == pytest.approx(0.0)
    assert res.breach is False


def test_signed_left_right_and_vertical_breach() -> None:
    a = Point3D(0.0, 0.0, 0.0)
    b = Point3D(100.0, 0.0, 0.0)
    left = evaluate_corridor(Point3D(25.0, 12.0, -2.0), a, b, CFG)
    assert left.horizontal_cte_m == pytest.approx(12.0)
    assert left.vertical_cte_m == pytest.approx(-2.0)
    assert left.breach is True

    right = evaluate_corridor(Point3D(25.0, -4.0, 6.0), a, b, CFG)
    assert right.horizontal_cte_m == pytest.approx(-4.0)
    assert right.vertical_cte_m == pytest.approx(6.0)
    assert right.breach is True


def test_clamps_beyond_endpoints_and_rejects_invalid_inputs() -> None:
    a = Point3D(0.0, 0.0, 0.0)
    b = Point3D(10.0, 0.0, 0.0)
    past = evaluate_corridor(Point3D(15.0, 0.0, 0.0), a, b, CFG)
    assert past.along_track_ratio == pytest.approx(1.0)

    with pytest.raises(ValueError, match="non-zero"):
        evaluate_corridor(a, a, a, CFG)
    with pytest.raises(ValueError, match="finite"):
        evaluate_corridor(Point3D(math.nan, 0.0, 0.0), a, b, CFG)
    with pytest.raises(ValueError, match="positive"):
        evaluate_corridor(a, a, b, CorridorConfig(0.0, 5.0))


def test_rejects_horizontal_span_at_or_below_1e_12() -> None:
    cfg = CorridorConfig(10, 10)
    pos = Point3D(1, 0, 5)
    a = Point3D(0, 0, 0)

    vertical = evaluate_corridor(pos, a, Point3D(0.0, 0, 10), cfg)
    assert vertical == CrossTrackResult(
        along_track_ratio=0.5,
        horizontal_cte_m=1.0,
        vertical_cte_m=0.0,
        breach=False,
    )

    with pytest.raises(ValueError, match="horizontal span must exceed 1e-12"):
        evaluate_corridor(pos, a, Point3D(1e-12, 0, 10), cfg)

    just_above = evaluate_corridor(pos, a, Point3D(1.000001e-12, 0, 10), cfg)
    assert just_above == CrossTrackResult(
        along_track_ratio=0.50000000000001,
        horizontal_cte_m=0.0,
        vertical_cte_m=-9.947598300641403e-14,
        breach=False,
    )
