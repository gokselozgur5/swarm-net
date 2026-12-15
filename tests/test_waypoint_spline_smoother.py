from dataclasses import replace
import math
import pytest

from swarm_net.waypoint_spline_smoother import (
    SmootherConfig,
    SplineMethod,
    smooth_waypoints,
)


def test_preserves_endpoints_2d_and_3d() -> None:
    path_2d = [(0.0, 0.0), (5.0, 5.0), (10.0, 0.0)]
    for method in (SplineMethod.CHAIKIN, SplineMethod.CATMULL_ROM):
        out = smooth_waypoints(path_2d, SmootherConfig(method=method))
        assert out[0] == (0.0, 0.0, 0.0)
        assert out[-1] == (10.0, 0.0, 0.0)
        assert len(out) > len(path_2d)

    path_3d = [(0.0, 0.0, 1.0), (4.0, 4.0, 3.0), (8.0, 0.0, 5.0)]
    out_3d = smooth_waypoints(path_3d, SmootherConfig(method=SplineMethod.CATMULL_ROM))
    assert out_3d[0] == path_3d[0]
    assert out_3d[-1] == path_3d[-1]


def test_handles_empty_short_and_invalid_inputs() -> None:
    assert smooth_waypoints([]) == []
    two = [(0.0, 0.0, 0.0), (1.0, 2.0, 3.0)]
    assert smooth_waypoints(two) == two
    with pytest.raises(ValueError):
        smooth_waypoints([(0.0, math.nan, 0.0)])
    with pytest.raises(ValueError):
        smooth_waypoints(two, SmootherConfig(max_turn_rad=0.0))


def test_reduces_sharp_turn_angle() -> None:
    sharp = [(0.0, 0.0, 0.0), (5.0, 0.0, 0.0), (0.0, 0.5, 0.0)]
    out = smooth_waypoints(sharp, SmootherConfig(iterations=3, max_turn_rad=0.5))
    assert out[0] == sharp[0]
    assert out[-1] == sharp[-1]
    assert len(out) > len(sharp)


def test_rejects_unbounded_iteration_counts() -> None:
    path = [(0.0, 0.0, 0.0), (1.0, 1.0, 0.0), (2.0, 0.0, 0.0)]
    with pytest.raises(ValueError, match="iterations"):
        smooth_waypoints(path, SmootherConfig(iterations=9))
    with pytest.raises(ValueError, match="subdivisions"):
        smooth_waypoints(
            path,
            SmootherConfig(method=SplineMethod.CATMULL_ROM, subdivisions=65),
        )


def test_rejects_chaikin_iteration_count_below_one() -> None:
    path = [(0.0, 0.0, 0.0), (0.0, 10.0, 0.0), (10.0, 10.0, 0.0)]
    two = smooth_waypoints(path, replace(SmootherConfig(), iterations=2))
    assert len(two) == 12
    assert two[1] == (0.0, 0.625, 0.0)
    one = smooth_waypoints(path, replace(SmootherConfig(), iterations=1))
    assert len(one) == 6
    assert one[1] == (0.0, 2.5, 0.0)
    for n in (0, -1):
        with pytest.raises(ValueError, match="iterations must be at least 1"):
            smooth_waypoints(path, replace(SmootherConfig(), iterations=n))


def test_rejects_catmull_rom_subdivision_count_below_two() -> None:
    path = [(0.0, 0.0, 0.0), (0.0, 10.0, 0.0), (10.0, 10.0, 0.0)]
    three = smooth_waypoints(
        path,
        SmootherConfig(method=SplineMethod.CATMULL_ROM, subdivisions=3),
    )
    assert len(three) == 7
    assert three[1] == (-0.3703703703703704, 2.962962962962963, 0.0)
    two = smooth_waypoints(
        path,
        SmootherConfig(method=SplineMethod.CATMULL_ROM, subdivisions=2),
    )
    assert len(two) == 5
    assert two[1] == (-0.625, 5.0, 0.0)
    for n in (1, 0, -1):
        with pytest.raises(ValueError, match="subdivisions must be at least 2"):
            smooth_waypoints(
                path,
                SmootherConfig(method=SplineMethod.CATMULL_ROM, subdivisions=n),
            )


def test_rejects_waypoint_leg_at_or_below_segment_length_floor() -> None:
    cfg = SmootherConfig(
        method=SplineMethod.CHAIKIN,
        iterations=1,
        max_turn_rad=math.pi / 4.0,
    )

    def run(dy: float) -> list:
        wps = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.0), (1.0, dy, 0.0), (1.0, dy, 1.0)]
        return smooth_waypoints(wps, cfg)

    assert tuple(run(0.0)) == (
        (0.0, 0.0, 0.0),
        (0.25, 0.0, 0.0),
        (0.75, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (1.0, 0.0, 0.0),
        (1.0, 0.0, 0.25),
        (1.0, 0.0, 0.75),
        (1.0, 0.0, 1.0),
    )
    with pytest.raises(ValueError, match="segment length must exceed 1e-9"):
        run(1.9999999999999947e-09)
    assert tuple(run(2.0000000000000034e-09)) == (
        (0.0, 0.0, 0.0),
        (0.25, 0.0, 0.0),
        (0.75, 0.0, 0.0),
        (0.880615234375, 6.743164062500011e-10, 0.0322265625),
        (0.9677734375, 1.3691406250000024e-09, 0.09765625),
        (1.0, 2.0000000000000034e-09, 0.25),
        (1.0, 2.0000000000000034e-09, 0.75),
        (1.0, 2.0000000000000034e-09, 1.0),
    )
    assert tuple(run(0.001)) == (
        (0.0, 0.0, 0.0),
        (0.25, 0.0, 0.0),
        (0.75, 0.0, 0.0),
        (0.880615234375, 0.00033715820312499995, 0.0322265625),
        (0.9677734375, 0.0006845703125, 0.09765625),
        (1.0, 0.001, 0.25),
        (1.0, 0.001, 0.75),
        (1.0, 0.001, 1.0),
    )
