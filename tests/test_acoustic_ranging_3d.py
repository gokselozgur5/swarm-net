"""Unit tests for 3D acoustic ranging multilateration solver."""

import math
import pytest

from swarm_net.acoustic_ranging_3d import AnchorMeasurement3d, solve_position_3d


def _sample_anchors(target):
    positions = [(0.0, 0.0, 0.0), (10.0, 0.0, 0.0), (0.0, 10.0, 0.0), (0.0, 0.0, 10.0)]
    return [
        AnchorMeasurement3d(
            position=p,
            range_m=math.sqrt(sum((a - b) ** 2 for a, b in zip(p, target))),
        )
        for p in positions
    ]


def test_solve_position_3d_converges():
    target = (3.0, 4.0, 5.0)
    est = solve_position_3d(_sample_anchors(target), initial=(1.0, 1.0, 1.0))
    for got, exp in zip(est, target):
        assert abs(got - exp) < 1e-4


def test_insufficient_anchors_raises():
    with pytest.raises(ValueError):
        solve_position_3d(_sample_anchors((1.0, 1.0, 1.0))[:3])


def test_non_finite_input_raises():
    anchors = _sample_anchors((1.0, 1.0, 1.0))
    anchors[0] = AnchorMeasurement3d(position=(0.0, 0.0, 0.0), range_m=float("nan"))
    with pytest.raises(ValueError):
        solve_position_3d(anchors)


def test_non_finite_damping_raises():
    anchors = [
        AnchorMeasurement3d((0.0, 0.0, 0.0), 1.0),
        AnchorMeasurement3d((2.0, 0.0, 0.0), 1.0),
        AnchorMeasurement3d((1.0, 2.0, 0.0), 2.0),
        AnchorMeasurement3d((1.0, 0.0, 2.0), 2.0),
    ]
    est = solve_position_3d(anchors, initial=(0.0, 0.0, 0.0))
    assert est[0] == 1.0
    assert abs(est[1]) < 1e-12
    assert abs(est[2]) < 1e-12
    with pytest.raises(ValueError):
        solve_position_3d(anchors, initial=(0.0, 0.0, 0.0), damping=float("nan"))
