"""Deterministic invariant and boundary tests for UWB ranging."""

import math
import pytest

from swarm_net.models import Vec3
from swarm_net.uwb_ranging import trilaterate_3d


def _make_anchors(target: Vec3, anchor_positions: list[Vec3]) -> list[tuple[Vec3, float]]:
    return [(pos, target.distance_to(pos)) for pos in anchor_positions]


def test_noiseless_3d_multilateration_exact_recovery():
    """Exact noiseless distances from 4 non-coplanar anchors recover target."""
    target = Vec3(3.5, -2.25, 4.75)
    positions = [
        Vec3(0.0, 0.0, 0.0),
        Vec3(10.0, 0.0, 0.0),
        Vec3(0.0, 10.0, 0.0),
        Vec3(0.0, 0.0, 10.0),
    ]
    res = trilaterate_3d(_make_anchors(target, positions))
    assert res is not None
    assert res.anchors_used == 4
    assert res.residual_m < 1e-9
    assert res.position.distance_to(target) < 1e-9


def test_trilaterate_3d_translation_invariance():
    """Shifting all anchors and target by a constant vector preserves solution."""
    target = Vec3(1.2, 3.4, -0.5)
    positions = [
        Vec3(0.0, 0.0, 0.0),
        Vec3(8.0, 1.0, 0.0),
        Vec3(1.0, 8.0, 0.0),
        Vec3(0.0, 0.0, 8.0),
    ]
    shift = Vec3(120.0, -45.0, 30.0)
    shifted_positions = [Vec3(p.x + shift.x, p.y + shift.y, p.z + shift.z) for p in positions]
    shifted_target = Vec3(target.x + shift.x, target.y + shift.y, target.z + shift.z)

    res_orig = trilaterate_3d(_make_anchors(target, positions))
    res_shift = trilaterate_3d(_make_anchors(shifted_target, shifted_positions))
    assert res_orig is not None and res_shift is not None
    assert res_shift.position.distance_to(shifted_target) < 1e-9
    assert abs(res_shift.position.x - (res_orig.position.x + shift.x)) < 1e-9


def test_collinear_anchors_return_none():
    """Collinear anchors yield a singular matrix and return None."""
    target = Vec3(2.0, 2.0, 2.0)
    collinear = [
        Vec3(0.0, 0.0, 0.0),
        Vec3(2.0, 0.0, 0.0),
        Vec3(5.0, 0.0, 0.0),
        Vec3(9.0, 0.0, 0.0),
    ]
    assert trilaterate_3d(_make_anchors(target, collinear)) is None


@pytest.mark.parametrize("bad_dist", [-0.1, math.nan, math.inf, -math.inf])
def test_trilaterate_rejects_negative_and_non_finite_ranges(bad_dist):
    """Negative, NaN, or infinite distances are rejected with None."""
    anchors = [
        (Vec3(0.0, 0.0, 0.0), 1.0),
        (Vec3(5.0, 0.0, 0.0), 1.0),
        (Vec3(0.0, 5.0, 0.0), 1.0),
        (Vec3(0.0, 0.0, 5.0), bad_dist),
    ]
    assert trilaterate_3d(anchors) is None


@pytest.mark.parametrize("bad_coord", [math.nan, math.inf, -math.inf])
def test_trilaterate_rejects_non_finite_anchor_coords(bad_coord):
    """Non-finite anchor coordinates are rejected with None."""
    anchors = [
        (Vec3(0.0, 0.0, 0.0), 1.0),
        (Vec3(5.0, 0.0, 0.0), 1.0),
        (Vec3(0.0, 5.0, 0.0), 1.0),
        (Vec3(0.0, 0.0, bad_coord), 1.0),
    ]
    assert trilaterate_3d(anchors) is None
