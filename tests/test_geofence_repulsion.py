import math
import pytest

from swarm_net.geofence_repulsion import (
    Box2DFence,
    CylinderFence,
    RepulsionConfig,
    _clamp_vec,
    compute_repulsion,
)


def _cfg() -> RepulsionConfig:
    return RepulsionConfig(margin_m=10.0, gain=4.0, max_speed=3.0)


def test_cylinder_interior_and_boundary() -> None:
    fence = CylinderFence(cx=0.0, cy=0.0, radius_m=50.0)
    assert compute_repulsion(10.0, 0.0, fence, _cfg()) == (0.0, 0.0)
    vx, vy = compute_repulsion(45.0, 0.0, fence, _cfg())
    assert vx == pytest.approx(-2.0)
    assert vy == pytest.approx(0.0)


def test_box_boundary_and_clamp() -> None:
    fence = Box2DFence(min_x=0.0, max_x=100.0, min_y=0.0, max_y=100.0)
    assert compute_repulsion(50.0, 50.0, fence, _cfg()) == (0.0, 0.0)
    vx, vy = compute_repulsion(95.0, 95.0, fence, _cfg())
    assert vx < 0.0 and vy < 0.0
    assert math.hypot(vx, vy) <= 3.0 + 1e-9


def test_clamp_vec_rejects_non_finite_max_speed() -> None:
    assert _clamp_vec(3, 0, 2) == (2.0, 0.0)
    assert _clamp_vec(1, 0, 2) == (1, 0)
    assert _clamp_vec(3, 0, 0) == (0.0, 0.0)
    with pytest.raises(ValueError, match="max_speed must be finite"):
        _clamp_vec(3, 0, float("nan"))


def test_non_finite_and_zero_margin_guards() -> None:
    fence = CylinderFence(cx=0.0, cy=0.0, radius_m=50.0)
    assert compute_repulsion(float("nan"), 0.0, fence, _cfg()) == (0.0, 0.0)
    bad_cfg = RepulsionConfig(margin_m=0.0, gain=4.0, max_speed=3.0)
    assert compute_repulsion(45.0, 0.0, fence, bad_cfg) == (0.0, 0.0)
