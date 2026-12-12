"""Unit tests for 3D AABB slab-method raycast solver."""

import math
import pytest
from swarm_net.aabb_3d_raycast import Aabb3d, Ray3d, raycast_aabb_3d


def test_validation_guards() -> None:
    with pytest.raises(ValueError):
        Aabb3d((1.0, 0.0, 0.0), (0.0, 1.0, 1.0))
    with pytest.raises(ValueError):
        Aabb3d((math.nan, 0.0, 0.0), (1.0, 1.0, 1.0))
    with pytest.raises(ValueError):
        Ray3d((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    with pytest.raises(ValueError):
        Ray3d((math.inf, 0.0, 0.0), (1.0, 0.0, 0.0))


def test_raycast_hit_and_normal() -> None:
    aabb = Aabb3d((1.0, -1.0, -1.0), (3.0, 1.0, 1.0))
    ray = Ray3d((0.0, 0.0, 0.0), (1.0, 0.0, 0.0))
    hit = raycast_aabb_3d(ray, aabb)
    assert hit is not None
    assert math.isclose(hit.t_near, 1.0)
    assert math.isclose(hit.t_far, 3.0)
    assert hit.hit_point == (1.0, 0.0, 0.0)
    assert hit.normal == (-1.0, 0.0, 0.0)


def test_raycast_miss_and_inside() -> None:
    aabb = Aabb3d((-1.0, -1.0, -1.0), (1.0, 1.0, 1.0))
    assert raycast_aabb_3d(Ray3d((0.0, 2.0, 0.0), (1.0, 0.0, 0.0)), aabb) is None
    assert raycast_aabb_3d(Ray3d((2.0, 0.0, 0.0), (1.0, 0.0, 0.0)), aabb) is None

    hit = raycast_aabb_3d(Ray3d((0.0, 0.0, 0.0), (0.0, 1.0, 0.0)), aabb)
    assert hit is not None
    assert math.isclose(hit.t_near, 0.0)
    assert math.isclose(hit.t_far, 1.0)
    assert hit.normal == (0.0, 0.0, 0.0)


def test_tiny_direction_component_still_hits() -> None:
    aabb = Aabb3d((0.0, 0.0, 0.0), (1.0, 1.0, 1.0))
    ray = Ray3d((-1e-16, 0.5, -0.5), (5e-16, 0.0, 1.0))
    hit = raycast_aabb_3d(ray, aabb)
    assert hit is not None
    assert hit.t_near == pytest.approx(0.5, abs=1e-12)
