"""Unit tests for 3D pairwise ORCA velocity clamping."""

from dataclasses import replace
import math
import unittest

import pytest

from swarm_net.models import Vec3
from swarm_net.orca import (
    OrcaConfig,
    _clamp_speed,
    _compute_orca_plane,
    clamp_velocity_3d,
    resolve_swarm_velocities,
)


class TestOrca(unittest.TestCase):
    def test_speed_limit_enforced(self) -> None:
        cfg = OrcaConfig(max_speed=5.0)
        v = clamp_velocity_3d(
            Vec3(0.0, 0.0, 0.0),
            Vec3(0.0, 0.0, 0.0),
            Vec3(10.0, 0.0, 0.0),
            [],
            cfg,
        )
        self.assertAlmostEqual(math.sqrt(v.x**2 + v.y**2 + v.z**2), 5.0, places=5)

    def test_overlap_pushes_apart(self) -> None:
        cfg = OrcaConfig(agent_radius=2.0, max_speed=10.0)
        v = clamp_velocity_3d(
            Vec3(0.0, 0.0, 0.0),
            Vec3(1.0, 0.0, 0.0),
            Vec3(1.0, 0.0, 0.0),
            [(Vec3(1.0, 0.0, 0.0), Vec3(-1.0, 0.0, 0.0))],
            cfg,
        )
        self.assertLess(v.x, 0.0)

    def test_3d_vertical_avoidance(self) -> None:
        cfg = OrcaConfig(agent_radius=2.0, max_speed=10.0)
        v = clamp_velocity_3d(
            Vec3(0.0, 0.0, 0.0),
            Vec3(0.0, 0.0, 1.0),
            Vec3(0.0, 0.0, 1.0),
            [(Vec3(0.0, 0.0, 1.0), Vec3(0.0, 0.0, -1.0))],
            cfg,
        )
        self.assertLess(v.z, 0.0)

    def test_resolve_swarm_velocities_keys(self) -> None:
        positions = {"d1": Vec3(0.0, 0.0, 0.0), "d2": Vec3(1.5, 0.0, 0.0)}
        velocities = {"d1": Vec3(2.0, 0.0, 0.0), "d2": Vec3(-2.0, 0.0, 0.0)}
        preferred = {"d1": Vec3(2.0, 0.0, 0.0), "d2": Vec3(-2.0, 0.0, 0.0)}
        resolved = resolve_swarm_velocities(positions, velocities, preferred)
        self.assertEqual(set(resolved.keys()), {"d1", "d2"})
        self.assertLess(resolved["d1"].x, preferred["d1"].x)
        self.assertGreater(resolved["d2"].x, preferred["d2"].x)

    def test_head_on_cone_avoids_and_does_not_accelerate(self) -> None:
        cfg = OrcaConfig()
        v40 = clamp_velocity_3d(
            Vec3(0.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0),
            [(Vec3(40.0, 0.0, 0.0), Vec3(-10.0, 0.0, 0.0))], cfg,
        )
        self.assertNotAlmostEqual(v40.x, 10.0, places=3)
        for dist in (60.0, 58.5, 57.5):
            v = clamp_velocity_3d(
                Vec3(0.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0),
                [(Vec3(dist, 0.0, 0.0), Vec3(-10.0, 0.0, 0.0))], cfg,
            )
            self.assertLessEqual(v.x, 10.0 + 1e-6)
        v_stat = clamp_velocity_3d(
            Vec3(0.0, 0.0, 0.0), Vec3(6.0, 1.5, 0.0), Vec3(6.0, 1.5, 0.0),
            [(Vec3(10.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0))], cfg,
        )
        self.assertGreater(math.hypot(v_stat.x - 6.0, v_stat.y - 1.5), 1e-3)
        v_ov = clamp_velocity_3d(
            Vec3(0.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0), Vec3(10.0, 0.0, 0.0),
            [(Vec3(2.9, 0.0, 0.0), Vec3(-10.0, 0.0, 0.0))], cfg,
        )
        self.assertLessEqual(v_ov.x, 0.0)

    def test_closed_loop_head_on_and_offset_separation(self) -> None:
        cfg = OrcaConfig()
        min_sep = 2.0 * cfg.agent_radius
        for y_off, speed in ((0.0, 10.0), (0.5, 6.0)):
            pos = {"a": Vec3(0.0, 0.0, 0.0), "b": Vec3(60.0, y_off, 0.0)}
            vel = {"a": Vec3(speed, 0.0, 0.0), "b": Vec3(-speed, 0.0, 0.0)}
            pref = dict(vel)
            dt = 0.05
            for _ in range(200):
                vel = resolve_swarm_velocities(pos, vel, pref, cfg)
                pos = {
                    k: Vec3(p.x + vel[k].x * dt, p.y + vel[k].y * dt, p.z + vel[k].z * dt)
                    for k, p in pos.items()
                }
                dist = math.dist((pos["a"].x, pos["a"].y, pos["a"].z), (pos["b"].x, pos["b"].y, pos["b"].z))
                self.assertGreaterEqual(dist, min_sep - 1e-3)

    def test_clamp_speed_finite_results_and_rejects_nan(self) -> None:
        self.assertEqual(
            _clamp_speed(Vec3(3, 0, 0), 2.0), Vec3(x=2.0, y=0.0, z=0.0)
        )
        self.assertEqual(_clamp_speed(Vec3(1, 0, 0), 2.0), Vec3(x=1, y=0, z=0))
        self.assertEqual(
            _clamp_speed(Vec3(3, 0, 0), 0.0), Vec3(x=0.0, y=0.0, z=0.0)
        )
        with self.assertRaises(ValueError):
            _clamp_speed(Vec3(3, 0, 0), float("nan"))

    def test_negative_max_speed_clamps_to_zero(self) -> None:
        cfg = OrcaConfig(max_speed=-5.0)
        res = clamp_velocity_3d(Vec3(0.0, 0.0, 0.0), Vec3(1.0, 0.0, 0.0), Vec3(4.0, 3.0, 0.0), [], cfg)
        self.assertEqual(res, Vec3(0.0, 0.0, 0.0))


def test_non_finite_agent_radius_raises_and_default_avoids() -> None:
    pos = Vec3(0.0, 0.0, 0.0)
    vel = Vec3(1.0, 0.0, 0.0)
    pref = Vec3(1.0, 0.0, 0.0)
    neighbors = [(Vec3(2.0, 0.0, 0.0), Vec3(-1.0, 0.0, 0.0))]
    default = clamp_velocity_3d(pos, vel, pref, neighbors, OrcaConfig())
    assert default.x == -0.5
    assert default.y == 0.0
    assert default.z == 0.0
    with pytest.raises(ValueError):
        clamp_velocity_3d(
            pos, vel, pref, neighbors, OrcaConfig(agent_radius=float("nan"))
        )


def test_non_finite_time_horizon_raises_and_default_avoids() -> None:
    pos = Vec3(0.0, 0.0, 0.0)
    vel = Vec3(1.0, 0.0, 0.0)
    pref = Vec3(1.0, 0.0, 0.0)
    neighbors = [(Vec3(6.0, 0.0, 0.0), Vec3(0.0, 0.0, 0.0))]
    default = clamp_velocity_3d(pos, vel, pref, neighbors, OrcaConfig())
    assert default.x == 1.0
    assert default.y == 0.0
    assert default.z == 0.0
    with pytest.raises(ValueError):
        clamp_velocity_3d(
            pos, vel, pref, neighbors, OrcaConfig(time_horizon=float("nan"))
        )


def test_time_horizon_below_tau_floor_raises() -> None:
    neighbors = [(Vec3(5, 0, 0), Vec3(0, 0, 0))]
    pos = Vec3(0, 0, 0)
    vel = Vec3(1, 0, 0)
    pref = Vec3(1, 0, 0)
    result = clamp_velocity_3d(
        pos, vel, pref, neighbors, replace(OrcaConfig(), time_horizon=3.0)
    )
    assert result.x == pytest.approx(0.8333333333333333)
    for horizon in (1e-12, 0.0, -1.0):
        with pytest.raises(ValueError, match="time_horizon must be at least 1e-6"):
            clamp_velocity_3d(
                pos,
                vel,
                pref,
                neighbors,
                replace(OrcaConfig(), time_horizon=horizon),
            )
    at_floor = clamp_velocity_3d(
        pos, vel, pref, neighbors, replace(OrcaConfig(), time_horizon=1e-6)
    )
    assert at_floor.x == 1.0


def test_non_finite_responsibility_raises_and_default_avoids() -> None:
    pos = Vec3(0.0, 0.0, 0.0)
    vel = Vec3(1.0, 0.0, 0.0)
    pref = Vec3(1.0, 0.0, 0.0)
    neighbors = [(Vec3(2.0, 0.0, 0.0), Vec3(-1.0, 0.0, 0.0))]
    default = clamp_velocity_3d(pos, vel, pref, neighbors, OrcaConfig())
    assert default.x == -0.5
    assert default.y == 0.0
    assert default.z == 0.0
    with pytest.raises(ValueError):
        clamp_velocity_3d(
            pos, vel, pref, neighbors, OrcaConfig(responsibility=float("nan"))
        )


def test_separation_at_or_below_1e_9_raises() -> None:
    z = Vec3(0.0, 0.0, 0.0)
    cfg = OrcaConfig()

    def plane(d: float):
        return _compute_orca_plane(z, z, Vec3(0.0, d, 0.0), z, cfg)

    coincident = plane(0.0)
    assert coincident.normal.x == 1.0
    assert coincident.normal.y == 0.0
    assert coincident.normal.z == 0.0
    assert coincident.point.x == 1.5
    assert coincident.point.y == 0.0
    assert coincident.point.z == 0.0

    with pytest.raises(ValueError, match="separation must exceed 1e-9"):
        plane(1e-9)

    just_above = plane(1.000001e-9)
    assert just_above.normal.x == -0.0
    assert just_above.normal.y == -1.0
    assert just_above.normal.z == -0.0
    assert just_above.point.x == 0.0
    assert just_above.point.y == -1.4999999994999995
    assert just_above.point.z == 0.0

    farther = plane(1e-8)
    assert farther.normal.x == -0.0
    assert farther.normal.y == -1.0
    assert farther.normal.z == -0.0
    assert farther.point.x == 0.0
    assert farther.point.y == -1.499999995
    assert farther.point.z == 0.0


def test_w_length_at_or_below_1e_9_raises() -> None:
    cfg = OrcaConfig()

    def plane(eps: float):
        return _compute_orca_plane(
            Vec3(0.0, 0.0, 0.0),
            Vec3(10.0 / 3.0 - eps, 0.0, 0.0),
            Vec3(10.0, 0.0, 0.0),
            Vec3(0.0, 0.0, 0.0),
            cfg,
        )

    with pytest.raises(ValueError, match="w length must exceed 1e-9"):
        plane(1e-9)

    just_above = plane(1.000001e-9)
    assert just_above.point.x == 2.833333332833333
    assert just_above.point.y == 0.0
    assert just_above.point.z == 0.0
    assert just_above.normal.x == -1.0
    assert just_above.normal.y == 0.0
    assert just_above.normal.z == 0.0

    farther = plane(1e-8)
    assert farther.point.x == 2.8333333283333335
    assert farther.point.y == 0.0
    assert farther.point.z == 0.0
    assert farther.normal.x == -1.0
    assert farther.normal.y == 0.0
    assert farther.normal.z == 0.0


if __name__ == "__main__":
    unittest.main()
