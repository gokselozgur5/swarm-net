"""Unit tests for 3-axis gimbal stabilization and ENU target lock."""

import math
import pytest

from swarm_net.gimbal_stabilizer import (
    BodyAttitude,
    GimbalAngles,
    GimbalLimits,
    GimbalStabilizer,
    apply_slew_and_limits,
    body_to_world_pointing,
    boresight_error_rad,
    clamp_with_flag,
    compensate_body_attitude,
    compute_enu_look_at,
    shortest_angle_diff_rad,
    wrap_angle_rad,
)
from swarm_net.models import Vec3


def test_angle_helpers_and_validation() -> None:
    assert wrap_angle_rad(3.0 * math.pi) == pytest.approx(-math.pi, abs=1e-9)
    assert shortest_angle_diff_rad(math.radians(-170.0), math.radians(170.0)) == pytest.approx(
        math.radians(20.0), abs=1e-9
    )
    assert clamp_with_flag(2.5, -1.0, 1.0) == (1.0, True)
    assert clamp_with_flag(0.5, -1.0, 1.0) == (0.5, False)

    with pytest.raises(ValueError):
        BodyAttitude(roll_rad=math.nan)
    with pytest.raises(ValueError):
        GimbalLimits(min_pitch_rad=0.5, max_pitch_rad=-0.5)
    with pytest.raises(ValueError):
        GimbalLimits(max_yaw_rate_rad_s=0.0)
    with pytest.raises(ValueError):
        compute_enu_look_at(Vec3(1.0, 2.0, 3.0), Vec3(1.0, 2.0, 3.0))
    with pytest.raises(ValueError):
        apply_slew_and_limits(GimbalAngles(), GimbalAngles(), GimbalLimits(), dt=-0.1)


def test_enu_look_at_and_3d_attitude_compensation() -> None:
    look_ne = compute_enu_look_at(Vec3(0.0, 0.0, 100.0), Vec3(100.0, 100.0, 0.0))
    assert look_ne.yaw_rad == pytest.approx(math.pi / 4.0, abs=1e-9)
    assert look_ne.pitch_rad == pytest.approx(-math.atan2(100.0, math.hypot(100.0, 100.0)), abs=1e-9)
    assert look_ne.range_m == pytest.approx(math.sqrt(30000.0), abs=1e-9)

    look_nadir = compute_enu_look_at(Vec3(5.0, 5.0, 50.0), Vec3(5.0, 5.0, 0.0))
    assert look_nadir.pitch_rad == pytest.approx(-math.pi / 2.0, abs=1e-9)

    body = BodyAttitude(roll_rad=0.25, pitch_rad=-0.18, yaw_rad=1.2)
    desired_world = GimbalAngles(roll_rad=0.0, pitch_rad=-0.35, yaw_rad=-0.4)
    comp = compensate_body_attitude(body, desired_world)
    recovered = body_to_world_pointing(body, comp)
    assert recovered.roll_rad == pytest.approx(0.0, abs=1e-9)
    assert recovered.pitch_rad == pytest.approx(desired_world.pitch_rad, abs=1e-9)
    assert recovered.yaw_rad == pytest.approx(desired_world.yaw_rad, abs=1e-9)
    assert boresight_error_rad(recovered, desired_world) == pytest.approx(0.0, abs=1e-9)
