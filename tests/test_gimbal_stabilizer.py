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
    step_slew_axis,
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


def test_enu_look_at_horizontal_span_floor() -> None:
    origin = Vec3(0.0, 0.0, 0.0)
    look_zero = compute_enu_look_at(origin, Vec3(0.0, 0.0, 1.0))
    assert look_zero.yaw_rad == 0.0
    assert look_zero.pitch_rad == 1.5707963267948966
    assert look_zero.range_m == 1.0

    with pytest.raises(ValueError, match="horizontal span must exceed 1e-9"):
        compute_enu_look_at(origin, Vec3(0.0, 1e-9, 1.0))

    look_above = compute_enu_look_at(origin, Vec3(0.0, 1.000001e-9, 1.0))
    assert look_above.yaw_rad == 1.5707963267948966
    assert look_above.pitch_rad == 1.5707963257948956
    assert look_above.range_m == 1.0

    look_micro = compute_enu_look_at(origin, Vec3(0.0, 1e-6, 1.0))
    assert look_micro.yaw_rad == 1.5707963267948966
    assert look_micro.pitch_rad == 1.5707953267948966
    assert look_micro.range_m == 1.0000000000005


def test_wrap_angle_rad_stays_below_pi() -> None:
    just_below_neg_pi = wrap_angle_rad(math.nextafter(-math.pi, -math.inf))
    assert just_below_neg_pi >= -math.pi
    assert just_below_neg_pi < math.pi
    assert wrap_angle_rad(-math.pi) == -math.pi
    assert wrap_angle_rad(math.pi) == -math.pi


def test_in_range_stabilizer_wrap_stays_exact() -> None:
    assert wrap_angle_rad(0.1) == 0.1
    assert wrap_angle_rad(-0.1) == -0.1
    assert wrap_angle_rad(math.pi) == -math.pi
    assert wrap_angle_rad(-math.pi) == -math.pi
    assert wrap_angle_rad(0.1 + 2 * math.pi) != 0.1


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


def test_slew_rate_mechanical_limits_and_continuous_yaw() -> None:
    limits = GimbalLimits(
        min_roll_rad=-0.4, max_roll_rad=0.4,
        min_pitch_rad=-1.2, max_pitch_rad=0.5,
        min_yaw_rad=-1.0, max_yaw_rad=1.0,
        max_roll_rate_rad_s=1.0, max_pitch_rate_rad_s=1.0, max_yaw_rate_rad_s=1.0,
        continuous_yaw=False,
    )
    angles, clamped, rate_limited = apply_slew_and_limits(
        GimbalAngles(), GimbalAngles(roll_rad=0.8, pitch_rad=-1.5, yaw_rad=1.5), limits, dt=0.1
    )
    assert clamped == (True, True, True)
    assert rate_limited is True
    assert (angles.roll_rad, angles.pitch_rad, angles.yaw_rad) == pytest.approx((0.1, -0.1, 0.1), abs=1e-9)

    cont_limits = GimbalLimits(max_yaw_rate_rad_s=math.radians(90.0), continuous_yaw=True)
    slewed, clamped_c, _ = apply_slew_and_limits(
        GimbalAngles(yaw_rad=math.radians(170.0)),
        GimbalAngles(yaw_rad=math.radians(-170.0)),
        cont_limits,
        dt=0.5,
    )
    assert clamped_c == (False, False, False)
    assert slewed.yaw_rad == pytest.approx(math.radians(-170.0), abs=1e-9)


def test_gimbal_stabilizer_horizon_and_target_track() -> None:
    stab = GimbalStabilizer(GimbalLimits(lock_tolerance_rad=math.radians(0.5)))
    body = BodyAttitude(roll_rad=0.25, pitch_rad=-0.1, yaw_rad=0.6)
    for _ in range(10):
        step = stab.stabilize_horizon(dt=0.1, body=body, desired_yaw_world_rad=0.6)
    assert step.locked is True
    assert step.world_pointing.roll_rad == pytest.approx(0.0, abs=1e-6)
    assert step.world_pointing.pitch_rad == pytest.approx(0.0, abs=1e-6)

    gimbal_pos = Vec3(0.0, 0.0, 50.0)
    target_pos = Vec3(100.0, -100.0, 0.0)
    for _ in range(25):
        track = stab.track_target(dt=0.1, body=body, gimbal_pos=gimbal_pos, target_pos=target_pos)
    assert track.locked is True
    assert track.rate_limited is False
    assert track.world_pointing.yaw_rad == pytest.approx(-math.pi / 4.0, abs=1e-4)
    assert track.world_pointing.pitch_rad < 0.0
    assert stab.reset() == GimbalAngles()


def test_step_slew_axis_rejects_step_inside_rate_slop() -> None:
    assert step_slew_axis(0.0, 0.0, 1.0, 1.0) == (0.0, False)
    assert step_slew_axis(0.0, 1.0, 1.0, 1.0) == (1.0, False)
    with pytest.raises(ValueError, match="slew step must exceed the rate limit"):
        step_slew_axis(0.0, 1.000000001, 1.0, 1.0)
    assert step_slew_axis(0.0, 1.0000000010000003, 1.0, 1.0) == (1.0, True)
    assert step_slew_axis(0.0, 2.0, 1.0, 1.0) == (1.0, True)


def test_clamp_with_flag_rejects_non_finite_bounds() -> None:
    assert clamp_with_flag(0.5, 0.0, 1.0) == (0.5, False)
    assert clamp_with_flag(2.0, 0.0, 1.0) == (1.0, True)
    assert clamp_with_flag(-1.0, 0.0, 1.0) == (0.0, True)
    with pytest.raises(ValueError, match="clamp bounds must be finite"):
        clamp_with_flag(2.0, 0.0, float("nan"))
    with pytest.raises(ValueError, match="clamp bounds must be finite"):
        clamp_with_flag(-1.0, float("nan"), 1.0)
