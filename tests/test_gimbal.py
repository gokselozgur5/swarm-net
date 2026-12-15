"""Unit tests for 3-axis camera gimbal target lock and stabilization."""

import math

import pytest
from swarm_net.gimbal import GimbalConfig, GimbalController, clamp, wrap_angle


def test_in_range_gimbal_wrap_stays_exact() -> None:
    assert wrap_angle(0.1) == 0.1
    assert wrap_angle(-0.1) == -0.1
    assert wrap_angle(math.pi) == -math.pi
    assert wrap_angle(-math.pi) == -math.pi
    assert wrap_angle(0.1 + 2 * math.pi) != 0.1


def test_wrap_angle_rejects_non_finite() -> None:
    assert wrap_angle(math.pi) == -math.pi
    assert wrap_angle(-math.pi) == -math.pi
    assert wrap_angle(0.0) == 0.0
    with pytest.raises(ValueError):
        wrap_angle(float("nan"))
    with pytest.raises(ValueError):
        wrap_angle(float("inf"))


def test_clamp_rejects_non_finite() -> None:
    assert clamp(0.5, 0.0, 1.0) == 0.5
    assert clamp(2.0, 0.0, 1.0) == 1.0
    assert clamp(-1.0, 0.0, 1.0) == 0.0
    with pytest.raises(ValueError, match="clamp bounds must be finite"):
        clamp(float("nan"), 0.0, 1.0)
    with pytest.raises(ValueError, match="clamp bounds must be finite"):
        clamp(0.5, float("nan"), 1.0)
    with pytest.raises(ValueError, match="clamp bounds must be finite"):
        clamp(0.5, 0.0, float("nan"))


def test_wrap_angle_and_clamp() -> None:
    assert math.isclose(wrap_angle(3.0 * math.pi), -math.pi, abs_tol=1e-9)
    assert math.isclose(wrap_angle(-3.0 * math.pi), -math.pi, abs_tol=1e-9)
    assert clamp(5.0, -2.0, 2.0) == 2.0
    assert clamp(-5.0, -2.0, 2.0) == -2.0


def test_stabilize_horizon_compensates_body_attitude() -> None:
    ctrl = GimbalController(GimbalConfig(kp_stabilize=10.0, kp_track=10.0))
    for _ in range(30):
        state = ctrl.step(dt=0.05, body_roll_rad=0.2, body_pitch_rad=-0.15)
    assert math.isclose(state.roll_rad, -0.2, abs_tol=1e-2)
    assert math.isclose(state.pitch_rad, 0.15, abs_tol=1e-2)


def test_target_lock_tracks_3d_target() -> None:
    ctrl = GimbalController()
    yaw_cmd, pitch_cmd = ctrl.compute_target_angles((0.0, 0.0, 10.0), (10.0, 10.0, 0.0))
    assert math.isclose(yaw_cmd, math.pi / 4.0, abs_tol=1e-6)
    assert pitch_cmd < 0.0
    for _ in range(60):
        state = ctrl.step(0.05, 0.0, 0.0, desired_yaw_rad=yaw_cmd, desired_pitch_rad=pitch_cmd)
    assert math.isclose(state.yaw_rad, yaw_cmd, abs_tol=1e-2)
    assert math.isclose(state.pitch_rad, pitch_cmd, abs_tol=1e-2)


def test_gimbal_respects_roll_limits() -> None:
    ctrl = GimbalController(GimbalConfig(max_roll_rad=0.3, kp_stabilize=20.0))
    for _ in range(30):
        state = ctrl.step(dt=0.05, body_roll_rad=1.0, body_pitch_rad=0.0)
    assert math.isclose(state.roll_rad, -0.3, abs_tol=1e-3)


def test_target_lock_compensates_body_pitch() -> None:
    ctrl = GimbalController()
    yaw_cmd, pitch_cmd = ctrl.compute_target_angles((0.0, 0.0, 10.0), (10.0, 0.0, 0.0))
    assert math.isclose(yaw_cmd, 0.0, abs_tol=1e-6)
    assert math.isclose(pitch_cmd, -math.pi / 4.0, abs_tol=1e-6)
    body_pitch = -0.2
    for _ in range(200):
        state = ctrl.step(0.05, 0.0, body_pitch, desired_yaw_rad=yaw_cmd, desired_pitch_rad=pitch_cmd)
    assert math.isclose(state.pitch_rad, pitch_cmd - body_pitch, abs_tol=1e-3)
    assert math.isclose(state.pitch_rad + body_pitch, pitch_cmd, abs_tol=1e-3)


def test_nonfinite_inputs_do_not_corrupt_state() -> None:
    ctrl = GimbalController()
    ctrl.step(0.05, 0.1, -0.1, desired_yaw_rad=0.2, desired_pitch_rad=0.1)
    prev = (ctrl.state.roll_rad, ctrl.state.pitch_rad, ctrl.state.yaw_rad)
    ctrl.step(float("nan"), 0.1, -0.1)
    ctrl.step(0.05, float("nan"), float("inf"), desired_yaw_rad=float("nan"))
    assert (ctrl.state.roll_rad, ctrl.state.pitch_rad, ctrl.state.yaw_rad) == prev
    yaw_cmd, pitch_cmd = ctrl.compute_target_angles((0.0, 0.0, 0.0), (float("nan"), 1.0, 0.0))
    assert math.isfinite(yaw_cmd) and math.isfinite(pitch_cmd)


def test_compute_target_angles_rejects_subthreshold_horizontal_offset() -> None:
    north = (1.5707963267948966, 0.0)
    coincident = (0.0, 0.0)
    origin = (0.0, 0.0, 0.0)
    assert GimbalController().compute_target_angles(origin, (0.0, 1e-5, 0.0)) == pytest.approx(north)
    assert GimbalController().compute_target_angles(origin, (0.0, 1.000001e-6, 0.0)) == pytest.approx(north)
    assert GimbalController().compute_target_angles(origin, (0.0, 0.0, 0.0)) == pytest.approx(coincident)
    with pytest.raises(ValueError, match="horizontal distance must exceed 1e-6"):
        GimbalController().compute_target_angles(origin, (0.0, 1e-6, 0.0))


def test_compute_target_angles_rejects_subthreshold_vertical_offset() -> None:
    clamped_pitch = (0.0, 1.4835298641951802)
    coincident = (0.0, 0.0)
    origin = (0.0, 0.0, 0.0)
    assert GimbalController().compute_target_angles(origin, (0.0, 0.0, 0.0)) == pytest.approx(coincident)
    assert GimbalController().compute_target_angles(origin, (0.0, 0.0, 1e-5)) == pytest.approx(clamped_pitch)
    assert GimbalController().compute_target_angles(origin, (0.0, 0.0, 1.000001e-6)) == pytest.approx(clamped_pitch)
    with pytest.raises(ValueError, match="vertical distance must exceed 1e-6"):
        GimbalController().compute_target_angles(origin, (0.0, 0.0, 1e-6))
