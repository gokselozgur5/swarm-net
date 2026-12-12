"""Unit tests for fiducial precision landing alignment controller."""

import math

import pytest

from swarm_net.apriltag_align import (
    AlignConfig,
    AprilTagAlignController,
    AprilTagObservation,
    clamp,
)


def test_clamp_rejects_negative_limit() -> None:
    with pytest.raises(ValueError):
        clamp(1.0, -0.1)


def test_invalid_or_ground_observation_zeros_command() -> None:
    ctrl = AprilTagAlignController()
    cmd = ctrl.compute_command(AprilTagObservation(1, 0.5, -0.5, 2.0, 0.2, valid=False))
    assert (cmd.vx_mps, cmd.vy_mps, cmd.vz_mps, cmd.yaw_rate_rps, cmd.aligned) == (
        0.0,
        0.0,
        0.0,
        0.0,
        False,
    )


def test_alignment_clamps_velocity_and_gates_descent() -> None:
    cfg = AlignConfig(kp_xy=1.0, kp_yaw=2.0, max_vel_mps=0.5, max_yaw_rate_rps=0.6, align_radius_m=0.2)
    ctrl = AprilTagAlignController(cfg)

    far_cmd = ctrl.compute_command(AprilTagObservation(7, 1.0, -1.0, 3.0, 0.5))
    assert far_cmd.vx_mps == pytest.approx(0.5)
    assert far_cmd.vy_mps == pytest.approx(-0.5)
    assert far_cmd.yaw_rate_rps == pytest.approx(0.6)
    assert far_cmd.vz_mps == 0.0
    assert far_cmd.aligned is False

    near_cmd = ctrl.compute_command(AprilTagObservation(7, 0.1, -0.1, 1.5, -0.1))
    assert near_cmd.aligned is True
    assert near_cmd.vz_mps == pytest.approx(-cfg.descent_speed_mps)


@pytest.mark.parametrize("value", [math.nan, -math.nan])
def test_clamp_rejects_nan_value(value: float) -> None:
    with pytest.raises(ValueError):
        clamp(value, 0.6)


@pytest.mark.parametrize(
    "obs",
    [
        AprilTagObservation(3, math.nan, 0.0, 2.0, 0.0),
        AprilTagObservation(3, 0.0, -math.nan, 2.0, 0.0),
        AprilTagObservation(3, 0.0, 0.0, math.nan, math.nan),
        AprilTagObservation(3, 0.0, 0.0, math.nan, 0.0),
        AprilTagObservation(3, 0.0, 0.0, 2.0, math.nan),
        AprilTagObservation(3, math.inf, 0.0, 2.0, 0.0),
        AprilTagObservation(3, 0.0, 0.0, math.inf, 0.0),
    ],
)
def test_non_finite_observation_fields_zero_command(obs: AprilTagObservation) -> None:
    ctrl = AprilTagAlignController()
    cmd = ctrl.compute_command(obs)
    assert (cmd.vx_mps, cmd.vy_mps, cmd.vz_mps, cmd.yaw_rate_rps, cmd.aligned) == (
        0.0,
        0.0,
        0.0,
        0.0,
        False,
    )


def test_non_finite_align_radius_raises_and_default_descends() -> None:
    obs = AprilTagObservation(tag_id=1, dx_m=0.0, dy_m=0.0, altitude_m=1.0, yaw_err_rad=0.0)
    cmd = AprilTagAlignController().compute_command(obs)
    assert cmd.aligned is True
    assert cmd.vz_mps == -0.25
    with pytest.raises(ValueError):
        AprilTagAlignController(AlignConfig(align_radius_m=float("nan"))).compute_command(obs)


def test_non_finite_descent_speed_raises_and_default_descends() -> None:
    obs = AprilTagObservation(tag_id=1, dx_m=0.0, dy_m=0.0, altitude_m=1.0, yaw_err_rad=0.0)
    cmd = AprilTagAlignController().compute_command(obs)
    assert cmd.aligned is True
    assert cmd.vz_mps == -0.25
    with pytest.raises(ValueError):
        AprilTagAlignController(AlignConfig(descent_speed_mps=float("nan"))).compute_command(obs)
