"""Fiducial precision landing alignment controller for AprilTag targets."""

from __future__ import annotations

from dataclasses import dataclass
import math


def clamp(value: float, limit: float) -> float:
    """Clamp value symmetrically to [-limit, limit]."""
    if not math.isfinite(limit) or limit < 0.0:
        raise ValueError("limit must be finite and non-negative")
    if math.isnan(value):
        raise ValueError("value must not be NaN")
    return max(-limit, min(limit, value))


@dataclass(frozen=True)
class AprilTagObservation:
    """Body-frame fiducial observation relative to camera center."""

    tag_id: int
    dx_m: float
    dy_m: float
    altitude_m: float
    yaw_err_rad: float
    valid: bool = True


@dataclass(frozen=True)
class AlignConfig:
    """Gains, bounds, and descent gating thresholds for alignment."""

    kp_xy: float = 0.8
    kp_yaw: float = 1.2
    max_vel_mps: float = 0.6
    max_yaw_rate_rps: float = 0.8
    align_radius_m: float = 0.25
    descent_speed_mps: float = 0.25


@dataclass(frozen=True)
class AlignCommand:
    """Body-frame velocity and yaw-rate command."""

    vx_mps: float
    vy_mps: float
    vz_mps: float
    yaw_rate_rps: float
    aligned: bool


class AprilTagAlignController:
    """Proportional body-frame alignment controller with descent gating."""

    def __init__(self, config: AlignConfig | None = None) -> None:
        self.config = config or AlignConfig()

    def compute_command(self, obs: AprilTagObservation) -> AlignCommand:
        """Compute bounded velocity and yaw-rate command from observation."""
        fields = (obs.dx_m, obs.dy_m, obs.altitude_m, obs.yaw_err_rad)
        if not obs.valid or not all(math.isfinite(v) for v in fields) or obs.altitude_m <= 0.0:
            return AlignCommand(0.0, 0.0, 0.0, 0.0, aligned=False)

        vx = clamp(self.config.kp_xy * obs.dx_m, self.config.max_vel_mps)
        vy = clamp(self.config.kp_xy * obs.dy_m, self.config.max_vel_mps)
        yaw_rate = clamp(
            self.config.kp_yaw * obs.yaw_err_rad,
            self.config.max_yaw_rate_rps,
        )
        radial_err = math.hypot(obs.dx_m, obs.dy_m)
        if not math.isfinite(self.config.align_radius_m):
            raise ValueError("align_radius_m must be finite")
        aligned = radial_err <= self.config.align_radius_m
        if not math.isfinite(self.config.descent_speed_mps):
            raise ValueError("descent_speed_mps must be finite")
        vz = -self.config.descent_speed_mps if aligned else 0.0
        return AlignCommand(
            vx_mps=vx,
            vy_mps=vy,
            vz_mps=vz,
            yaw_rate_rps=yaw_rate,
            aligned=aligned,
        )
