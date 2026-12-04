"""Fiducial precision landing alignment controller for AprilTag targets."""

from __future__ import annotations

from dataclasses import dataclass
import math


def clamp(value: float, limit: float) -> float:
    """Clamp value symmetrically to [-limit, limit]."""
    if limit < 0.0:
        raise ValueError("limit must be non-negative")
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
