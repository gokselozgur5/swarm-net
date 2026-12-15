"""ZYX aerospace Euler roll/pitch/yaw to 3x3 Direction Cosine Matrix (DCM) rotation."""

from __future__ import annotations

import math
from dataclasses import dataclass


def _require_finite(values: tuple[float, ...], label: str) -> None:
    if not all(math.isfinite(x) for x in values):
        raise ValueError(f"{label} must contain only finite numbers")


@dataclass(frozen=True)
class EulerAngles:
    """Euler angles in radians using aerospace ZYX (yaw-pitch-roll) convention."""

    roll_rad: float
    pitch_rad: float
    yaw_rad: float

    def __post_init__(self) -> None:
        _require_finite((self.roll_rad, self.pitch_rad, self.yaw_rad), "EulerAngles")


@dataclass(frozen=True)
class Dcm3x3:
    """3x3 Direction Cosine Matrix mapping body frame vectors to NED frame."""

    data: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]]

    @classmethod
    def from_euler(cls, angles: EulerAngles) -> Dcm3x3:
        sr, cr = math.sin(angles.roll_rad), math.cos(angles.roll_rad)
        sp, cp = math.sin(angles.pitch_rad), math.cos(angles.pitch_rad)
        sy, cy = math.sin(angles.yaw_rad), math.cos(angles.yaw_rad)
        return cls(
            data=(
                (cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
                (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
                (-sp, cp * sr, cp * cr),
            )
        )

    def body_to_ned(self, v: tuple[float, float, float]) -> tuple[float, float, float]:
        _require_finite(v, "vector")
        d = self.data
        _require_finite((*d[0], *d[1], *d[2]), "Dcm3x3")
        return (
            d[0][0] * v[0] + d[0][1] * v[1] + d[0][2] * v[2],
            d[1][0] * v[0] + d[1][1] * v[1] + d[1][2] * v[2],
            d[2][0] * v[0] + d[2][1] * v[1] + d[2][2] * v[2],
        )

    def ned_to_body(self, v: tuple[float, float, float]) -> tuple[float, float, float]:
        _require_finite(v, "vector")
        d = self.data
        _require_finite((*d[0], *d[1], *d[2]), "Dcm3x3")
        return (
            d[0][0] * v[0] + d[1][0] * v[1] + d[2][0] * v[2],
            d[0][1] * v[0] + d[1][1] * v[1] + d[2][1] * v[2],
            d[0][2] * v[0] + d[1][2] * v[1] + d[2][2] * v[2],
        )

    def to_euler(self) -> EulerAngles:
        d = self.data
        _require_finite((*d[0], *d[1], *d[2]), "Dcm3x3")
        sin_pitch = max(-1.0, min(1.0, -d[2][0]))
        gap = abs(1.0 - abs(sin_pitch))
        if 0.0 < gap < 1e-7:
            raise ValueError("pitch sine gap must reach 1e-7")
        pitch_rad = math.asin(sin_pitch)
        if abs(1.0 - abs(sin_pitch)) < 1e-7:
            return EulerAngles(0.0, pitch_rad, math.atan2(-d[0][1], d[1][1]))
        return EulerAngles(math.atan2(d[2][1], d[2][2]), pitch_rad, math.atan2(d[1][0], d[0][0]))
