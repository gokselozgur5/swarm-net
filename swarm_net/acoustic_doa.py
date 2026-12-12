"""TDOA direction-of-arrival acoustic localizer."""

from dataclasses import dataclass
import math
from typing import Sequence

SPEED_OF_SOUND_MPS = 343.0


@dataclass(frozen=True)
class MicNode:
    x: float
    y: float
    toa_sec: float


@dataclass(frozen=True)
class DoAResult:
    azimuth_rad: float
    azimuth_deg: float
    ux: float
    uy: float
    residual: float


def estimate_doa(mics: Sequence[MicNode], c: float = SPEED_OF_SOUND_MPS) -> DoAResult:
    """Estimate 2D far-field direction of arrival from microphone TOAs."""
    if not math.isfinite(c) or c <= 0.0:
        raise ValueError("Speed of sound c must be finite and positive")
    if len(mics) < 3:
        raise ValueError("At least 3 microphones are required for 2D DoA")
    if any(not (math.isfinite(m.x) and math.isfinite(m.y) and math.isfinite(m.toa_sec)) for m in mics):
        raise ValueError("Microphone coordinates and TOAs must be finite")
    ref = mics[0]
    a11 = a12 = a22 = b1 = b2 = 0.0
    for m in mics[1:]:
        dx, dy = m.x - ref.x, m.y - ref.y
        dr = c * (ref.toa_sec - m.toa_sec)
        a11 += dx * dx
        a12 += dx * dy
        a22 += dy * dy
        b1 += dx * dr
        b2 += dy * dr
    det = a11 * a22 - a12 * a12
    if abs(det) < 1e-12:
        raise ValueError("Microphone array is collinear")
    ux = (b1 * a22 - b2 * a12) / det
    uy = (a11 * b2 - a12 * b1) / det
    norm = math.hypot(ux, uy)
    if norm < 1e-12:
        raise ValueError("Degenerate TDOA: zero direction norm")
    ux, uy = ux / norm, uy / norm
    az = math.atan2(uy, ux)
    res = math.sqrt(sum(((m.x - ref.x) * ux + (m.y - ref.y) * uy - c * (ref.toa_sec - m.toa_sec)) ** 2 for m in mics[1:]) / (len(mics) - 1))
    deg = math.degrees(az) % 360.0
    return DoAResult(az, 0.0 if deg >= 360.0 else deg, ux, uy, res)
