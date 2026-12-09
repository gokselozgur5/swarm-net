"""3D terrain line-of-sight and Fresnel clearance occlusion checker."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class Point3:
    x: float
    y: float
    z: float


@dataclass(frozen=True)
class TerrainLosConfig:
    wavelength_m: float = 0.125
    required_fresnel_fraction: float = 0.6
    earth_radius_m: float = 6_371_000.0 * (4.0 / 3.0)


@dataclass(frozen=True)
class TerrainLosResult:
    clear: bool
    min_clearance_m: float
    worst_fresnel_clearance_m: float
    max_obstruction_m: float
    worst_fraction: float


def _validate_inputs(
    a: Point3,
    b: Point3,
    profile: Sequence[float],
    cfg: TerrainLosConfig,
) -> None:
    for p, name in ((a, "a"), (b, "b")):
        if not (math.isfinite(p.x) and math.isfinite(p.y) and math.isfinite(p.z)):
            raise ValueError(f"point {name} must be finite")
    if not math.isfinite(cfg.wavelength_m) or cfg.wavelength_m <= 0.0:
        raise ValueError("wavelength_m must be > 0")
    if not math.isfinite(cfg.required_fresnel_fraction) or cfg.required_fresnel_fraction < 0.0:
        raise ValueError("required_fresnel_fraction must be >= 0")
    if not math.isfinite(cfg.earth_radius_m) or cfg.earth_radius_m <= 0.0:
        raise ValueError("earth_radius_m must be > 0")
    if len(profile) == 0:
        raise ValueError("profile must not be empty")
    if any(not math.isfinite(h) for h in profile):
        raise ValueError("profile heights must be finite")


def check_terrain_los(
    a: Point3,
    b: Point3,
    profile: Sequence[float],
    cfg: TerrainLosConfig | None = None,
) -> TerrainLosResult:
    """Evaluate 3D line-of-sight and Fresnel clearance between a and b."""
    config = cfg or TerrainLosConfig()
    _validate_inputs(a, b, profile, config)

    horiz_dist = math.hypot(b.x - a.x, b.y - a.y)
    if horiz_dist == 0.0:
        clearance = min(a.z, b.z) - max(profile)
        return TerrainLosResult(
            clear=clearance >= 0.0,
            min_clearance_m=clearance,
            worst_fresnel_clearance_m=clearance,
            max_obstruction_m=max(0.0, -clearance),
            worst_fraction=0.0,
        )

    n = len(profile)
    min_clearance = math.inf
    worst_fresnel = math.inf
    worst_frac = 0.0

    for i, h in enumerate(profile):
        frac = 0.5 if n == 1 else i / (n - 1)
        d1 = frac * horiz_dist
        d2 = horiz_dist - d1
        bulge = (d1 * d2) / (2.0 * config.earth_radius_m)
        los_z = a.z + frac * (b.z - a.z)
        clearance = los_z - (h + bulge)
        fresnel_r = math.sqrt((config.wavelength_m * d1 * d2) / horiz_dist)
        fresnel_clearance = clearance - config.required_fresnel_fraction * fresnel_r

        if clearance < min_clearance:
            min_clearance = clearance
        if fresnel_clearance < worst_fresnel:
            worst_fresnel = fresnel_clearance
            worst_frac = frac

    return TerrainLosResult(
        clear=worst_fresnel >= 0.0,
        min_clearance_m=min_clearance,
        worst_fresnel_clearance_m=worst_fresnel,
        max_obstruction_m=max(0.0, -min_clearance),
        worst_fraction=worst_frac,
    )
