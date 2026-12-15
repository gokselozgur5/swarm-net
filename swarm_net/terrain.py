"""DEM elevation grid and AGL clearance controller for terrain following."""

from __future__ import annotations

import math
from dataclasses import dataclass


def _snap(ratio: float) -> float:
    whole = math.floor(ratio)
    nxt = whole + 1.0
    if 0.0 < nxt - ratio <= 1e-9:
        ratio = nxt
    whole = math.floor(ratio)
    if whole < ratio <= whole + 1e-9:
        ratio = whole
    return ratio


@dataclass(frozen=True)
class ElevationGrid:
    """2D Digital Elevation Model (DEM) with bilinear interpolation."""

    elevations: tuple[tuple[float, ...], ...]
    origin_x: float = 0.0
    origin_y: float = 0.0
    cell_size: float = 1.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.cell_size) or self.cell_size <= 0.0:
            raise ValueError("cell_size must be positive and finite")
        if not math.isfinite(self.origin_x) or not math.isfinite(self.origin_y):
            raise ValueError("origin_x and origin_y must be finite")
        if not self.elevations or not self.elevations[0]:
            raise ValueError("elevations grid must be non-empty")
        cols = len(self.elevations[0])
        if any(len(row) != cols for row in self.elevations):
            raise ValueError("elevations grid rows must have equal length")

    def elevation_at(self, x: float, y: float) -> float:
        """Return bilinearly interpolated terrain elevation at (x, y)."""
        if any(
            not math.isfinite(cell) for row in self.elevations for cell in row
        ):
            raise ValueError("elevation cells must be finite")
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("x and y must be finite")
        rows = len(self.elevations)
        cols = len(self.elevations[0])
        gx = min(max((x - self.origin_x) / self.cell_size, 0.0), cols - 1.0)
        gy = min(max((y - self.origin_y) / self.cell_size, 0.0), rows - 1.0)
        gx, gy = _snap(gx), _snap(gy)
        x0, y0 = int(gx), int(gy)
        x1, y1 = min(x0 + 1, cols - 1), min(y0 + 1, rows - 1)
        tx, ty = gx - x0, gy - y0
        z00 = self.elevations[y0][x0]
        z10 = self.elevations[y0][x1]
        z01 = self.elevations[y1][x0]
        z11 = self.elevations[y1][x1]
        return (
            z00 * (1.0 - tx) * (1.0 - ty)
            + z10 * tx * (1.0 - ty)
            + z01 * (1.0 - tx) * ty
            + z11 * tx * ty
        )


@dataclass(frozen=True)
class AGLController:
    """Above Ground Level (AGL) clearance controller."""

    grid: ElevationGrid
    min_agl: float = 10.0
    target_agl: float = 20.0
    kp_z: float = 1.0
    max_vz: float = 5.0

    def __post_init__(self) -> None:
        if not math.isfinite(self.min_agl) or self.min_agl < 0.0:
            raise ValueError("min_agl must be non-negative and finite")
        if not math.isfinite(self.target_agl) or self.target_agl < self.min_agl:
            raise ValueError("target_agl must be finite and >= min_agl")
        if (
            not math.isfinite(self.kp_z)
            or self.kp_z <= 0.0
            or not math.isfinite(self.max_vz)
            or self.max_vz <= 0.0
        ):
            raise ValueError("kp_z and max_vz must be positive and finite")

    def agl_at(self, x: float, y: float, z: float) -> float:
        """Return current Above Ground Level clearance at (x, y, z)."""
        return z - self.grid.elevation_at(x, y)

    def is_safe(self, x: float, y: float, z: float) -> bool:
        """Return True if altitude z maintains at least min_agl clearance."""
        return self.agl_at(x, y, z) >= self.min_agl

    def target_altitude(self, x: float, y: float) -> float:
        """Return desired MSL altitude to maintain target_agl over terrain."""
        return self.grid.elevation_at(x, y) + self.target_agl

    def vertical_command(self, x: float, y: float, z: float) -> float:
        """Return clamped vertical velocity command (m/s) toward target_agl."""
        if not math.isfinite(z):
            raise ValueError("z must be finite")
        error = self.target_altitude(x, y) - z
        return max(-self.max_vz, min(self.max_vz, self.kp_z * error))
