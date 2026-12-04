"""DEM elevation grid and AGL clearance controller for terrain following."""

from __future__ import annotations

from dataclasses import dataclass


@dataclass(frozen=True)
class ElevationGrid:
    """2D Digital Elevation Model (DEM) with bilinear interpolation."""

    elevations: tuple[tuple[float, ...], ...]
    origin_x: float = 0.0
    origin_y: float = 0.0
    cell_size: float = 1.0

    def __post_init__(self) -> None:
        if self.cell_size <= 0.0:
            raise ValueError("cell_size must be positive")
        if not self.elevations or not self.elevations[0]:
            raise ValueError("elevations grid must be non-empty")
        cols = len(self.elevations[0])
        if any(len(row) != cols for row in self.elevations):
            raise ValueError("elevations grid rows must have equal length")

    def elevation_at(self, x: float, y: float) -> float:
        """Return bilinearly interpolated terrain elevation at (x, y)."""
        rows = len(self.elevations)
        cols = len(self.elevations[0])
        gx = min(max((x - self.origin_x) / self.cell_size, 0.0), cols - 1.0)
        gy = min(max((y - self.origin_y) / self.cell_size, 0.0), rows - 1.0)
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
