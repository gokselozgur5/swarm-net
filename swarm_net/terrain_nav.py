"""Terrain-referenced navigation (TRN) height-matching filter."""

from __future__ import annotations

import math
import random
from dataclasses import dataclass


@dataclass(frozen=True)
class TerrainMap:
    """2D elevation grid with bilinear interpolation."""

    grid: list[list[float]]
    resolution: float = 1.0
    origin_x: float = 0.0
    origin_y: float = 0.0

    def height_at(self, x: float, y: float) -> float:
        """Return interpolated terrain elevation at (x, y)."""
        rows = len(self.grid)
        cols = len(self.grid[0]) if rows else 0
        if rows == 0 or cols == 0:
            raise ValueError("Terrain grid must be non-empty")
        gx = min(max((x - self.origin_x) / self.resolution, 0.0), cols - 1.0)
        gy = min(max((y - self.origin_y) / self.resolution, 0.0), rows - 1.0)
        x0, y0 = int(math.floor(gx)), int(math.floor(gy))
        x1, y1 = min(x0 + 1, cols - 1), min(y0 + 1, rows - 1)
        fx, fy = gx - x0, gy - y0
        h00 = self.grid[y0][x0]
        h10 = self.grid[y0][x1]
        h01 = self.grid[y1][x0]
        h11 = self.grid[y1][x1]
        return (
            h00 * (1.0 - fx) * (1.0 - fy)
            + h10 * fx * (1.0 - fy)
            + h01 * (1.0 - fx) * fy
            + h11 * fx * fy
        )
