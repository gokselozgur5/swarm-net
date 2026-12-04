"""2D occupancy grid and log-odds ray-cast SLAM."""

from __future__ import annotations

import math
from dataclasses import dataclass, field


def bresenham_ray(x0: int, y0: int, x1: int, y1: int) -> list[tuple[int, int]]:
    """Return grid cells along the ray from (x0, y0) to (x1, y1)."""
    cells: list[tuple[int, int]] = []
    dx, dy = abs(x1 - x0), abs(y1 - y0)
    sx = 1 if x0 < x1 else -1
    sy = 1 if y0 < y1 else -1
    err = dx - dy
    x, y = x0, y0
    while True:
        cells.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 > -dy:
            err -= dy
            x += sx
        if e2 < dx:
            err += dx
            y += sy
    return cells


@dataclass
class OccupancyGrid2D:
    """2D log-odds occupancy grid."""

    width: int
    height: int
    resolution: float = 0.1
    l_occ: float = 0.85
    l_free: float = -0.4
    l_min: float = -5.0
    l_max: float = 5.0
    grid: list[list[float]] = field(init=False)

    def __post_init__(self) -> None:
        self.grid = [[0.0] * self.width for _ in range(self.height)]

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        return int(math.floor(x / self.resolution)), int(math.floor(y / self.resolution))

    def in_bounds(self, gx: int, gy: int) -> bool:
        return 0 <= gx < self.width and 0 <= gy < self.height

    def update_cell(self, gx: int, gy: int, delta: float) -> None:
        if self.in_bounds(gx, gy):
            val = self.grid[gy][gx] + delta
            self.grid[gy][gx] = max(self.l_min, min(self.l_max, val))

    def probability(self, gx: int, gy: int) -> float:
        if not self.in_bounds(gx, gy):
            return 0.5
        lo = self.grid[gy][gx]
        return 1.0 - 1.0 / (1.0 + math.exp(lo))
