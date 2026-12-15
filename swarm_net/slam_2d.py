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
        if self.width <= 0 or self.height <= 0:
            raise ValueError("Grid width and height must be positive")
        if not math.isfinite(self.resolution) or self.resolution <= 0.0:
            raise ValueError("Grid resolution must be positive and finite")
        if not math.isfinite(self.l_occ):
            raise ValueError("l_occ must be finite")
        if not math.isfinite(self.l_free):
            raise ValueError("l_free must be finite")
        if not math.isfinite(self.l_min):
            raise ValueError("l_min must be finite")
        if not math.isfinite(self.l_max):
            raise ValueError("l_max must be finite")
        self.grid = [[0.0] * self.width for _ in range(self.height)]

    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        def _index(value: float) -> int:
            ratio = value / self.resolution
            whole = math.floor(ratio)
            nxt = whole + 1.0
            if ratio >= 0.0 and 0.0 < nxt - ratio <= 1e-9:
                ratio = nxt
            return int(math.floor(ratio))

        return _index(x), _index(y)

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


@dataclass
class Slam2D:
    """2D ray-cast log-odds SLAM mapper."""

    grid: OccupancyGrid2D
    max_range: float = 10.0

    def update_scan(
        self,
        pose: tuple[float, float, float],
        scan: list[tuple[float, float]],
    ) -> None:
        """Integrate a 2D LiDAR scan [(angle_rad, range_m), ...] at pose (x, y, theta)."""
        px, py, theta = pose
        if not (math.isfinite(px) and math.isfinite(py) and math.isfinite(theta)):
            return
        gx0, gy0 = self.grid.world_to_grid(px, py)
        for angle, rng in scan:
            if not math.isfinite(angle) or math.isnan(rng) or rng <= 0.0:
                continue
            hit = rng < self.max_range
            dist = rng if hit else self.max_range
            wx = px + dist * math.cos(theta + angle)
            wy = py + dist * math.sin(theta + angle)
            gx1, gy1 = self.grid.world_to_grid(wx, wy)
            ray = bresenham_ray(gx0, gy0, gx1, gy1)
            if hit:
                for cx, cy in ray[:-1]:
                    self.grid.update_cell(cx, cy, self.grid.l_free)
                if ray:
                    hx, hy = ray[-1]
                    self.grid.update_cell(hx, hy, self.grid.l_occ)
            else:
                for cx, cy in ray:
                    self.grid.update_cell(cx, cy, self.grid.l_free)

    def occupied_cells(self, threshold: float = 0.7) -> list[tuple[int, int]]:
        if not math.isfinite(threshold):
            raise ValueError("threshold must be finite")
        return [
            (x, y)
            for y in range(self.grid.height)
            for x in range(self.grid.width)
            if self.grid.probability(x, y) >= threshold
        ]
