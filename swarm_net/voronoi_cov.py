"""Lloyd Voronoi centroidal coverage control on a bounded 2D grid."""
from __future__ import annotations

import math
from typing import Sequence


Point2D = tuple[float, float]


class VoronoiCoverage:
    """Discrete Lloyd algorithm for multi-agent Voronoi coverage."""

    def __init__(self, width: float, height: float, resolution: int = 20) -> None:
        if width <= 0 or height <= 0 or resolution < 2:
            raise ValueError("width, height must be positive and resolution >= 2")
        self.width = float(width)
        self.height = float(height)
        self.resolution = int(resolution)

    def _grid_points(self) -> list[Point2D]:
        dx = self.width / self.resolution
        dy = self.height / self.resolution
        return [
            ((ix + 0.5) * dx, (iy + 0.5) * dy)
            for iy in range(self.resolution)
            for ix in range(self.resolution)
        ]

    @staticmethod
    def _nearest_index(pt: Point2D, positions: Sequence[Point2D]) -> int:
        px, py = pt
        return min(
            range(len(positions)),
            key=lambda i: (px - positions[i][0]) ** 2 + (py - positions[i][1]) ** 2,
        )

    def centroids(self, positions: Sequence[Point2D]) -> list[Point2D]:
        """Compute Voronoi cell centroids for each agent position."""
        if not positions:
            return []
        sums = [[0.0, 0.0, 0] for _ in positions]
        for pt in self._grid_points():
            idx = self._nearest_index(pt, positions)
            sums[idx][0] += pt[0]
            sums[idx][1] += pt[1]
            sums[idx][2] += 1
        return [
            (sx / c, sy / c) if c > 0 else positions[i]
            for i, (sx, sy, c) in enumerate(sums)
        ]

    def step(self, positions: Sequence[Point2D], gain: float = 0.5) -> list[Point2D]:
        """Move each agent toward its Voronoi centroid by gain in (0, 1]."""
        if not 0.0 < gain <= 1.0:
            raise ValueError("gain must be in (0, 1]")
        targets = self.centroids(positions)
        return [
            (p[0] + gain * (c[0] - p[0]), p[1] + gain * (c[1] - p[1]))
            for p, c in zip(positions, targets)
        ]

    def coverage_cost(self, positions: Sequence[Point2D]) -> float:
        """Return mean squared distance from grid samples to nearest agent."""
        if not positions:
            return math.inf
        pts = self._grid_points()
        total = sum(
            min((pt[0] - p[0]) ** 2 + (pt[1] - p[1]) ** 2 for p in positions)
            for pt in pts
        )
        return total / len(pts)
