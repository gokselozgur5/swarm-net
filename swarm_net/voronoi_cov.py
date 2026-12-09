"""Lloyd Voronoi centroidal coverage control on a bounded 2D grid."""
from __future__ import annotations

import math
from typing import Sequence


Point2D = tuple[float, float]


class VoronoiCoverage:
    """Discrete Lloyd algorithm for multi-agent Voronoi coverage."""

    def __init__(self, width: float, height: float, resolution: int = 20) -> None:
        if (
            not math.isfinite(width)
            or not math.isfinite(height)
            or width <= 0
            or height <= 0
            or resolution < 2
        ):
            raise ValueError("width, height must be positive finite and resolution >= 2")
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
    def _sq_dist(pt: Point2D, pos: Point2D) -> float:
        if not (math.isfinite(pos[0]) and math.isfinite(pos[1])):
            return math.inf
        return (pt[0] - pos[0]) ** 2 + (pt[1] - pos[1]) ** 2

    def _clamp(self, pos: Point2D) -> Point2D:
        if not (math.isfinite(pos[0]) and math.isfinite(pos[1])):
            return pos
        return (
            min(max(pos[0], 0.0), self.width),
            min(max(pos[1], 0.0), self.height),
        )

    @classmethod
    def _nearest_index(cls, pt: Point2D, positions: Sequence[Point2D]) -> int:
        return min(
            range(len(positions)),
            key=lambda i: cls._sq_dist(pt, positions[i]),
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
            (sx / c, sy / c) if c > 0 else self._clamp(positions[i])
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
            min(self._sq_dist(pt, p) for p in positions)
            for pt in pts
        )
        return total / len(pts)
