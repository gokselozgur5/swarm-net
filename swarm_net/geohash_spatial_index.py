"""2D uniform spatial-grid hash index for fast radius neighbor queries."""

from __future__ import annotations

import math
from collections import defaultdict


class GeohashSpatialIndex:
    """2D uniform spatial-grid hash index."""

    def __init__(self, cell_size: float) -> None:
        if not math.isfinite(cell_size) or cell_size <= 0.0:
            raise ValueError("cell_size must be positive and finite")
        self.cell_size = float(cell_size)
        self._cells: dict[tuple[int, int], list[tuple[int, float, float]]] = defaultdict(list)

    def _cell_coords(self, x: float, y: float) -> tuple[int, int]:
        if not math.isfinite(x) or not math.isfinite(y):
            raise ValueError("coordinates must be finite")
        return (math.floor(x / self.cell_size), math.floor(y / self.cell_size))

    def insert(self, node_id: int, x: float, y: float) -> None:
        """Insert a node position into the spatial grid."""
        key = self._cell_coords(x, y)
        self._cells[key].append((node_id, float(x), float(y)))

    def clear(self) -> None:
        """Remove all indexed points."""
        self._cells.clear()

    def query_radius(self, x: float, y: float, radius: float) -> list[int]:
        """Return sorted node IDs within Euclidean distance `radius` of `(x, y)`."""
        if not math.isfinite(radius) or radius < 0.0:
            raise ValueError("radius must be non-negative and finite")
        cx, cy = self._cell_coords(x, y)
        span = math.ceil(radius / self.cell_size)
        r2 = radius * radius
        hits: list[int] = []
        for dx in range(-span, span + 1):
            for dy in range(-span, span + 1):
                for node_id, px, py in self._cells.get((cx + dx, cy + dy), ()):
                    if (px - x) ** 2 + (py - y) ** 2 <= r2:
                        hits.append(node_id)
        hits.sort()
        return hits
