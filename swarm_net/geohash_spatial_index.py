"""Uniform planar grid for neighbor queries."""

from collections import defaultdict
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class GridConfig:
    cell_size_m: float


@dataclass(frozen=True)
class GridPoint:
    id: int
    x_m: float
    y_m: float


def validate_grid(
    config: GridConfig,
    points: list[GridPoint],
    radius_m: float,
) -> None:
    """Reject a bad cell size, non-finite coordinates, duplicate ids, or a bad radius."""
    if not math.isfinite(config.cell_size_m) or config.cell_size_m <= 0.0:
        raise ValueError("cell_size_m must be finite and > 0")
    seen: set[int] = set()
    for point in points:
        if not math.isfinite(point.x_m):
            raise ValueError("x_m must be finite")
        if not math.isfinite(point.y_m):
            raise ValueError("y_m must be finite")
        if point.id in seen:
            raise ValueError(f"duplicate id {point.id}")
        seen.add(point.id)
    if not math.isfinite(radius_m) or radius_m < 0.0:
        raise ValueError("radius_m must be finite and >= 0")


def neighbors(
    config: GridConfig,
    points: list[GridPoint],
    query_id: int,
    radius_m: float,
) -> list[int]:
    """Ids inside radius_m of query_id, nearest cells only, sorted ascending."""
    validate_grid(config, points, radius_m)
    query = next((point for point in points if point.id == query_id), None)
    if query is None:
        raise ValueError(f"unknown id {query_id}")

    def cell_of(x_m: float, y_m: float) -> tuple[int, int]:
        size = config.cell_size_m
        return (math.floor(x_m / size), math.floor(y_m / size))

    query_cell = cell_of(query.x_m, query.y_m)
    ring = int(math.ceil(radius_m / config.cell_size_m))
    cells: dict[tuple[int, int], list[GridPoint]] = defaultdict(list)
    for point in points:
        cells[cell_of(point.x_m, point.y_m)].append(point)

    ids: list[int] = []
    qx, qy = query_cell
    for cx in range(qx - ring, qx + ring + 1):
        for cy in range(qy - ring, qy + ring + 1):
            for point in cells.get((cx, cy), ()):
                if point.id == query_id:
                    continue
                dx = point.x_m - query.x_m
                dy = point.y_m - query.y_m
                if math.sqrt(dx * dx + dy * dy) <= radius_m:
                    ids.append(point.id)
    ids.sort()
    return ids
