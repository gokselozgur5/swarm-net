"""Kruskal Minimum Spanning Tree radio backbone builder over 3D UAV positions."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class MstEdge:
    u: int
    v: int
    distance_m: float


@dataclass(frozen=True)
class MstTopology:
    edges: list[MstEdge]
    total_weight_m: float
    component_count: int


def _validate(positions: list[tuple[float, float, float]], max_range_m: float) -> None:
    if not math.isfinite(max_range_m) or max_range_m <= 0.0:
        raise ValueError("max_range_m must be finite and positive")
    for idx, pos in enumerate(positions):
        if len(pos) != 3 or not all(math.isfinite(c) for c in pos):
            raise ValueError(f"position at index {idx} must have 3 finite coordinates")


def build_mst(
    positions: list[tuple[float, float, float]],
    max_range_m: float,
) -> MstTopology:
    """Build a Kruskal MST radio backbone gated by max_range_m."""
    _validate(positions, max_range_m)
    n = len(positions)
    if n == 0:
        return MstTopology(edges=[], total_weight_m=0.0, component_count=0)

    candidates: list[MstEdge] = []
    for i in range(n):
        xi, yi, zi = positions[i]
        for j in range(i + 1, n):
            xj, yj, zj = positions[j]
            dist = math.sqrt((xi - xj) ** 2 + (yi - yj) ** 2 + (zi - zj) ** 2)
            if dist <= max_range_m:
                candidates.append(MstEdge(u=i, v=j, distance_m=dist))
    candidates.sort(key=lambda e: (e.distance_m, e.u, e.v))

    parent = list(range(n))

    def find(x: int) -> int:
        while parent[x] != x:
            parent[x] = parent[parent[x]]
            x = parent[x]
        return x

    edges: list[MstEdge] = []
    total_weight = 0.0
    for edge in candidates:
        ra, rb = find(edge.u), find(edge.v)
        if ra != rb:
            parent[rb] = ra
            edges.append(edge)
            total_weight += edge.distance_m
    return MstTopology(edges=edges, total_weight_m=total_weight, component_count=n - len(edges))
