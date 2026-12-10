"""2D 4-connected risk/elevation-weighted grid shortest-path Dijkstra solver."""

from __future__ import annotations

import heapq
import math
from typing import List, Sequence, Tuple

Coord = Tuple[int, int]


def weighted_grid_dijkstra(
    grid: Sequence[Sequence[float]],
    start: Coord,
    goal: Coord,
) -> Tuple[List[Coord], float]:
    """Return ``(path, total_cost)`` for the lowest-cost 4-connected path.

    Cells with ``math.inf`` are treated as impassable obstacles.
    Raises ``ValueError`` on empty/ragged grids, negative/NaN costs,
    out-of-bounds or blocked endpoints, or unreachable goals.
    """
    if not grid or not grid[0]:
        raise ValueError("grid must be non-empty")
    rows, cols = len(grid), len(grid[0])
    for row in grid:
        if len(row) != cols:
            raise ValueError("grid must be rectangular")
        for cell in row:
            if math.isnan(cell) or cell < 0.0:
                raise ValueError("grid costs must be non-negative and not NaN")
    sr, sc = start
    gr, gc = goal
    if not (0 <= sr < rows and 0 <= sc < cols and 0 <= gr < rows and 0 <= gc < cols):
        raise ValueError("start or goal is out of bounds")
    if not math.isfinite(grid[sr][sc]) or not math.isfinite(grid[gr][gc]):
        raise ValueError("start or goal cell is blocked")

    dist = [[math.inf] * cols for _ in range(rows)]
    prev: List[List[Coord | None]] = [[None] * cols for _ in range(rows)]
    dist[sr][sc] = 0.0
    heap: List[Tuple[float, Coord]] = [(0.0, start)]

    while heap:
        cost, (r, c) = heapq.heappop(heap)
        if (r, c) == goal:
            path: List[Coord] = []
            cur: Coord | None = goal
            while cur is not None:
                path.append(cur)
                cur = prev[cur[0]][cur[1]]
            path.reverse()
            return path, cost
        if cost > dist[r][c]:
            continue
        for dr, dc in ((-1, 0), (1, 0), (0, -1), (0, 1)):
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and math.isfinite(grid[nr][nc]):
                ncost = cost + grid[nr][nc]
                if ncost < dist[nr][nc]:
                    dist[nr][nc] = ncost
                    prev[nr][nc] = (r, c)
                    heapq.heappush(heap, (ncost, (nr, nc)))
    raise ValueError("goal is unreachable from start")
