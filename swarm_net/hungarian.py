"""Optimal task-to-drone assignment solver using the Hungarian algorithm."""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Sequence


@dataclass(frozen=True)
class AssignmentResult:
    """Result of an optimal task-to-drone assignment."""

    assignments: tuple[tuple[int, int], ...]
    total_cost: float


def _hungarian_square(cost: list[list[float]]) -> list[int]:
    """Solve square assignment problem in O(n^3) time; returns row -> col."""
    n = len(cost)
    u = [0.0] * (n + 1)
    v = [0.0] * (n + 1)
    p = [0] * (n + 1)
    way = [0] * (n + 1)
    for i in range(1, n + 1):
        p[0] = i
        j0 = 0
        minv = [float("inf")] * (n + 1)
        used = [False] * (n + 1)
        while True:
            used[j0] = True
            i0 = p[j0]
            delta = float("inf")
            j1 = 0
            for j in range(1, n + 1):
                if not used[j]:
                    cur = cost[i0 - 1][j - 1] - u[i0] - v[j]
                    if cur < minv[j]:
                        minv[j] = cur
                        way[j] = j0
                    if minv[j] < delta:
                        delta = minv[j]
                        j1 = j
            for j in range(n + 1):
                if used[j]:
                    u[p[j]] += delta
                    v[j] -= delta
                else:
                    minv[j] -= delta
            j0 = j1
            if p[j0] == 0:
                break
        while True:
            j1 = way[j0]
            p[j0] = p[j1]
            j0 = j1
            if j0 == 0:
                break
    ans = [-1] * n
    for j in range(1, n + 1):
        if p[j] > 0:
            ans[p[j] - 1] = j - 1
    return ans


def solve_assignment(cost_matrix: Sequence[Sequence[float]]) -> AssignmentResult:
    """Find minimum-cost task-to-drone assignment for any rectangular matrix."""
    if not cost_matrix or not cost_matrix[0]:
        return AssignmentResult(assignments=(), total_cost=0.0)
    rows = len(cost_matrix)
    cols = len(cost_matrix[0])
    if any(len(row) != cols for row in cost_matrix):
        raise ValueError("cost_matrix must be rectangular")
    size = max(rows, cols)
    padded = [[0.0] * size for _ in range(size)]
    for r in range(rows):
        for c in range(cols):
            val = float(cost_matrix[r][c])
            if not math.isfinite(val):
                raise ValueError("cost_matrix entries must be finite")
            padded[r][c] = val
    row_to_col = _hungarian_square(padded)
    pairs = tuple(
        (r, row_to_col[r])
        for r in range(rows)
        if row_to_col[r] < cols
    )
    total = sum(float(cost_matrix[r][c]) for r, c in pairs)
    return AssignmentResult(assignments=pairs, total_cost=total)

