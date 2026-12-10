"""Cost-gated greedy UAV-to-task bipartite matcher."""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence


@dataclass(frozen=True)
class TaskAssignment:
    """Single UAV-to-task assignment produced by the matcher."""

    uav_idx: int
    task_idx: int
    cost: float


@dataclass(frozen=True)
class MatchResult:
    """Complete matching output including total cost and unassigned tasks."""

    assignments: list[TaskAssignment]
    total_cost: float
    unassigned_tasks: list[int]


def greedy_match(
    cost_matrix: Sequence[Sequence[float]],
    max_cost: float | None = None,
) -> MatchResult:
    """Greedily assign UAVs to tasks in ascending cost order with optional gating."""
    if max_cost is not None and (not math.isfinite(max_cost) or max_cost <= 0.0):
        raise ValueError("max_cost must be finite and strictly positive")
    if not cost_matrix:
        return MatchResult(assignments=[], total_cost=0.0, unassigned_tasks=[])

    n_tasks = len(cost_matrix[0])
    edges: list[tuple[float, int, int]] = []
    for u, row in enumerate(cost_matrix):
        if len(row) != n_tasks:
            raise ValueError("cost matrix rows must have equal length")
        for t, cost in enumerate(row):
            if not math.isfinite(cost):
                raise ValueError("cost matrix contains NaN or infinite values")
            if cost < 0.0:
                raise ValueError("cost matrix contains negative values")
            if max_cost is None or cost <= max_cost:
                edges.append((float(cost), u, t))

    edges.sort()
    uav_used = [False] * len(cost_matrix)
    task_used = [False] * n_tasks
    assignments: list[TaskAssignment] = []
    total_cost = 0.0

    for cost, u, t in edges:
        if not uav_used[u] and not task_used[t]:
            uav_used[u] = True
            task_used[t] = True
            total_cost += cost
            assignments.append(TaskAssignment(uav_idx=u, task_idx=t, cost=cost))

    unassigned = [t for t, used in enumerate(task_used) if not used]
    return MatchResult(assignments=assignments, total_cost=total_cost, unassigned_tasks=unassigned)
