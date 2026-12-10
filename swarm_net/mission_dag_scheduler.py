"""Deterministic Kahn topological-sort mission DAG scheduler."""

from dataclasses import dataclass
import heapq
import math
from typing import Iterable, Sequence


@dataclass(frozen=True)
class MissionSchedule:
    """Scheduled mission DAG result with topological order and critical path."""

    topo_order: list[int]
    earliest_start_s: list[float]
    makespan_s: float


def schedule_mission_dag(
    durations_s: Sequence[float],
    edges: Iterable[tuple[int, int]],
) -> MissionSchedule:
    """Schedule a mission task DAG and compute earliest-start times and makespan."""
    n = len(durations_s)
    for node, dur in enumerate(durations_s):
        if not math.isfinite(dur):
            raise ValueError(f"task {node} has non-finite duration")
        if dur < 0.0:
            raise ValueError(f"task {node} has negative duration {dur}")

    adj: list[list[int]] = [[] for _ in range(n)]
    indegree = [0] * n
    for u, v in edges:
        if u < 0 or u >= n:
            raise ValueError(f"node {u} out of bounds for {n} tasks")
        if v < 0 or v >= n:
            raise ValueError(f"node {v} out of bounds for {n} tasks")
        adj[u].append(v)
        indegree[v] += 1

    ready = [node for node, deg in enumerate(indegree) if deg == 0]
    heapq.heapify(ready)

    topo_order: list[int] = []
    earliest_start_s = [0.0] * n
    makespan_s = 0.0

    while ready:
        u = heapq.heappop(ready)
        topo_order.append(u)
        finish_u = earliest_start_s[u] + float(durations_s[u])
        if finish_u > makespan_s:
            makespan_s = finish_u
        for v in adj[u]:
            if finish_u > earliest_start_s[v]:
                earliest_start_s[v] = finish_u
            indegree[v] -= 1
            if indegree[v] == 0:
                heapq.heappush(ready, v)

    if len(topo_order) != n:
        raise ValueError("cycle detected in mission DAG")

    return MissionSchedule(
        topo_order=topo_order,
        earliest_start_s=earliest_start_s,
        makespan_s=makespan_s,
    )
