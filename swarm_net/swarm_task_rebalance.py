"""Task migration and dropout reassignment optimizer for heterogeneous UAV swarms."""

from dataclasses import dataclass
import math
from typing import List


@dataclass
class RebalanceNode:
    id: int
    capacity: float
    load: float
    alive: bool


@dataclass
class RebalanceTask:
    id: int
    owner: int
    weight: float


@dataclass
class TaskMigration:
    task_id: int
    from_node: int
    to_node: int


def _validate(nodes: List[RebalanceNode], tasks: List[RebalanceTask], threshold: float) -> None:
    if not nodes:
        raise ValueError("empty fleet")
    if not any(n.alive for n in nodes):
        raise ValueError("no alive nodes")
    if not math.isfinite(threshold) or threshold < 0.0:
        raise ValueError("invalid threshold")
    for n in nodes:
        if not math.isfinite(n.capacity) or not math.isfinite(n.load) or n.capacity < 0.0 or n.load < 0.0:
            raise ValueError("invalid node value")
        if n.alive and n.capacity == 0.0:
            raise ValueError("zero capacity")
    for t in tasks:
        if not math.isfinite(t.weight) or t.weight < 0.0:
            raise ValueError("invalid task weight")


def swarm_task_rebalance(
    nodes: List[RebalanceNode],
    tasks: List[RebalanceTask],
    imbalance_threshold: float = 0.2,
) -> List[TaskMigration]:
    _validate(nodes, tasks, imbalance_threshold)
    alive = [RebalanceNode(n.id, n.capacity, n.load, n.alive) for n in nodes if n.alive]
    migrations: List[TaskMigration] = []

    def least_loaded_idx() -> int:
        return min(range(len(alive)), key=lambda i: alive[i].load / alive[i].capacity)

    for task in tasks:
        if not any(n.id == task.owner for n in alive):
            dst = least_loaded_idx()
            alive[dst].load += task.weight
            migrations.append(TaskMigration(task.id, task.owner, alive[dst].id))

    if len(alive) > 1:
        for task in tasks:
            src = next((i for i, n in enumerate(alive) if n.id == task.owner), None)
            if src is None:
                continue
            dst = least_loaded_idx()
            src_ratio = alive[src].load / alive[src].capacity
            dst_ratio = alive[dst].load / alive[dst].capacity
            if src != dst and (src_ratio - dst_ratio) > imbalance_threshold:
                alive[src].load = max(0.0, alive[src].load - task.weight)
                alive[dst].load += task.weight
                migrations.append(TaskMigration(task.id, alive[src].id, alive[dst].id))

    return migrations
