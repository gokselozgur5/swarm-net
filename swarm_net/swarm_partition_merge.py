"""Swarm network partition detector and deterministic sub-swarm rejoin planner."""

from __future__ import annotations

import math
from collections import deque
from dataclasses import dataclass, field


@dataclass(frozen=True)
class PartitionMergeConfig:
    """Configuration for partition detection and rejoin planning."""

    max_components: int = 16


@dataclass(frozen=True)
class SubSwarm:
    """A connected sub-swarm component with its deterministic leader."""

    leader_id: int
    members: list[int]


@dataclass(frozen=True)
class RejoinPlan:
    """Deterministic partition detection and rejoin plan."""

    is_partitioned: bool
    components: list[SubSwarm] = field(default_factory=list)
    primary_leader: int | None = None
    rejoin_targets: list[tuple[int, int]] = field(default_factory=list)


def plan_partition_merge(
    nodes: list[int],
    edges: list[tuple[int, int]],
    config: PartitionMergeConfig | None = None,
) -> RejoinPlan:
    """Detect network partitions and plan deterministic sub-swarm rejoins."""
    cfg = config or PartitionMergeConfig()
    node_set = sorted(set(nodes))
    if not node_set:
        return RejoinPlan(is_partitioned=False)
    adj: dict[int, list[int]] = {n: [] for n in node_set}
    for u, v in edges:
        if u != v and u in adj and v in adj:
            adj[u].append(v)
            adj[v].append(u)
    visited: set[int] = set()
    components: list[SubSwarm] = []
    for start in node_set:
        if start in visited:
            continue
        visited.add(start)
        queue = deque([start])
        members: list[int] = []
        while queue:
            cur = queue.popleft()
            members.append(cur)
            for nxt in adj[cur]:
                if nxt not in visited:
                    visited.add(nxt)
                    queue.append(nxt)
        members.sort()
        components.append(SubSwarm(leader_id=members[0], members=members))
    components.sort(key=lambda c: (-len(c.members), c.leader_id))
    if not math.isfinite(cfg.max_components):
        raise ValueError("max_components must be finite")
    components = components[: max(1, cfg.max_components)]
    primary = components[0].leader_id
    rejoin_targets = [(c.leader_id, primary) for c in components[1:]]
    return RejoinPlan(
        is_partitioned=len(components) > 1,
        components=components,
        primary_leader=primary,
        rejoin_targets=rejoin_targets,
    )
