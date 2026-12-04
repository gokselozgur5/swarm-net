"""Quorum leader election and state synchronization under mesh partitions."""

from __future__ import annotations

from dataclasses import dataclass, field
from enum import Enum
from typing import Any


class NodeRole(str, Enum):
    """Consensus role for a swarm node."""

    FOLLOWER = "follower"
    CANDIDATE = "candidate"
    LEADER = "leader"


def quorum_size(total_nodes: int) -> int:
    """Return strict majority quorum size for a cluster."""
    if total_nodes <= 0:
        raise ValueError("total_nodes must be positive")
    return (total_nodes // 2) + 1


@dataclass
class ConsensusNode:
    """Term-based quorum consensus node with partition-safe state sync."""

    node_id: str
    cluster_size: int
    term: int = 0
    role: NodeRole = NodeRole.FOLLOWER
    voted_for: str | None = None
    leader_id: str | None = None
    state_version: int = 0
    state: dict[str, Any] = field(default_factory=dict)
    votes_received: set[str] = field(default_factory=set)

    def start_election(self) -> tuple[int, str, int]:
        """Transition to candidate, increment term, and vote for self."""
        self.term += 1
        self.role = NodeRole.CANDIDATE
        self.voted_for = self.node_id
        self.leader_id = None
        self.votes_received = {self.node_id}
        if len(self.votes_received) >= quorum_size(self.cluster_size):
            self.role = NodeRole.LEADER
            self.leader_id = self.node_id
        return (self.term, self.node_id, self.state_version)
