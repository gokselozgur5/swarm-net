"""Quorum leader election and state synchronization under mesh partitions."""

from __future__ import annotations

import math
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

    def receive_vote_request(self, term: int, candidate_id: str, candidate_version: int) -> bool:
        """Grant vote if term is current and candidate state is at least as fresh."""
        if not math.isfinite(term):
            raise ValueError("term must be finite")
        if term < self.term:
            return False
        if term > self.term:
            self._step_down(term)
        if not math.isfinite(candidate_version) or not math.isfinite(self.state_version):
            raise ValueError("state version must be finite")
        up_to_date = candidate_version >= self.state_version
        if up_to_date and self.voted_for in (None, candidate_id):
            self.voted_for = candidate_id
            return True
        return False

    def receive_vote_response(self, term: int, voter_id: str, granted: bool) -> bool:
        """Record vote and promote to leader once quorum is reached."""
        if term > self.term:
            self._step_down(term)
            return False
        if not granted or self.role != NodeRole.CANDIDATE or term != self.term:
            return False
        self.votes_received.add(voter_id)
        if len(self.votes_received) >= quorum_size(self.cluster_size):
            self.role = NodeRole.LEADER
            self.leader_id = self.node_id
            return True
        return False

    def receive_heartbeat(self, term: int, leader_id: str) -> bool:
        """Accept leader heartbeat if term is at least current."""
        if not math.isfinite(term):
            raise ValueError("term must be finite")
        if term < self.term:
            return False
        if term > self.term:
            self._step_down(term)
            return False
        if self.role == NodeRole.LEADER:
            return leader_id == self.node_id
        if self.leader_id is not None and leader_id != self.leader_id:
            return False
        if self.role == NodeRole.CANDIDATE:
            self.role = NodeRole.FOLLOWER
            self.votes_received.clear()
        self.leader_id = leader_id
        return True

    def propose_state(self, updates: dict[str, Any], reachable_peers: int) -> bool:
        """Apply state update only if this node is leader with active quorum."""
        if self.role != NodeRole.LEADER:
            return False
        if not math.isfinite(reachable_peers):
            raise ValueError("reachable_peers must be finite")
        if reachable_peers + 1 < quorum_size(self.cluster_size):
            self._step_down(self.term)
            return False
        self.state.update(updates)
        self.state_version += 1
        return True

    def sync_state(
        self, term: int, version: int, state: dict[str, Any], *, sender_id: str | None = None,
    ) -> bool:
        """Adopt a snapshot from the recognized leader without rolling back its version."""
        if term > self.term:
            self._step_down(term)
        if term != self.term or sender_id is None or sender_id != self.leader_id:
            return False
        if not math.isfinite(version) or not math.isfinite(self.state_version):
            raise ValueError("state version must be finite")
        if version < self.state_version or (version == self.state_version and state == self.state):
            return False
        self.state = dict(state)
        self.state_version = version
        return True

    def _step_down(self, new_term: int) -> None:
        """Become a follower, retaining the vote for the current term."""
        if new_term > self.term:
            self.voted_for = None
        self.term = new_term
        self.role = NodeRole.FOLLOWER
        self.leader_id = None
        self.votes_received.clear()
