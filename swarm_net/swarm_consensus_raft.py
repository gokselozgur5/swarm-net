"""Lightweight swarm leader election and term lease consensus."""

from __future__ import annotations

from collections.abc import Iterable
from dataclasses import dataclass, field
from enum import Enum
import math


class RaftRole(str, Enum):
    """Consensus state role for a swarm participant."""

    FOLLOWER = "follower"
    CANDIDATE = "candidate"
    LEADER = "leader"


def quorum_size(cluster_size: int) -> int:
    """Return strict majority quorum count for cluster_size."""
    if cluster_size < 1:
        raise ValueError("cluster_size must be >= 1")
    return (cluster_size // 2) + 1


def is_log_fresh(cand_term: int, cand_idx: int, local_term: int, local_idx: int) -> bool:
    """Return True if candidate log is at least as up to date as local log."""
    return (cand_term, cand_idx) >= (local_term, local_idx)


def _require_finite_now(now_s: float) -> None:
    if not math.isfinite(now_s):
        raise ValueError("now_s must be finite")


@dataclass(frozen=True)
class RaftConfig:
    """Timing and quorum configuration for Raft leader leases."""

    cluster_size: int
    election_timeout_s: float = 2.0
    heartbeat_interval_s: float = 0.5
    lease_duration_s: float = 1.5

    def __post_init__(self) -> None:
        quorum_size(self.cluster_size)
        timings = (self.election_timeout_s, self.heartbeat_interval_s, self.lease_duration_s)
        if not all(math.isfinite(t) and t > 0.0 for t in timings):
            raise ValueError("all timing parameters must be finite and > 0")
        if self.heartbeat_interval_s >= self.lease_duration_s:
            raise ValueError("heartbeat_interval_s must be < lease_duration_s")
        if self.heartbeat_interval_s >= self.election_timeout_s:
            raise ValueError("heartbeat_interval_s must be < election_timeout_s")


@dataclass(frozen=True)
class VoteRequest:
    """Election vote request sent by a candidate."""

    term: int
    candidate_id: str
    last_log_index: int = 0
    last_log_term: int = 0
    now_s: float = 0.0


@dataclass(frozen=True)
class VoteResponse:
    """Election vote reply from a cluster peer."""

    term: int
    voter_id: str
    granted: bool
    reason: str = ""


@dataclass(frozen=True)
class HeartbeatRequest:
    """Leader heartbeat carrying term and commit progress."""

    term: int
    leader_id: str
    commit_index: int = 0
    now_s: float = 0.0


@dataclass(frozen=True)
class HeartbeatResponse:
    """Follower acknowledgement extending leader lease."""

    term: int
    follower_id: str
    accepted: bool
    lease_until_s: float = 0.0
    sent_at_s: float = 0.0


@dataclass(frozen=True)
class LeaseStatus:
    """Snapshot of current node role and term lease validity."""

    role: RaftRole
    term: int
    leader_id: str | None
    has_active_lease: bool
    lease_remaining_s: float



@dataclass
class SwarmConsensusRaft:
    """Raft-inspired leader election node with split-brain term lease guard."""

    node_id: str
    config: RaftConfig
    role: RaftRole = RaftRole.FOLLOWER
    current_term: int = 0
    voted_for: str | None = None
    leader_id: str | None = None
    votes_received: set[str] = field(default_factory=set)
    last_heartbeat_s: float = 0.0
    last_heartbeat_sent_s: float | None = None
    heartbeat_grace_until_s: float = 0.0
    lease_expires_s: float = 0.0
    commit_index: int = 0
    last_log_index: int = 0
    last_log_term: int = 0

    def __post_init__(self) -> None:
        if not self.node_id or not self.node_id.strip():
            raise ValueError("node_id must be non-empty")

    def step_down(self, new_term: int) -> None:
        """Transition to follower at new_term and clear election/lease state."""
        if new_term > self.current_term:
            self.current_term = new_term
            self.voted_for = None
        self.role = RaftRole.FOLLOWER
        self.leader_id = None
        self.votes_received.clear()
        self.last_heartbeat_sent_s = None
        self.heartbeat_grace_until_s = 0.0
        self.lease_expires_s = 0.0

    def has_valid_lease(self, now_s: float) -> bool:
        """Return True if a leader term lease is currently active at now_s."""
        return self.leader_id is not None and now_s < self.lease_expires_s

    def is_election_due(self, now_s: float) -> bool:
        """Return True if a non-leader exceeded election_timeout_s."""
        _require_finite_now(now_s)
        if self.role == RaftRole.LEADER:
            return False
        return (now_s - self.last_heartbeat_s) >= self.config.election_timeout_s

    def _become_leader(self, now_s: float) -> None:
        self.role = RaftRole.LEADER
        self.leader_id = self.node_id
        self.last_heartbeat_s = now_s
        self.last_heartbeat_sent_s = None
        self.heartbeat_grace_until_s = now_s + self.config.lease_duration_s
        solo = quorum_size(self.config.cluster_size) == 1
        self.lease_expires_s = self.heartbeat_grace_until_s if solo else 0.0

    def _may_renew(self, now_s: float) -> bool:
        """Leader may heartbeat until a quorum lease or the promotion grace ends."""
        return self.has_valid_lease(now_s) or now_s < self.heartbeat_grace_until_s

    def start_election(self, now_s: float) -> VoteRequest:
        """Increment term, vote for self, and promote immediately if quorum is 1."""
        self.current_term += 1
        self.role = RaftRole.CANDIDATE
        self.voted_for = self.node_id
        self.leader_id = None
        self.last_heartbeat_sent_s = None
        self.lease_expires_s = 0.0
        self.votes_received = {self.node_id}
        self.last_heartbeat_s = now_s
        if quorum_size(self.config.cluster_size) == 1:
            self._become_leader(now_s)
        return VoteRequest(self.current_term, self.node_id, self.last_log_index, self.last_log_term, now_s)

    def handle_vote_request(self, req: VoteRequest, now_s: float) -> VoteResponse:
        """Evaluate a vote request at the receiver's local receipt time."""
        if self.has_valid_lease(now_s) and self.leader_id != req.candidate_id:
            return VoteResponse(self.current_term, self.node_id, False, "active_leader_lease")
        if req.term < self.current_term:
            return VoteResponse(self.current_term, self.node_id, False, "stale_term")
        if req.term > self.current_term:
            self.step_down(req.term)
        eligible = self.voted_for in (None, req.candidate_id)
        fresh = is_log_fresh(req.last_log_term, req.last_log_index, self.last_log_term, self.last_log_index)
        if eligible and fresh:
            self.voted_for = req.candidate_id
            self.last_heartbeat_s = now_s
            return VoteResponse(self.current_term, self.node_id, True, "granted")
        return VoteResponse(self.current_term, self.node_id, False, "rejected")

    def handle_vote_response(self, resp: VoteResponse, now_s: float) -> bool:
        """Count granted vote and promote to leader once majority quorum is met."""
        if resp.term > self.current_term:
            self.step_down(resp.term)
            return False
        if not resp.granted or self.role != RaftRole.CANDIDATE or resp.term != self.current_term:
            return False
        self.votes_received.add(resp.voter_id)
        if len(self.votes_received) >= quorum_size(self.config.cluster_size):
            self._become_leader(now_s)
            return True
        return False

    def issue_heartbeat(self, now_s: float) -> HeartbeatRequest:
        """Create a leader heartbeat if role is leader and lease is valid."""
        if self.role != RaftRole.LEADER:
            raise RuntimeError("only leader can issue heartbeats")
        if not self._may_renew(now_s):
            self.step_down(self.current_term)
            raise RuntimeError("leader lease expired; stepped down")
        self.last_heartbeat_sent_s = now_s
        return HeartbeatRequest(self.current_term, self.node_id, self.commit_index, now_s)

    def handle_heartbeat(self, req: HeartbeatRequest, now_s: float) -> HeartbeatResponse:
        """Update the follower lease using the local receipt time and advance the commit index."""
        if req.term < self.current_term:
            return HeartbeatResponse(self.current_term, self.node_id, False, 0.0)
        if req.term > self.current_term:
            self.step_down(req.term)
            self.last_heartbeat_s = now_s
            return HeartbeatResponse(self.current_term, self.node_id, False, 0.0)
        if self.role == RaftRole.LEADER:
            return HeartbeatResponse(self.current_term, self.node_id, False, 0.0)
        elif self.leader_id is not None and req.leader_id != self.leader_id:
            return HeartbeatResponse(self.current_term, self.node_id, False, 0.0)
        if self.role == RaftRole.CANDIDATE:
            self.role = RaftRole.FOLLOWER
            self.votes_received.clear()
        if self.role != RaftRole.LEADER:
            self.leader_id = req.leader_id
        self.last_heartbeat_s = now_s
        self.lease_expires_s = now_s + self.config.lease_duration_s
        self.commit_index = max(self.commit_index, req.commit_index)
        return HeartbeatResponse(
            self.current_term, self.node_id, True, self.lease_expires_s, req.now_s
        )

    def handle_heartbeat_response(self, resp: HeartbeatResponse) -> bool:
        """Step down on a higher-term heartbeat reply; return True if ack is valid."""
        if resp.term > self.current_term:
            self.step_down(resp.term)
            return False
        return resp.accepted and self.role == RaftRole.LEADER and resp.term == self.current_term

    def renew_lease(
        self,
        ack_ids: Iterable[str | HeartbeatResponse],
        now_s: float,
        sent_at_s: float | None = None,
    ) -> bool:
        """Extend leader lease anchored at heartbeat send time when quorum acknowledges."""
        if self.role != RaftRole.LEADER:
            return False
        if not self._may_renew(now_s):
            self.step_down(self.current_term)
            return False
        voters = {self.node_id}
        highest_term = self.current_term
        reply_sent: list[float] = []
        for item in ack_ids:
            if isinstance(item, HeartbeatResponse):
                if item.term > highest_term:
                    highest_term = item.term
                elif item.accepted and item.term == self.current_term and item.follower_id:
                    voters.add(item.follower_id)
                    reply_sent.append(item.sent_at_s)
            elif item:
                voters.add(item)
        if highest_term > self.current_term:
            self.step_down(highest_term)
            return False
        if len(voters) < quorum_size(self.config.cluster_size):
            return False
        anchor_s: float | None
        if sent_at_s is not None:
            anchor_s = sent_at_s
        elif reply_sent:
            anchor_s = min(reply_sent)
        else:
            anchor_s = self.last_heartbeat_sent_s
        if anchor_s is None:
            return False
        anchor_s = min(anchor_s, now_s)
        new_expiry = anchor_s + self.config.lease_duration_s
        if new_expiry <= now_s:
            return False
        self.last_heartbeat_s = anchor_s
        self.lease_expires_s = max(self.lease_expires_s, new_expiry)
        return True

    def check_lease_expiry(self, now_s: float) -> bool:
        """Step down leader if its term lease expired to prevent split-brain."""
        if self.role == RaftRole.LEADER and not self._may_renew(now_s):
            self.step_down(self.current_term)
            return True
        return False

    def can_serve_read(self, now_s: float) -> bool:
        """Return True only when this node is leader with an active lease."""
        return self.role == RaftRole.LEADER and self.has_valid_lease(now_s)

    def tick(self, now_s: float) -> bool:
        """Advance node timers: step down expired leader or trigger due election."""
        _require_finite_now(now_s)
        if self.role == RaftRole.LEADER:
            return self.check_lease_expiry(now_s)
        if self.is_election_due(now_s):
            self.start_election(now_s)
            return True
        return False

    def lease_status(self, now_s: float) -> LeaseStatus:
        """Return immutable lease and role telemetry snapshot at now_s."""
        active = self.has_valid_lease(now_s)
        remaining = max(0.0, self.lease_expires_s - now_s) if active else 0.0
        return LeaseStatus(self.role, self.current_term, self.leader_id, active, remaining)
