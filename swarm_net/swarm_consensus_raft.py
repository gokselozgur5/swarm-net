"""Lightweight swarm leader election and term lease consensus."""

from __future__ import annotations

from dataclasses import dataclass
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

