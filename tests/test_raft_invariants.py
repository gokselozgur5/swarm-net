"""Deterministic invariant and boundary tests for Raft consensus."""

from __future__ import annotations

import pytest

from swarm_net.swarm_consensus_raft import (
    HeartbeatRequest,
    HeartbeatResponse,
    RaftConfig,
    RaftRole,
    SwarmConsensusRaft,
    VoteRequest,
    VoteResponse,
    is_log_fresh,
    quorum_size,
)


def _make_cluster(n: int) -> list[SwarmConsensusRaft]:
    cfg = RaftConfig(cluster_size=n)
    return [SwarmConsensusRaft(node_id=f"n{i}", config=cfg) for i in range(n)]


def test_quorum_majority_requirement() -> None:
    assert quorum_size(1) == 1
    assert quorum_size(2) == 2
    assert quorum_size(3) == 2
    assert quorum_size(4) == 3
    assert quorum_size(5) == 3
    with pytest.raises(ValueError, match="cluster_size"):
        quorum_size(0)


def test_at_most_one_leader_per_term() -> None:
    nodes = _make_cluster(3)
    req0 = nodes[0].start_election(now_s=1.0)
    req1 = nodes[1].start_election(now_s=1.0)

    # n2 votes for n0 first; n1 cannot reach quorum in term 1
    assert nodes[0].handle_vote_response(nodes[2].handle_vote_request(req0, now_s=1.0), now_s=1.0)
    assert not nodes[1].handle_vote_response(nodes[2].handle_vote_request(req1, now_s=1.0), now_s=1.0)

    leaders_t1 = [n for n in nodes if n.role == RaftRole.LEADER and n.current_term == 1]
    assert [n.node_id for n in leaders_t1] == ["n0"]
