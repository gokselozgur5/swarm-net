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


def test_higher_term_steps_down_old_leader() -> None:
    nodes = _make_cluster(3)
    req = nodes[0].start_election(now_s=1.0)
    assert nodes[0].handle_vote_response(nodes[1].handle_vote_request(req, now_s=1.0), now_s=1.0)
    assert nodes[0].role == RaftRole.LEADER

    # Higher-term heartbeat steps down old leader
    hb_resp = nodes[0].handle_heartbeat(HeartbeatRequest(term=2, leader_id="n2", now_s=1.5), now_s=1.5)
    assert not hb_resp.accepted
    assert nodes[0].role == RaftRole.FOLLOWER
    assert nodes[0].current_term == 2

    # Higher-term vote response also steps down a leader
    nodes[1].start_election(now_s=2.0)
    nodes[1].role = RaftRole.LEADER
    assert not nodes[1].handle_vote_response(VoteResponse(term=5, voter_id="n2", granted=False), now_s=2.0)
    assert nodes[1].role == RaftRole.FOLLOWER
    assert nodes[1].current_term == 5


def test_stale_term_vote_rejected() -> None:
    node = SwarmConsensusRaft(node_id="n0", config=RaftConfig(cluster_size=3), current_term=4)
    resp = node.handle_vote_request(VoteRequest(term=3, candidate_id="n1", now_s=1.0), now_s=1.0)
    assert not resp.granted
    assert resp.reason == "stale_term"
    assert resp.term == 4


def test_log_index_monotonicity_and_freshness() -> None:
    assert is_log_fresh(cand_term=2, cand_idx=1, local_term=1, local_idx=99)
    assert not is_log_fresh(cand_term=1, cand_idx=99, local_term=2, local_idx=1)
    assert is_log_fresh(cand_term=2, cand_idx=5, local_term=2, local_idx=5)

    follower = SwarmConsensusRaft(node_id="n1", config=RaftConfig(cluster_size=3), current_term=2)
    assert follower.handle_heartbeat(HeartbeatRequest(term=2, leader_id="n0", commit_index=5, now_s=1.0), now_s=1.0).accepted
    assert follower.commit_index == 5
    # Out-of-order lower commit_index must not regress commit_index
    assert follower.handle_heartbeat(HeartbeatRequest(term=2, leader_id="n0", commit_index=2, now_s=1.5), now_s=1.5).accepted
    assert follower.commit_index == 5
