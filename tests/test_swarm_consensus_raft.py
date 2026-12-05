"""Unit tests for lightweight swarm leader election and term lease consensus."""

import pytest

from swarm_net.swarm_consensus_raft import (
    HeartbeatRequest,
    RaftConfig,
    RaftRole,
    SwarmConsensusRaft,
    VoteRequest,
    VoteResponse,
    quorum_size,
)


def test_config_quorum_and_node_validation() -> None:
    assert quorum_size(1) == 1 and quorum_size(3) == 2 and quorum_size(4) == 3
    with pytest.raises(ValueError):
        quorum_size(0)
    with pytest.raises(ValueError):
        RaftConfig(cluster_size=3, heartbeat_interval_s=1.5, lease_duration_s=1.5)
    with pytest.raises(ValueError):
        RaftConfig(cluster_size=3, election_timeout_s=float("nan"))
    with pytest.raises(ValueError):
        RaftConfig(cluster_size=3, heartbeat_interval_s=2.0, election_timeout_s=2.0)
    with pytest.raises(ValueError):
        SwarmConsensusRaft("   ", RaftConfig(cluster_size=3))


def test_single_node_and_quorum_election_with_log_freshness() -> None:
    solo = SwarmConsensusRaft("n1", RaftConfig(cluster_size=1))
    solo.start_election(now_s=1.0)
    assert solo.role == RaftRole.LEADER and solo.can_serve_read(1.5)

    cfg = RaftConfig(cluster_size=3)
    n1 = SwarmConsensusRaft("n1", cfg, last_log_index=5, last_log_term=2)
    n2 = SwarmConsensusRaft("n2", cfg, last_log_index=6, last_log_term=2)
    n3 = SwarmConsensusRaft("n3", cfg, last_log_index=4, last_log_term=1)

    req = n1.start_election(now_s=2.0)
    assert n1.role == RaftRole.CANDIDATE and req.term == 1
    assert not n2.handle_vote_request(req).granted
    resp3 = n3.handle_vote_request(req)
    assert resp3.granted
    assert not n1.handle_vote_response(VoteResponse(1, "n1", True), now_s=2.1)
    assert n1.handle_vote_response(resp3, now_s=2.2)
    assert n1.role == RaftRole.LEADER and n1.leader_id == "n1"
