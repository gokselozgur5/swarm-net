"""Unit tests for lightweight swarm leader election and term lease consensus."""

import pytest

from swarm_net.swarm_consensus_raft import (
    HeartbeatRequest,
    HeartbeatResponse,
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
    assert not n2.handle_vote_request(req, now_s=2.0).granted
    resp3 = n3.handle_vote_request(req, now_s=2.0)
    assert resp3.granted
    assert not n1.handle_vote_response(VoteResponse(1, "n1", True), now_s=2.1)
    assert n1.handle_vote_response(resp3, now_s=2.2)
    assert n1.role == RaftRole.LEADER and n1.leader_id == "n1"


def test_split_brain_lease_guard_blocks_premature_votes() -> None:
    cfg = RaftConfig(cluster_size=3, election_timeout_s=2.0, heartbeat_interval_s=0.5, lease_duration_s=1.5)
    follower = SwarmConsensusRaft("n2", cfg)
    follower.current_term = 2
    follower.role = RaftRole.FOLLOWER
    follower.leader_id = "n1"
    hb = HeartbeatRequest(term=2, leader_id="n1", commit_index=4, now_s=10.0)
    ack = follower.handle_heartbeat(hb, now_s=10.0)
    assert ack.accepted and follower.commit_index == 4
    assert follower.has_valid_lease(11.0)

    disrupt = follower.handle_vote_request(VoteRequest(term=3, candidate_id="n3", now_s=11.0), now_s=11.0)
    assert not disrupt.granted and disrupt.reason == "active_leader_lease"

    after_lease = follower.handle_vote_request(VoteRequest(term=3, candidate_id="n3", now_s=11.6), now_s=11.6)
    assert after_lease.granted and follower.voted_for == "n3"


def test_heartbeat_renewal_read_guard_and_tick_step_down() -> None:
    cfg = RaftConfig(cluster_size=3, election_timeout_s=2.0, heartbeat_interval_s=0.5, lease_duration_s=1.5)
    leader = SwarmConsensusRaft("n1", cfg)
    leader.start_election(now_s=1.0)
    assert leader.handle_vote_response(VoteResponse(1, "n2", True), now_s=1.1)
    leader.commit_index = 7

    hb = leader.issue_heartbeat(now_s=1.5)
    assert hb.term == 1 and hb.commit_index == 7
    assert not leader.renew_lease(ack_ids=[], now_s=1.6)
    assert leader.renew_lease(ack_ids=["n2"], now_s=1.6)
    status = leader.lease_status(now_s=2.6)
    assert status.has_active_lease and status.lease_remaining_s == pytest.approx(0.4)
    assert leader.can_serve_read(now_s=2.6)

    assert leader.tick(now_s=3.2)
    assert leader.role == RaftRole.FOLLOWER and not leader.can_serve_read(3.2)
    with pytest.raises(RuntimeError):
        leader.issue_heartbeat(now_s=3.2)

    follower = SwarmConsensusRaft("n3", cfg, last_heartbeat_s=0.0)
    assert follower.tick(now_s=2.0) and follower.role == RaftRole.CANDIDATE


def test_leader_ignores_equal_term_rogue_heartbeat() -> None:
    cfg = RaftConfig(cluster_size=3)
    leader = SwarmConsensusRaft("n1", cfg)
    leader.start_election(now_s=1.0)
    assert leader.handle_vote_response(VoteResponse(1, "n2", True), now_s=1.1)
    assert leader.role == RaftRole.LEADER and leader.commit_index == 0

    rogue = HeartbeatRequest(term=1, leader_id="rogue", commit_index=99, now_s=0.2)
    ack = leader.handle_heartbeat(rogue, now_s=rogue.now_s)
    assert not ack.accepted
    assert leader.role == RaftRole.LEADER
    assert leader.leader_id == "n1"
    assert leader.commit_index == 0


def test_follower_timers_use_local_receipt_time() -> None:
    cfg = RaftConfig(cluster_size=3)
    follower = SwarmConsensusRaft("b", cfg)
    hb = HeartbeatRequest(term=0, leader_id="a", commit_index=0, now_s=0.5)
    assert follower.handle_heartbeat(hb, now_s=10.0).accepted
    assert follower.last_heartbeat_s == 10.0
    request = VoteRequest(term=1, candidate_id="c", now_s=1000.0)
    assert not follower.handle_vote_request(request, now_s=10.1).granted
    local_expiry = 10.0 + cfg.lease_duration_s
    assert follower.handle_vote_request(request, now_s=local_expiry + 0.1).granted
    assert follower.last_heartbeat_s == local_expiry + 0.1


def test_higher_term_heartbeat_step_down_resets_election_timer() -> None:
    cfg = RaftConfig(cluster_size=3, election_timeout_s=2.0, lease_duration_s=1.5)
    leader = SwarmConsensusRaft("a", cfg)
    voter = SwarmConsensusRaft("b", cfg)
    follower = SwarmConsensusRaft("c", cfg, last_heartbeat_s=0.0)

    req = leader.start_election(now_s=2.0)
    resp = voter.handle_vote_request(req, now_s=2.0)
    assert leader.handle_vote_response(resp, now_s=2.0)

    first_hb = leader.issue_heartbeat(now_s=2.5)
    first_ack = follower.handle_heartbeat(first_hb, now_s=2.5)
    assert not first_ack.accepted
    assert follower.current_term == 1
    assert follower.leader_id is None
    assert follower.last_heartbeat_s == 2.5

    assert not follower.tick(now_s=2.6)
    assert follower.role == RaftRole.FOLLOWER
    assert follower.current_term == 1

    second_hb = leader.issue_heartbeat(now_s=3.0)
    second_ack = follower.handle_heartbeat(second_hb, now_s=3.0)
    assert second_ack.accepted
    assert follower.leader_id == "a"


def test_renew_lease_anchors_at_heartbeat_send_time() -> None:
    cfg = RaftConfig(cluster_size=3, election_timeout_s=2.0, heartbeat_interval_s=0.5, lease_duration_s=1.5)
    a, b, c = SwarmConsensusRaft("a", cfg), SwarmConsensusRaft("b", cfg), SwarmConsensusRaft("c", cfg)

    vote_req = a.start_election(now_s=9.0)
    assert a.handle_vote_response(b.handle_vote_request(vote_req, now_s=9.0), now_s=9.0)
    assert c.handle_vote_request(vote_req, now_s=9.0).granted

    hb1 = a.issue_heartbeat(now_s=9.5)
    assert b.handle_heartbeat(hb1, now_s=9.5).accepted
    assert c.handle_heartbeat(hb1, now_s=9.5).accepted
    assert a.renew_lease(["b", "c"], now_s=9.5)

    hb2 = a.issue_heartbeat(now_s=10.0)
    assert b.handle_heartbeat(hb2, now_s=10.0).accepted
    assert a.renew_lease(["b"], now_s=10.4)
    assert a.lease_expires_s == pytest.approx(11.5)

    assert c.tick(now_s=11.5)
    c_vote = VoteRequest(c.current_term, c.node_id, now_s=11.5)
    assert c.handle_vote_response(b.handle_vote_request(c_vote, now_s=11.5), now_s=11.5)
    assert not c.can_serve_read(11.5)
    assert not a.can_serve_read(11.5)
    assert a.tick(now_s=11.5)


def test_higher_term_heartbeat_response_steps_down_leader_for_readmission() -> None:
    cfg = RaftConfig(cluster_size=3, election_timeout_s=2.0, heartbeat_interval_s=0.5, lease_duration_s=1.5)
    a, b, c = SwarmConsensusRaft("a", cfg), SwarmConsensusRaft("b", cfg), SwarmConsensusRaft("c", cfg)

    vote_a = a.start_election(now_s=2.0)
    assert a.handle_vote_response(b.handle_vote_request(vote_a, now_s=2.0), now_s=2.0)
    c.start_election(now_s=2.0)
    c.start_election(now_s=4.0)
    assert c.role == RaftRole.CANDIDATE and c.current_term == 2

    hb = a.issue_heartbeat(now_s=2.5)
    resp_b = b.handle_heartbeat(hb, now_s=2.5)
    resp_c = c.handle_heartbeat(hb, now_s=2.5)
    assert resp_b.accepted and not resp_c.accepted and resp_c.term == 2

    assert not a.renew_lease([resp_b, resp_c], now_s=2.5)
    assert a.role == RaftRole.FOLLOWER and a.current_term == 2

    vote_c = c.start_election(now_s=4.5)
    assert c.handle_vote_response(a.handle_vote_request(vote_c, now_s=4.5), now_s=4.5)
    assert c.role == RaftRole.LEADER and c.current_term == 3

    hb_c = c.issue_heartbeat(now_s=5.0)
    assert a.handle_heartbeat(hb_c, now_s=5.0).accepted
    assert not b.handle_heartbeat(hb_c, now_s=5.0).accepted
    hb_c2 = c.issue_heartbeat(now_s=5.5)
    assert b.handle_heartbeat(hb_c2, now_s=5.5).accepted
    assert a.leader_id == "c" and b.leader_id == "c"
    assert not c.handle_heartbeat_response(HeartbeatResponse(term=4, follower_id="b", accepted=False))
    assert c.role == RaftRole.FOLLOWER and c.current_term == 4


def test_delayed_heartbeat_reply_does_not_extend_a_later_round() -> None:
    cfg = RaftConfig(cluster_size=3, election_timeout_s=2.0, heartbeat_interval_s=0.5, lease_duration_s=1.5)
    a, b, c = (SwarmConsensusRaft(n, cfg) for n in ("A", "B", "C"))
    req = a.start_election(now_s=2.0)
    grant_b = b.handle_vote_request(req, now_s=2.0)
    assert c.handle_vote_request(req, now_s=2.0).granted and grant_b.granted
    assert a.handle_vote_response(grant_b, now_s=2.0)
    hb = a.issue_heartbeat(now_s=2.5)
    reply_b, reply_c = b.handle_heartbeat(hb, now_s=2.5), c.handle_heartbeat(hb, now_s=2.5)
    assert reply_b.accepted and reply_c.accepted and a.renew_lease([reply_c], now_s=2.5)
    assert a.lease_expires_s == pytest.approx(4.0)
    a.issue_heartbeat(now_s=3.0)
    a.issue_heartbeat(now_s=3.5)
    assert a.renew_lease([reply_b], now_s=3.6) and a.lease_expires_s == pytest.approx(4.0)
    vote_c = c.start_election(now_s=4.5)
    assert c.handle_vote_response(b.handle_vote_request(vote_c, now_s=4.5), now_s=4.5)
    hb_c = c.issue_heartbeat(now_s=4.55)
    assert c.renew_lease([b.handle_heartbeat(hb_c, now_s=4.55)], now_s=4.55)
    assert c.can_serve_read(4.6) and not a.can_serve_read(4.6)


def test_delayed_vote_does_not_overlap_reads_before_heartbeat_quorum() -> None:
    cfg = RaftConfig(cluster_size=3, election_timeout_s=2.0, heartbeat_interval_s=0.5, lease_duration_s=1.5)
    a, b, c = (SwarmConsensusRaft(n, cfg) for n in ("A", "B", "C"))
    req = a.start_election(now_s=2.0)
    assert c.handle_vote_request(req, now_s=2.0).granted
    assert a.handle_vote_response(b.handle_vote_request(req, now_s=3.9), now_s=3.9)
    vote_c = c.start_election(now_s=4.0)
    assert c.handle_vote_response(b.handle_vote_request(vote_c, now_s=4.0), now_s=4.0)
    assert not a.can_serve_read(4.1) and not c.can_serve_read(4.1)
    assert c.issue_heartbeat(now_s=4.1).leader_id == "C"


def test_promotion_and_loopback_do_not_establish_a_quorum_lease() -> None:
    cfg = RaftConfig(cluster_size=3, election_timeout_s=1.5, heartbeat_interval_s=0.3, lease_duration_s=1.2)
    leader, voter = SwarmConsensusRaft("A", cfg), SwarmConsensusRaft("B", cfg)
    req = leader.start_election(now_s=1.5)
    assert leader.handle_vote_response(voter.handle_vote_request(req, now_s=1.55), now_s=1.6)
    assert not leader.can_serve_read(1.6) and leader.tick(1.65) is False
    loopback = leader.handle_heartbeat(leader.issue_heartbeat(now_s=2.5), now_s=2.51)
    assert not loopback.accepted and not leader.renew_lease([loopback], now_s=2.52)
    assert not leader.can_serve_read(2.52)
    assert leader.tick(2.9) and leader.role == RaftRole.FOLLOWER


def test_tick_rejects_non_finite_clock_and_still_elects() -> None:
    node = SwarmConsensusRaft("a", RaftConfig(cluster_size=3))
    with pytest.raises(ValueError):
        node.tick(float("nan"))
    assert node.role == RaftRole.FOLLOWER and node.current_term == 0
    with pytest.raises(ValueError):
        node.is_election_due(float("nan"))
    assert node.tick(2.0) is True
    assert node.role == RaftRole.CANDIDATE and node.current_term == 1



