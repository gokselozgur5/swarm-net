"""Unit tests for quorum leader election and partition-safe state sync."""

from __future__ import annotations

import pytest

from swarm_net.consensus import ConsensusNode, NodeRole, quorum_size


def test_quorum_size() -> None:
    assert quorum_size(1) == 1
    assert quorum_size(3) == 2
    assert quorum_size(5) == 3
    with pytest.raises(ValueError):
        quorum_size(0)


def test_normal_leader_election() -> None:
    nodes = [ConsensusNode(node_id=f"n{i}", cluster_size=3) for i in range(3)]
    term, cand_id, ver = nodes[0].start_election()
    assert nodes[0].role == NodeRole.CANDIDATE

    for peer in nodes[1:]:
        granted = peer.receive_vote_request(term, cand_id, ver)
        assert granted is True
        nodes[0].receive_vote_response(term, peer.node_id, granted)

    assert nodes[0].role == NodeRole.LEADER
    assert nodes[0].leader_id == "n0"
    for peer in nodes[1:]:
        assert peer.receive_heartbeat(term, "n0") is True
        assert peer.leader_id == "n0"


def test_split_brain_minority_cannot_commit_and_steps_down() -> None:
    leader = ConsensusNode(node_id="n0", cluster_size=5)
    leader.start_election()
    leader.receive_vote_response(1, "n1", True)
    leader.receive_vote_response(1, "n2", True)
    assert leader.role == NodeRole.LEADER

    # Minority partition: only 1 peer reachable (2 total < quorum 3)
    assert leader.propose_state({"mode": "stale"}, reachable_peers=1) is False
    assert leader.role == NodeRole.FOLLOWER
    assert leader.state_version == 0


def test_partition_heal_state_sync_convergence() -> None:
    minority = ConsensusNode(node_id="n0", cluster_size=3, term=1, state={"k": "old"}, state_version=1)
    majority_leader = ConsensusNode(node_id="n1", cluster_size=3, term=2, role=NodeRole.LEADER, leader_id="n1")
    assert majority_leader.propose_state({"k": "new", "epoch": 2}, reachable_peers=1) is True

    # Partition heals: minority syncs from majority leader
    assert not minority.receive_heartbeat(majority_leader.term, majority_leader.node_id)
    assert minority.receive_heartbeat(majority_leader.term, majority_leader.node_id)
    synced = minority.sync_state(
        majority_leader.term, majority_leader.state_version, majority_leader.state,
        sender_id=majority_leader.node_id,
    )
    assert synced is True
    assert minority.term == 2
    assert minority.state == {"k": "new", "epoch": 2}
    assert minority.state_version == 1
    assert minority.role == NodeRole.FOLLOWER


def test_leader_ignores_equal_term_rogue_heartbeat() -> None:
    node = ConsensusNode(node_id="n0", cluster_size=1)
    node.start_election()
    assert node.role == NodeRole.LEADER and node.leader_id == "n0"

    assert node.receive_heartbeat(1, "rogue") is False
    assert node.role == NodeRole.LEADER and node.leader_id == "n0"


def test_competing_candidates_cannot_share_a_voters_quorum_vote() -> None:
    first, second, voter = [ConsensusNode(name, 3) for name in ("a", "b", "c")]
    first_request = first.start_election()
    second_request = second.start_election()
    assert first.term == second.term

    for candidate, request in ((first, first_request), (second, second_request)):
        granted = voter.receive_vote_request(*request)
        candidate.receive_vote_response(candidate.term, voter.node_id, granted)
        assert granted is (candidate is first)

    assert [node.node_id for node in (first, second, voter) if node.role == NodeRole.LEADER] == ["a"]


def test_uncommitted_voter_refuses_stale_term() -> None:
    voter = ConsensusNode("c", 3, term=2)
    assert voter.receive_vote_request(1, "a", voter.state_version) is False
    assert voter.receive_vote_request(2, "b", voter.state_version) is True


def test_quorum_loss_preserves_vote_until_a_higher_term() -> None:
    first, rival, voter = [ConsensusNode(name, 3) for name in ("a", "b", "c")]
    request = first.start_election()
    delayed_request = rival.start_election()
    assert voter.receive_vote_request(*request)
    assert first.receive_vote_response(first.term, voter.node_id, True)
    assert not first.propose_state({}, reachable_peers=0)
    assert first.role == NodeRole.FOLLOWER
    assert not first.receive_vote_request(*delayed_request)
    assert first.receive_vote_request(*rival.start_election())


def test_higher_election_term_does_not_replace_committed_state() -> None:
    node = ConsensusNode("a", 1)
    node.start_election()
    assert node.propose_state({"value": 42}, reachable_peers=0)
    assert not node.sync_state(9, 0, {})
    assert node.term == 9 and node.role == NodeRole.FOLLOWER
    assert node.state_version == 1 and node.state == {"value": 42}
    assert node.receive_heartbeat(9, "b")
    assert not node.sync_state(9, 2, {}, sender_id="c")
    assert not node.sync_state(9, 0, {}, sender_id="b")
    assert node.sync_state(9, 2, {"value": 43}, sender_id="b")


def test_non_finite_snapshot_version_rejects_sync() -> None:
    node = ConsensusNode("a", 3, term=1, leader_id="b")
    assert node.sync_state(1, 1, {"x": 1}, sender_id="b") is True
    assert node.state_version == 1
    assert node.state == {"x": 1}
    with pytest.raises(ValueError, match="state version must be finite"):
        node.sync_state(1, float("nan"), {"x": 9}, sender_id="b")
    assert node.state_version == 1
    assert node.state == {"x": 1}


def test_receive_vote_request_rejects_non_finite_term() -> None:
    stale = ConsensusNode("a", 3, term=2)
    assert stale.receive_vote_request(1, "b", 0) is False
    assert stale.voted_for is None

    current = ConsensusNode("a", 3, term=2)
    assert current.receive_vote_request(2, "b", 0) is True
    assert current.voted_for == "b"

    voter = ConsensusNode("a", 3, term=2)
    with pytest.raises(ValueError, match="term must be finite"):
        voter.receive_vote_request(float("nan"), "b", 0)
    assert voter.term == 2
    assert voter.voted_for is None


def test_non_finite_state_version_rejects_vote() -> None:
    fresh = ConsensusNode("a", 3)
    assert fresh.receive_vote_request(1, "b", 0) is True

    voter = ConsensusNode("b", 3)
    voter.state_version = float("nan")
    with pytest.raises(ValueError, match="state version must be finite"):
        voter.receive_vote_request(1, "c", 2)


def test_propose_state_rejects_non_finite_reachable_peers() -> None:
    stepped = ConsensusNode("a", 3, term=1, role=NodeRole.LEADER)
    assert stepped.propose_state({"k": 1}, 0) is False
    assert stepped.role == NodeRole.FOLLOWER
    assert stepped.state == {}

    applied = ConsensusNode("a", 3, term=1, role=NodeRole.LEADER)
    assert applied.propose_state({"k": 1}, 1) is True
    assert applied.state_version == 1
    assert applied.state == {"k": 1}

    leader = ConsensusNode("a", 3, term=1, role=NodeRole.LEADER)
    with pytest.raises(ValueError, match="reachable_peers must be finite"):
        leader.propose_state({"k": 9}, float("nan"))
    assert leader.role == NodeRole.LEADER
    assert leader.state_version == 0
    assert leader.state == {}


def test_heartbeat_rejects_non_finite_term() -> None:
    node = ConsensusNode("a", 3, term=2)
    assert node.receive_heartbeat(1, "b") is False
    assert node.leader_id is None
    assert node.receive_heartbeat(2, "b") is True
    assert node.leader_id == "b"

    fresh = ConsensusNode("a", 3, term=2)
    with pytest.raises(ValueError, match="term must be finite"):
        fresh.receive_heartbeat(float("nan"), "b")
    assert fresh.term == 2
    assert fresh.leader_id is None
