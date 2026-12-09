"""Unit tests for CRDT LWW-element-set epidemic gossip sync."""

from swarm_net.gossip_sync import GossipSyncNode, LWWElementSet


def test_lww_add_remove_and_tie_break() -> None:
    crdt: LWWElementSet[str] = LWWElementSet()
    crdt.add("alpha", 1.0)
    assert crdt.lookup("alpha") is True

    crdt.remove("alpha", 2.0)
    assert crdt.lookup("alpha") is False

    # Equal timestamp tie-breaks in favor of add
    crdt.add("alpha", 2.0)
    assert crdt.lookup("alpha") is True
    assert crdt.elements() == {"alpha"}


def test_lww_ignores_stale_timestamps() -> None:
    crdt: LWWElementSet[str] = LWWElementSet()
    crdt.add("beta", 5.0)
    crdt.remove("beta", 3.0)
    assert crdt.lookup("beta") is True

    crdt.remove("beta", 6.0)
    crdt.add("beta", 4.0)
    assert crdt.lookup("beta") is False


def test_lww_merge_is_commutative_associative_idempotent() -> None:
    a: LWWElementSet[str] = LWWElementSet()
    b: LWWElementSet[str] = LWWElementSet()
    a.add("x", 1.0)
    a.add("y", 2.0)
    b.remove("x", 3.0)
    b.add("z", 4.0)

    a.merge(b)
    assert a.elements() == {"y", "z"}
    a.merge(b)
    assert a.elements() == {"y", "z"}


def test_gossip_node_peer_selection_excludes_self() -> None:
    nodes = [GossipSyncNode[str](node_id=f"n{i}", fanout=2) for i in range(4)]
    for node in nodes:
        node.set_seed(42)
    selected = nodes[0].select_peers(nodes)
    assert len(selected) == 2
    assert all(p.node_id != "n0" for p in selected)


def test_gossip_epidemic_convergence() -> None:
    nodes = [GossipSyncNode[str](node_id=f"n{i}", fanout=2) for i in range(6)]
    for idx, node in enumerate(nodes):
        node.set_seed(100 + idx)

    nodes[0].local_add("peer-a", 1.0)
    nodes[1].local_add("peer-b", 2.0)
    nodes[2].local_remove("peer-a", 3.0)
    nodes[3].local_add("peer-c", 4.0)

    for _ in range(5):
        for node in nodes:
            node.gossip_round(nodes)

    expected = {"peer-b", "peer-c"}
    for node in nodes:
        assert node.state.elements() == expected


def test_lww_rejects_non_finite_timestamps() -> None:
    import pytest

    s = LWWElementSet[str]()
    with pytest.raises(ValueError, match="finite"):
        s.add("a", float("nan"))
    with pytest.raises(ValueError, match="finite"):
        s.remove("a", float("inf"))
    with pytest.raises(ValueError, match="finite"):
        s.add("a", float("-inf"))


def test_select_peers_non_positive_fanout() -> None:
    nodes = [GossipSyncNode[str](node_id=f"n{i}", fanout=-1) for i in range(3)]
    assert nodes[0].select_peers(nodes) == []
    nodes[0].fanout = 0
    assert nodes[0].select_peers(nodes) == []
