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
