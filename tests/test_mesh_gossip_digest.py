"""Unit tests for swarm_net.mesh_gossip_digest."""

import pytest

from swarm_net.mesh_gossip_digest import DigestEntry, GossipDigest


def test_rejects_empty_and_duplicate_keys() -> None:
    with pytest.raises(ValueError, match="empty"):
        GossipDigest.from_entries([DigestEntry("  ", 1)])
    with pytest.raises(ValueError, match="Duplicate"):
        GossipDigest.from_entries([DigestEntry("k1", 1), DigestEntry("k1", 2)])


def test_computes_pull_and_push_deltas_and_merges() -> None:
    local = GossipDigest.from_entries(
        [DigestEntry("a", 2), DigestEntry("b", 1), DigestEntry("c", 5)]
    )
    remote = GossipDigest.from_entries(
        [DigestEntry("a", 2), DigestEntry("b", 4), DigestEntry("d", 3)]
    )

    delta = local.compute_delta(remote)
    assert delta.pull_keys == ["b", "d"]
    assert delta.push_keys == ["c"]

    local.merge_remote(remote)
    assert local.entries == {"a": 2, "b": 4, "c": 5, "d": 3}


def test_nan_version_rejected_and_stale_local_pulls_key() -> None:
    remote = GossipDigest.from_entries([DigestEntry("k", 2)])
    with pytest.raises(ValueError, match="version must be finite"):
        GossipDigest.from_entries([DigestEntry("k", float("nan"))]).compute_delta(remote)
    local = GossipDigest.from_entries([DigestEntry("k", 1)])
    delta = local.compute_delta(remote)
    assert delta.pull_keys == ["k"]
    assert delta.push_keys == []
