"""Unit tests for swarm_net.packet_bloom_filter."""

import pytest

from swarm_net.packet_bloom_filter import BloomConfig, PacketBloomFilter


def test_guards_reject_non_positive_config() -> None:
    with pytest.raises(ValueError, match="num_bits"):
        PacketBloomFilter(BloomConfig(num_bits=0, num_hashes=3))
    with pytest.raises(ValueError, match="num_hashes"):
        PacketBloomFilter(BloomConfig(num_bits=64, num_hashes=0))


def test_insert_contains_and_clear_roundtrip() -> None:
    bf = PacketBloomFilter(BloomConfig(num_bits=256, num_hashes=4))
    assert not bf.contains(b"pkt-1")
    bf.insert(b"pkt-1")
    bf.insert(b"pkt-2")
    assert bf.contains(b"pkt-1")
    assert bf.contains(b"pkt-2")
    assert bf.fill_ratio() > 0.0
    assert bf.estimated_fp_rate() > 0.0
    bf.clear()
    assert not bf.contains(b"pkt-1")
    assert bf.fill_ratio() == 0.0
    assert bf.estimated_fp_rate() == 0.0
