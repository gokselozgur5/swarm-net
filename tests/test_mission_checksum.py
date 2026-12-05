"""Unit tests for deterministic mission plan Merkle tree and verifier."""

import math
import pytest

from swarm_net.mission_checksum import (
    build_merkle_tree,
    canonicalize_leaf,
    compute_merkle_root,
    generate_inclusion_proof,
    hash_leaf,
    hash_node,
    locate_diff_indices,
    verify_inclusion_proof,
    verify_mission_integrity,
)
from swarm_net.mission_dsl import MissionDirective


def test_canonicalize_leaf_determinism_and_validation() -> None:
    d1 = canonicalize_leaf({"b": 2, "a": [1, -0.0], "raw": b"\xab\xcd"})
    d2 = canonicalize_leaf({"raw": b"\xab\xcd", "a": [1, 0.0], "b": 2})
    assert d1 == d2
    directive = MissionDirective(command="WAYPOINT", args=("10", "20", "30"), line_no=1)
    assert canonicalize_leaf(directive) == canonicalize_leaf(
        {"command": "WAYPOINT", "args": ["10", "20", "30"], "line_no": 1}
    )
    with pytest.raises(ValueError, match="non-finite"):
        canonicalize_leaf({"alt": math.nan})
    with pytest.raises(TypeError, match="strings"):
        canonicalize_leaf({1: "invalid"})


def test_merkle_root_domain_separation_and_empty_error() -> None:
    payload = b'{"x":1}'
    assert hash_leaf(payload) != hash_node(hash_leaf(payload), hash_leaf(payload))
    with pytest.raises(ValueError, match="empty"):
        build_merkle_tree([])
    single_root = compute_merkle_root([{"wp": 0}])
    assert single_root == hash_leaf(canonicalize_leaf({"wp": 0}))
    items = [{"wp": i, "alt": 50.0 + i} for i in range(5)]
    assert compute_merkle_root(items) == build_merkle_tree(items).root
