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


def test_inclusion_proof_roundtrip_even_odd_and_single() -> None:
    for count in (1, 4, 5):
        items = [{"seq": idx, "cmd": "WAYPOINT"} for idx in range(count)]
        tree = build_merkle_tree(items)
        for idx, item in enumerate(items):
            proof = generate_inclusion_proof(tree, idx)
            assert verify_inclusion_proof(item, proof, expected_root=tree.root)
    with pytest.raises(IndexError, match="out of range"):
        generate_inclusion_proof(build_merkle_tree(["a", "b"]), 2)


def test_inclusion_proof_rejects_tampering() -> None:
    from dataclasses import replace

    items = [{"seq": idx, "z": 30.0} for idx in range(4)]
    tree = build_merkle_tree(items)
    proof = generate_inclusion_proof(tree, 1)
    assert not verify_inclusion_proof({"seq": 1, "z": 31.0}, proof, tree.root)
    assert not verify_inclusion_proof(items[1], proof, expected_root="0" * 64)
    bad_step = replace(proof.steps[0], is_left=not proof.steps[0].is_left)
    assert not verify_inclusion_proof(
        items[1], replace(proof, steps=(bad_step, *proof.steps[1:])), tree.root
    )
    hex_bad = replace(proof.steps[0], sibling_hash="not-hex")
    assert not verify_inclusion_proof(
        items[1], replace(proof, steps=(hex_bad, *proof.steps[1:])), tree.root
    )


class _CustomTask:
    def __init__(self, task_id: str) -> None:
        self.task_id = task_id

    def to_dict(self) -> dict[str, str]:
        return {"task_id": self.task_id}


def test_verify_mission_integrity_and_custom_to_dict() -> None:
    items = [_CustomTask("t0"), _CustomTask("t1"), _CustomTask("t2")]
    root = compute_merkle_root(items)
    assert verify_mission_integrity(items, root)
    assert not verify_mission_integrity([], root)
    assert not verify_mission_integrity([_CustomTask("t0"), _CustomTask("bad"), _CustomTask("t2")], root)
    with pytest.raises(TypeError, match="unsupported"):
        canonicalize_leaf(object())


def test_locate_diff_indices_equal_and_mismatched_lengths() -> None:
    base = [{"wp": i, "alt": 100.0} for i in range(5)]
    base_tree = build_merkle_tree(base)
    assert locate_diff_indices(base_tree, base) == []

    modified = [dict(x) for x in base]
    modified[1]["alt"] = 120.0
    modified[4]["alt"] = 90.0
    assert locate_diff_indices(base_tree, modified) == [1, 4]

    extended = [*base, {"wp": 5, "alt": 100.0}]
    assert locate_diff_indices(base, extended) == [5]
    assert locate_diff_indices(extended, base[:3]) == [3, 4, 5]

    assert locate_diff_indices([], []) == []
    pair = [{"wp": 0}, {"wp": 1}]
    assert locate_diff_indices([], pair) == [0, 1]
    assert locate_diff_indices(pair, []) == [0, 1]
    pair_tree = build_merkle_tree(pair)
    assert locate_diff_indices(pair_tree, []) == locate_diff_indices(pair, [])
    assert locate_diff_indices([], pair_tree) == locate_diff_indices([], pair)


# Equivalent across versions: key order, -0.0 and 0.0, bytes and bytearray.
# Distinct: nested binary versus any mapping, including the version-1 bytes object.
_V1_NESTED_BYTES = b'{"nest":{"raw":{"__bytes__":"abcd"}}}'


def test_versioned_binary_distinct_from_mapping() -> None:
    nested = {"nest": {"raw": b"\xab\xcd"}}
    assert canonicalize_leaf(nested) != canonicalize_leaf(
        {"nest": {"raw": {"__bytes__": "abcd"}}}
    )
    assert canonicalize_leaf({"b": b"\x01", "a": [-0.0]}) == canonicalize_leaf(
        {"a": [0.0], "b": bytearray(b"\x01")}
    )
    assert canonicalize_leaf({"items": [b"\xff", {"k": "v"}]}) != canonicalize_leaf(
        {"items": [{"__bytes__": "ff"}, {"k": "v"}]}
    )
    assert canonicalize_leaf(nested, version=1) == _V1_NESTED_BYTES
    root = compute_merkle_root([nested], version=1)
    assert verify_mission_integrity([nested], root, version=1)
    assert not verify_mission_integrity([nested], root)
    proof = generate_inclusion_proof(build_merkle_tree([nested], version=1), 0)
    assert verify_inclusion_proof(nested, proof, root, version=1)
    assert not verify_inclusion_proof(nested, proof, root)


def test_inclusion_verification_requires_trusted_root() -> None:
    record = {"display": "north-marker"}
    tree = build_merkle_tree([record])
    proof = generate_inclusion_proof(tree, 0)
    trusted_root = tree.root
    assert verify_inclusion_proof(record, proof, trusted_root)
    with pytest.raises(TypeError):
        verify_inclusion_proof(record, proof)
    assert not verify_inclusion_proof(record, proof, "0" * 64)


def test_verification_rejects_malformed_digest_text() -> None:
    from dataclasses import replace

    items = [{"wp": 0}]
    root = compute_merkle_root(items)
    proof = generate_inclusion_proof(build_merkle_tree(items), 0)
    non_ascii = "ö" * 64
    assert not verify_mission_integrity(items, non_ascii)
    assert not verify_mission_integrity(items, "")
    assert not verify_mission_integrity(items, root[:32])
    assert not verify_inclusion_proof(items[0], proof, expected_root=non_ascii)
    assert not verify_inclusion_proof(items[0], replace(proof, leaf_hash=non_ascii), root)
    assert not verify_inclusion_proof(items[0], replace(proof, root=non_ascii), root)
    assert verify_mission_integrity(items, root)
    assert not verify_mission_integrity(items, "ab" * 32)


# Version 0 is the bare Merkle digest. It does not bind archive size.
_ONE_ITEM_DIGEST = "a402b0e36f5aae85457360fcf00a2545b87dd47f310553e7b0d32d6d0ac4400d"
_ONE_ITEM_COMMITMENT = "v1:1:" + _ONE_ITEM_DIGEST


def test_current_digest_format_and_commitment_golden() -> None:
    from swarm_net.mission_checksum import (
        CURRENT_DIGEST_VERSION,
        encode_ordered_commitment,
        ordered_commitment,
        read_current_digest,
    )

    assert CURRENT_DIGEST_VERSION == 0
    assert "count" in (read_current_digest.__doc__ or "")
    tree = build_merkle_tree([{"seq": 0}])
    assert tree.root == _ONE_ITEM_DIGEST
    encoded = encode_ordered_commitment(ordered_commitment(tree))
    assert encoded == _ONE_ITEM_COMMITMENT
    assert read_current_digest(tree.root) == _ONE_ITEM_DIGEST
    assert read_current_digest(encoded) is None


def test_ordered_proofs_bind_trusted_size_and_position() -> None:
    from swarm_net.mission_checksum import ordered_commitment, verify_ordered_inclusion

    for count in (1, 2, 3):
        items = [{"seq": idx} for idx in range(count)]
        tree = build_merkle_tree(items)
        commitment = ordered_commitment(tree)
        for idx, item in enumerate(items):
            proof = generate_inclusion_proof(tree, idx)
            assert verify_ordered_inclusion(
                item, proof, commitment, trusted_index=idx, trusted_count=count
            )


def test_ordered_verification_rejects_inconsistent_metadata() -> None:
    from swarm_net.mission_checksum import ordered_commitment, verify_ordered_inclusion

    items = [{"seq": 0}, {"seq": 1}, {"seq": 1}]
    longer = [*items, {"seq": 1}]
    short_tree = build_merkle_tree(items)
    long_tree = build_merkle_tree(longer)
    assert short_tree.root == long_tree.root
    proof = generate_inclusion_proof(short_tree, 0)
    commitment = ordered_commitment(short_tree)
    assert not verify_ordered_inclusion(
        items[0], proof, commitment, trusted_index=1, trusted_count=3
    )
    assert not verify_ordered_inclusion(
        items[0], proof, ordered_commitment(long_tree), trusted_index=0, trusted_count=3
    )


def test_diff_reports_append_and_remove_of_equal_record() -> None:
    items = [{"seq": 0}, {"seq": 1}, {"seq": 1}]
    extended = [*items, {"seq": 1}]
    assert locate_diff_indices(items, extended) == [3]
    assert locate_diff_indices(extended, items) == [3]


@pytest.mark.parametrize("sequence_type", [list, tuple])
def test_version_three_preserves_reserved_sequences_as_user_data(sequence_type):
    from swarm_net.mission_checksum import ENCODING_VERSION_V3

    sequence = sequence_type(["__bin__", "abcd"])
    record = {"value": sequence}
    expected = b'{"value":["__bin__",["__bin__","abcd"]]}'
    assert canonicalize_leaf(record, version=ENCODING_VERSION_V3) == expected
    assert canonicalize_leaf(record) == expected
    assert canonicalize_leaf(record, version=2) == b'{"value":["__bin__","abcd"]}'
    tree = build_merkle_tree([record, "another record"])
    proof = generate_inclusion_proof(tree, 0)
    assert verify_inclusion_proof(record, proof, tree.root)
    assert not verify_inclusion_proof({"value": bytes.fromhex("abcd")}, proof, tree.root)


def test_archive_verifiers_accept_equivalent_hex_spellings() -> None:
    from dataclasses import replace
    from swarm_net.mission_checksum import ordered_commitment, verify_ordered_inclusion

    items = ["first record", "second record"]
    tree = build_merkle_tree(items)
    proof = generate_inclusion_proof(tree, 1)
    upper = replace(proof, root=proof.root.upper(), leaf_hash=proof.leaf_hash.upper())
    trusted = tree.root[:32].upper() + tree.root[32:]
    assert verify_mission_integrity(items, trusted)
    assert verify_inclusion_proof(items[1], upper, trusted)
    assert verify_ordered_inclusion(
        items[1], upper, replace(ordered_commitment(tree), digest=trusted),
        trusted_index=1, trusted_count=2,
    )
    assert not verify_inclusion_proof("different record", upper, trusted)
