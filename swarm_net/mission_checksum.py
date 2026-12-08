"""Deterministic mission plan Merkle tree and tamper-proof verifier."""

from __future__ import annotations

from dataclasses import dataclass, fields, is_dataclass
import hashlib
import hmac
import json
import math
from typing import Any, Sequence

LEAF_PREFIX = b"\x00"
NODE_PREFIX = b"\x01"
# Version 1 stays readable only when selected explicitly.
ENCODING_VERSION_V1 = 1
ENCODING_VERSION_V2 = 2
ENCODING_VERSION_V3 = 3
# Version 0 is the bare Merkle hex digest and does not bind leaf count.
CURRENT_DIGEST_VERSION = 0
COMMITMENT_VERSION = 1
_SHA256_HEX_LENGTH = 64
_HEX_DIGITS = frozenset("0123456789abcdefABCDEF")


def _is_sha256_hex(value: object) -> bool:
    """True when value is ASCII hex of a SHA-256 digest."""
    return (
        isinstance(value, str)
        and len(value) == _SHA256_HEX_LENGTH
        and all(char in _HEX_DIGITS for char in value)
    )


@dataclass(frozen=True)
class ProofStep:
    """Single sibling step along a Merkle inclusion proof path."""

    sibling_hash: str
    is_left: bool


@dataclass(frozen=True)
class MerkleProof:
    """Inclusion proof binding a mission item leaf to a Merkle root."""

    leaf_index: int
    leaf_hash: str
    root: str
    steps: tuple[ProofStep, ...]


@dataclass(frozen=True)
class OrderedCommitment:
    """Version 1 binds leaf_count to a Merkle digest as ``v1:<count>:<hex>``."""

    version: int
    leaf_count: int
    digest: str


@dataclass(frozen=True)
class MissionMerkleTree:
    """Immutable SHA-256 Merkle tree built over canonical mission leaves."""

    leaves: tuple[bytes, ...]
    leaf_hashes: tuple[str, ...]
    levels: tuple[tuple[str, ...], ...]
    root: str



def hash_leaf(payload: bytes) -> str:
    """Compute domain-separated SHA-256 digest for a canonical leaf payload."""
    return hashlib.sha256(LEAF_PREFIX + payload).hexdigest()


def hash_node(left_hex: str, right_hex: str) -> str:
    """Compute domain-separated SHA-256 digest for an internal Merkle node."""
    left_bytes = bytes.fromhex(left_hex)
    right_bytes = bytes.fromhex(right_hex)
    return hashlib.sha256(NODE_PREFIX + left_bytes + right_bytes).hexdigest()


def _normalize_value(value: Any, version: int) -> Any:
    """Convert mission items into deterministic JSON-compatible structures."""
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("non-finite float is not deterministic")
        return 0.0 if value == 0.0 else value
    if isinstance(value, (bytes, bytearray)):
        encoded = bytes(value).hex()
        if version == ENCODING_VERSION_V1:
            return {"__bytes__": encoded}
        if version in (ENCODING_VERSION_V2, ENCODING_VERSION_V3):
            return ["__bin__", encoded]
        raise ValueError(f"unsupported encoding version: {version}")
    if is_dataclass(value) and not isinstance(value, type):
        return {f.name: _normalize_value(getattr(value, f.name), version) for f in fields(value)}
    if hasattr(value, "to_dict") and callable(value.to_dict):
        return _normalize_value(value.to_dict(), version)
    if isinstance(value, (list, tuple)):
        items = [_normalize_value(item, version) for item in value]
        if version == ENCODING_VERSION_V3 and items and items[0] == "__bin__":
            return ["__bin__", items]
        return items
    if isinstance(value, dict):
        if not all(isinstance(k, str) for k in value):
            raise TypeError("mapping keys must be strings")
        return {k: _normalize_value(v, version) for k, v in value.items()}
    raise TypeError(f"unsupported mission item type: {type(value).__name__}")


def canonicalize_leaf(item: Any, *, version: int = ENCODING_VERSION_V3) -> bytes:
    """Encode an archive leaf. Version 3 escapes user sequences starting with the binary marker."""
    if version not in (ENCODING_VERSION_V1, ENCODING_VERSION_V2, ENCODING_VERSION_V3):
        raise ValueError(f"unsupported encoding version: {version}")
    normalized = _normalize_value(item, version)
    return json.dumps(normalized, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")


def build_merkle_tree(items: Sequence[Any], *, version: int = ENCODING_VERSION_V3) -> MissionMerkleTree:
    """Build a deterministic SHA-256 Merkle tree from mission items."""
    if not items:
        raise ValueError("cannot build Merkle tree from empty mission sequence")
    leaves = tuple(canonicalize_leaf(item, version=version) for item in items)
    current = tuple(hash_leaf(leaf) for leaf in leaves)
    levels: list[tuple[str, ...]] = [current]
    while len(current) > 1:
        next_level: list[str] = []
        for idx in range(0, len(current), 2):
            left = current[idx]
            right = current[idx + 1] if idx + 1 < len(current) else current[idx]
            next_level.append(hash_node(left, right))
        current = tuple(next_level)
        levels.append(current)
    return MissionMerkleTree(
        leaves=leaves,
        leaf_hashes=levels[0],
        levels=tuple(levels),
        root=current[0],
    )


def compute_merkle_root(items: Sequence[Any], *, version: int = ENCODING_VERSION_V3) -> str:
    """Compute the deterministic SHA-256 Merkle root hex digest for mission items."""
    return build_merkle_tree(items, version=version).root


def ordered_commitment(tree: MissionMerkleTree) -> OrderedCommitment:
    """Commit to the archive size and the version-0 Merkle digest."""
    return OrderedCommitment(COMMITMENT_VERSION, len(tree.leaf_hashes), tree.root)


def encode_ordered_commitment(commitment: OrderedCommitment) -> str:
    """Encode a commitment so it cannot be read as a bare digest."""
    return f"v{commitment.version}:{commitment.leaf_count}:{commitment.digest}"


def read_current_digest(value: str) -> str | None:
    """Read version 0, the current stored digest: 64 ASCII hex characters.

    Verification of this format checks the folded Merkle root only. It does
    not bind leaf count or leaf position, so different archive sizes can share
    a digest when odd-width pairing duplicates the last node.
    """
    if _is_sha256_hex(value):
        return value
    return None


def _merkle_depth(count: int) -> int:
    depth = 0
    span = 1
    while span < count:
        span *= 2
        depth += 1
    return depth


def verify_ordered_inclusion(
    item: Any,
    proof: MerkleProof,
    commitment: OrderedCommitment,
    *,
    trusted_index: int,
    trusted_count: int,
    version: int = ENCODING_VERSION_V3,
) -> bool:
    """Ordered inclusion needs the caller's trusted index, count, and commitment.

    Returns False when the version, count, index, or proof path disagree.
    """
    if commitment.version != COMMITMENT_VERSION or commitment.leaf_count != trusted_count:
        return False
    if trusted_count < 1 or trusted_index < 0 or trusted_index >= trusted_count:
        return False
    if proof.leaf_index != trusted_index or len(proof.steps) != _merkle_depth(trusted_count):
        return False
    position = trusted_index
    for step in proof.steps:
        if step.is_left != (position % 2 == 1):
            return False
        position //= 2
    if not _is_sha256_hex(commitment.digest):
        return False
    return verify_inclusion_proof(item, proof, commitment.digest, version=version)


def generate_inclusion_proof(tree: MissionMerkleTree, index: int) -> MerkleProof:
    """Generate a Merkle inclusion proof for the leaf at index."""
    if index < 0 or index >= len(tree.leaf_hashes):
        raise IndexError(f"leaf index {index} out of range [0, {len(tree.leaf_hashes)})")
    steps: list[ProofStep] = []
    idx = index
    for level in tree.levels[:-1]:
        is_right = idx % 2 == 1
        sibling_idx = idx - 1 if is_right else (idx + 1 if idx + 1 < len(level) else idx)
        steps.append(ProofStep(sibling_hash=level[sibling_idx], is_left=is_right))
        idx //= 2
    return MerkleProof(
        leaf_index=index,
        leaf_hash=tree.leaf_hashes[index],
        root=tree.root,
        steps=tuple(steps),
    )


def verify_inclusion_proof(
    item: Any,
    proof: MerkleProof,
    expected_root: str,
    *,
    version: int = ENCODING_VERSION_V3,
) -> bool:
    """Verify item inclusion against a caller-supplied trusted root.

    expected_root is required. Callers that omitted it only checked the proof
    against itself; pass the independently trusted root instead.
    A digest that is not ASCII SHA-256 hex, or that does not match, returns False.
    """
    if not _is_sha256_hex(proof.leaf_hash) or not _is_sha256_hex(proof.root):
        return False
    if not _is_sha256_hex(expected_root):
        return False
    if not hmac.compare_digest(proof.root.lower(), expected_root.lower()):
        return False
    current = hash_leaf(canonicalize_leaf(item, version=version))
    if not hmac.compare_digest(current, proof.leaf_hash.lower()):
        return False
    try:
        for step in proof.steps:
            if step.is_left:
                current = hash_node(step.sibling_hash, current)
            else:
                current = hash_node(current, step.sibling_hash)
    except ValueError:
        return False
    return hmac.compare_digest(current, proof.root.lower())


def verify_mission_integrity(
    items: Sequence[Any],
    expected_root: str,
    *,
    version: int = ENCODING_VERSION_V3,
) -> bool:
    """Verify full mission sequence integrity against an expected Merkle root."""
    if not items or not _is_sha256_hex(expected_root):
        return False
    return hmac.compare_digest(compute_merkle_root(items, version=version), expected_root.lower())


def _as_tree(source: MissionMerkleTree | Sequence[Any]) -> MissionMerkleTree:
    return source if isinstance(source, MissionMerkleTree) else build_merkle_tree(source)


def _walk_diff_levels(
    exp: MissionMerkleTree,
    act: MissionMerkleTree,
    level_idx: int,
    node_idx: int,
    out: list[int],
) -> None:
    if exp.levels[level_idx][node_idx] == act.levels[level_idx][node_idx]:
        return
    if level_idx == 0:
        out.append(node_idx)
        return
    left_child = node_idx * 2
    _walk_diff_levels(exp, act, level_idx - 1, left_child, out)
    if left_child + 1 < len(exp.levels[level_idx - 1]):
        _walk_diff_levels(exp, act, level_idx - 1, left_child + 1, out)


def locate_diff_indices(
    expected: MissionMerkleTree | Sequence[Any],
    actual: MissionMerkleTree | Sequence[Any],
) -> list[int]:
    """Locate sorted indices where mission leaves differ via Merkle pruning."""
    exp_count = len(expected.leaf_hashes) if isinstance(expected, MissionMerkleTree) else len(expected)
    act_count = len(actual.leaf_hashes) if isinstance(actual, MissionMerkleTree) else len(actual)
    if exp_count == 0 or act_count == 0:
        return list(range(max(exp_count, act_count)))
    if exp_count != act_count:
        exp_tree = _as_tree(expected)
        act_tree = _as_tree(actual)
        common = min(exp_count, act_count)
        diffs = [i for i in range(common) if exp_tree.leaf_hashes[i] != act_tree.leaf_hashes[i]]
        diffs.extend(range(common, max(exp_count, act_count)))
        return diffs
    exp_tree = _as_tree(expected)
    act_tree = _as_tree(actual)
    if exp_tree.root == act_tree.root:
        return []
    diffs: list[int] = []
    _walk_diff_levels(exp_tree, act_tree, len(exp_tree.levels) - 1, 0, diffs)
    return diffs
