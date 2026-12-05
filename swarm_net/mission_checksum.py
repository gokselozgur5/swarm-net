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


def _normalize_value(value: Any) -> Any:
    """Convert mission items into deterministic JSON-compatible structures."""
    if value is None or isinstance(value, (bool, int, str)):
        return value
    if isinstance(value, float):
        if not math.isfinite(value):
            raise ValueError("non-finite float is not deterministic")
        return 0.0 if value == 0.0 else value
    if isinstance(value, (bytes, bytearray)):
        return {"__bytes__": bytes(value).hex()}
    if is_dataclass(value) and not isinstance(value, type):
        return {f.name: _normalize_value(getattr(value, f.name)) for f in fields(value)}
    if hasattr(value, "to_dict") and callable(value.to_dict):
        return _normalize_value(value.to_dict())
    if isinstance(value, (list, tuple)):
        return [_normalize_value(item) for item in value]
    if isinstance(value, dict):
        if not all(isinstance(k, str) for k in value):
            raise TypeError("mapping keys must be strings")
        return {k: _normalize_value(v) for k, v in value.items()}
    raise TypeError(f"unsupported mission item type: {type(value).__name__}")


def canonicalize_leaf(item: Any) -> bytes:
    """Serialize a mission item into canonical deterministic UTF-8 JSON bytes."""
    normalized = _normalize_value(item)
    return json.dumps(normalized, sort_keys=True, separators=(",", ":"), allow_nan=False).encode("utf-8")


def build_merkle_tree(items: Sequence[Any]) -> MissionMerkleTree:
    """Build a deterministic SHA-256 Merkle tree from mission items."""
    if not items:
        raise ValueError("cannot build Merkle tree from empty mission sequence")
    leaves = tuple(canonicalize_leaf(item) for item in items)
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


def compute_merkle_root(items: Sequence[Any]) -> str:
    """Compute the deterministic SHA-256 Merkle root hex digest for mission items."""
    return build_merkle_tree(items).root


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
    expected_root: str | None = None,
) -> bool:
    """Verify a Merkle inclusion proof for item against proof and optional root."""
    if expected_root is not None and not hmac.compare_digest(proof.root, expected_root):
        return False
    current = hash_leaf(canonicalize_leaf(item))
    if not hmac.compare_digest(current, proof.leaf_hash):
        return False
    try:
        for step in proof.steps:
            if step.is_left:
                current = hash_node(step.sibling_hash, current)
            else:
                current = hash_node(current, step.sibling_hash)
    except ValueError:
        return False
    return hmac.compare_digest(current, proof.root)
