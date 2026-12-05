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

