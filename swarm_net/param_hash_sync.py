"""Deterministic FNV-1a 64-bit flight-controller parameter-table digest and diff sync."""

from __future__ import annotations

from dataclasses import dataclass
import math
import struct
import sys
from typing import Mapping

FNV_OFFSET_BASIS = 0xCBF29CE484222325
FNV_PRIME = 0x100000001B3
FNV_MASK = 0xFFFFFFFFFFFFFFFF


@dataclass(frozen=True)
class ParamDiff:
    added: list[str]
    removed: list[str]
    changed: list[str]


def validate_params(params: Mapping[str, float]) -> None:
    """Validate parameter names are non-empty and values are finite floats."""
    for name, value in params.items():
        if not name.strip():
            raise ValueError("parameter name must not be empty")
        if not math.isfinite(value):
            raise ValueError(f"parameter '{name}' has non-finite value")


def _fnv1a_update(h: int, data: bytes) -> int:
    for b in data:
        h = ((h ^ b) * FNV_PRIME) & FNV_MASK
    return h


def compute_param_table_hash(params: Mapping[str, float]) -> int:
    """Compute a deterministic FNV-1a 64-bit digest over a sorted parameter table."""
    validate_params(params)
    h = FNV_OFFSET_BASIS
    for name in sorted(params):
        val = 0.0 if params[name] == 0.0 else float(params[name])
        h = _fnv1a_update(h, name.encode("utf-8"))
        h = _fnv1a_update(h, b"\x00")
        h = _fnv1a_update(h, struct.pack("<d", val))
    return h


def diff_param_tables(
    local: Mapping[str, float],
    remote: Mapping[str, float],
    eps: float = sys.float_info.epsilon,
) -> ParamDiff:
    """Compute sorted added, removed, and changed parameter names between two tables."""
    validate_params(local)
    validate_params(remote)
    added = sorted(k for k in remote if k not in local)
    removed = sorted(k for k in local if k not in remote)
    changed = sorted(
        k for k in local if k in remote and abs(remote[k] - local[k]) > eps
    )
    return ParamDiff(added=added, removed=removed, changed=changed)
