"""Hash-chained, tamper-evident mission audit trail."""

from __future__ import annotations

import hashlib
import json
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from typing import Any

GENESIS_HASH = "0" * 64


def compute_entry_hash(
    seq: int,
    timestamp: str,
    event_type: str,
    actor: str,
    payload: dict[str, Any],
    prev_hash: str,
) -> str:
    """Compute deterministic SHA-256 hash for an audit entry."""
    canonical = json.dumps(
        {
            "seq": seq,
            "timestamp": timestamp,
            "event_type": event_type,
            "actor": actor,
            "payload": payload,
            "prev_hash": prev_hash,
        },
        sort_keys=True,
        separators=(",", ":"),
    )
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()


@dataclass(frozen=True)
class AuditEntry:
    """Immutable single record in the mission audit chain."""

    seq: int
    timestamp: str
    event_type: str
    actor: str
    payload: dict[str, Any] = field(default_factory=dict)
    prev_hash: str = GENESIS_HASH
    entry_hash: str = ""

    def to_dict(self) -> dict[str, Any]:
        return asdict(self)
