"""Hash-chained, tamper-evident mission audit trail."""

from __future__ import annotations

import copy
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


class MissionAuditLog:
    """Append-only, hash-chained mission audit log."""

    def __init__(self) -> None:
        self._entries: list[AuditEntry] = []

    @property
    def entries(self) -> tuple[AuditEntry, ...]:
        return tuple(copy.deepcopy(entry) for entry in self._entries)

    def append(
        self,
        event_type: str,
        actor: str,
        payload: dict[str, Any] | None = None,
        timestamp: str | None = None,
    ) -> AuditEntry:
        """Append a new event linked to the previous entry hash."""
        seq = len(self._entries)
        ts = timestamp or datetime.now(timezone.utc).isoformat()
        data = copy.deepcopy(payload) if payload is not None else {}
        prev_hash = self._entries[-1].entry_hash if self._entries else GENESIS_HASH
        entry_hash = compute_entry_hash(seq, ts, event_type, actor, data, prev_hash)
        entry = AuditEntry(
            seq=seq,
            timestamp=ts,
            event_type=event_type,
            actor=actor,
            payload=data,
            prev_hash=prev_hash,
            entry_hash=entry_hash,
        )
        self._entries.append(entry)
        return copy.deepcopy(entry)

    def verify(self) -> tuple[bool, int | None]:
        """Verify full chain integrity; return (True, None) or (False, bad_seq)."""
        expected_prev = GENESIS_HASH
        for idx, entry in enumerate(self._entries):
            if entry.seq != idx or entry.prev_hash != expected_prev:
                return False, idx
            expected_hash = compute_entry_hash(
                entry.seq, entry.timestamp, entry.event_type, entry.actor, entry.payload, entry.prev_hash
            )
            if entry.entry_hash != expected_hash:
                return False, idx
            expected_prev = entry.entry_hash
        return True, None

    def to_jsonl(self) -> str:
        """Serialize the audit log to newline-delimited JSON."""
        return "\n".join(json.dumps(e.to_dict(), sort_keys=True) for e in self._entries)

    @classmethod
    def from_jsonl(cls, raw: str) -> MissionAuditLog:
        """Deserialize an audit log from newline-delimited JSON."""
        log = cls()
        for line in raw.splitlines():
            if line.strip():
                log._entries.append(AuditEntry(**json.loads(line)))
        return log
