"""Mission audit log with separate chain and archive checks.

``verify`` checks sequence, previous-hash links, and each SHA-256 entry hash.
It does not take an expected count or digest, so a shorter consistent log passes.
Python stores newline-delimited JSON. Rust keeps a separate in-memory log
whose per-entry checksum is 64-bit FNV-1a, not SHA-256.
"""

from __future__ import annotations

import copy
import hashlib
import json
import threading
from dataclasses import asdict, dataclass, field
from datetime import datetime, timezone
from itertools import islice
from typing import Any

from swarm_net.checkpoint import normalize_json_keys

GENESIS_HASH = "0" * 64
ARCHIVE_RECEIPT_VERSION = 1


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
            "payload": normalize_json_keys(payload),
            "prev_hash": prev_hash,
        },
        sort_keys=True,
        separators=(",", ":"),
        allow_nan=False,
    )
    return hashlib.sha256(canonical.encode("utf-8")).hexdigest()


@dataclass(frozen=True)
class ArchiveReceipt:
    """Version, entry count, and SHA-256 of one complete ordered JSONL archive."""

    version: int
    entry_count: int
    digest: str


def archive_digest(raw: str) -> str:
    """SHA-256 hex of ordered JSONL text. The empty archive is the empty string."""
    return hashlib.sha256(raw.encode("utf-8")).hexdigest()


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
        self._append_lock = threading.RLock()

    @property
    def entries(self) -> tuple[AuditEntry, ...]:
        with self._append_lock:
            return tuple(copy.deepcopy(entry) for entry in self._entries)

    def count(self) -> int:
        """Return how many events are stored without copying them."""
        return len(self._entries)

    def read(self, index: int) -> AuditEntry:
        """Return an independent copy of one stored event."""
        with self._append_lock:
            return copy.deepcopy(self._entries[index])

    def append(
        self,
        event_type: str,
        actor: str,
        payload: dict[str, Any] | None = None,
        timestamp: str | None = None,
    ) -> AuditEntry:
        """Append a new event linked to the previous entry hash."""
        with self._append_lock:
            seq = len(self._entries)
            ts = timestamp or datetime.now(timezone.utc).isoformat()
            data = normalize_json_keys(copy.deepcopy(payload) if payload is not None else {})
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
        """Check links of the entries held now; ``(True, None)`` or ``(False, bad_seq)``.

        This does not prove the log is a selected complete archive.
        """
        with self._append_lock:
            expected_prev = GENESIS_HASH
            for idx, entry in enumerate(tuple(self._entries)):
                if entry.seq != idx or entry.prev_hash != expected_prev:
                    return False, idx
                try:
                    expected_hash = compute_entry_hash(
                        entry.seq, entry.timestamp, entry.event_type, entry.actor, entry.payload, entry.prev_hash
                    )
                except ValueError:
                    return False, idx
                if entry.entry_hash != expected_hash:
                    return False, idx
                expected_prev = entry.entry_hash
            return True, None

    def archive_receipt(self) -> ArchiveReceipt:
        """Receipt for the current ordered JSONL archive, kept apart from the log."""
        raw = self.to_jsonl()
        count = raw.count("\n") + 1 if raw else 0
        return ArchiveReceipt(ARCHIVE_RECEIPT_VERSION, count, archive_digest(raw))

    def verify_archive(self, receipt: ArchiveReceipt) -> str | None:
        """Return None when ``receipt`` names this complete intact archive.

        Order: receipt version, internal links, entry count, archive digest.
        Mismatch codes: ``version``, ``chain``, ``count``, ``digest``.
        """
        if receipt.version != ARCHIVE_RECEIPT_VERSION:
            return "version"
        with self._append_lock:
            if not self.verify()[0]:
                return "chain"
            if receipt.entry_count != len(self._entries):
                return "count"
            if receipt.digest != archive_digest(self.to_jsonl()):
                return "digest"
            return None

    def to_jsonl(self) -> str:
        """Serialize the audit log to newline-delimited JSON."""
        with self._append_lock:
            entries = tuple(islice(self._entries, len(self._entries)))
        return "\n".join(
            json.dumps(e.to_dict(), sort_keys=True, allow_nan=False) for e in entries
        )

    @classmethod
    def from_jsonl(cls, raw: str) -> MissionAuditLog:
        """Deserialize an audit log from newline-delimited JSON."""
        log = cls()
        for line in raw.split("\n"):
            if line.endswith("\r"):
                line = line[:-1]
            if line.strip():
                log._entries.append(AuditEntry(**json.loads(line)))
        return log
