"""Anti-entropy version-vector gossip digest comparator and delta generator."""

import math
from dataclasses import dataclass, field


@dataclass(frozen=True)
class DigestEntry:
    """A single key-version pair in a gossip digest."""

    key: str
    version: int


@dataclass(frozen=True)
class DigestDelta:
    """Delta computed between a local digest and a remote digest."""

    pull_keys: list[str] = field(default_factory=list)
    push_keys: list[str] = field(default_factory=list)


@dataclass
class GossipDigest:
    """Validated map of state keys to monotonic version numbers."""

    entries: dict[str, int] = field(default_factory=dict)

    @classmethod
    def from_entries(cls, entries: list[DigestEntry]) -> "GossipDigest":
        """Build a validated digest from a list of entries."""
        mapped: dict[str, int] = {}
        for entry in entries:
            if not entry.key.strip():
                raise ValueError("Digest key must not be empty")
            if entry.key in mapped:
                raise ValueError(f"Duplicate digest key: {entry.key}")
            if not math.isfinite(entry.version):
                raise ValueError("version must be finite")
            mapped[entry.key] = entry.version
        return cls(entries=mapped)

    def compute_delta(self, remote: "GossipDigest") -> DigestDelta:
        """Compute pull (missing/stale locally) and push (newer/extra locally) keys."""
        for version in self.entries.values():
            if not math.isfinite(version):
                raise ValueError("version must be finite")
        for version in remote.entries.values():
            if not math.isfinite(version):
                raise ValueError("version must be finite")
        pull_keys = [
            k for k, v in remote.entries.items() if self.entries.get(k, -1) < v
        ]
        push_keys = [
            k for k, v in self.entries.items() if remote.entries.get(k, -1) < v
        ]
        return DigestDelta(pull_keys=sorted(pull_keys), push_keys=sorted(push_keys))

    def merge_remote(self, remote: "GossipDigest") -> None:
        """Merge remote entries into local digest, keeping the maximum version."""
        for key, remote_ver in remote.entries.items():
            self.entries[key] = max(self.entries.get(key, remote_ver), remote_ver)
