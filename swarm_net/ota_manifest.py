"""Signed chunked OTA firmware manifest and SHA-256 verification."""

from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import hmac
import json
from typing import Dict, List


@dataclass(frozen=True)
class ChunkMeta:
    """Metadata for a single firmware chunk."""

    index: int
    size: int
    sha256: str


@dataclass(frozen=True)
class FirmwareManifest:
    """Signed OTA firmware manifest with chunk hashes."""

    version: str
    total_size: int
    firmware_sha256: str
    chunk_size: int
    chunks: List[ChunkMeta] = field(default_factory=list)
    signature: str = ""

    def canonical_payload(self) -> bytes:
        """Return deterministic JSON bytes for signing and verification."""
        body: Dict[str, object] = {
            "version": self.version,
            "total_size": self.total_size,
            "firmware_sha256": self.firmware_sha256,
            "chunk_size": self.chunk_size,
            "chunks": [
                {"index": c.index, "size": c.size, "sha256": c.sha256}
                for c in self.chunks
            ],
        }
        return json.dumps(body, sort_keys=True, separators=(",", ":")).encode("utf-8")
