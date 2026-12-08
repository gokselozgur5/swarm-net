"""Signed chunked OTA firmware manifest and SHA-256 verification."""

from __future__ import annotations

from dataclasses import dataclass, field
import hashlib
import hmac
import json
from typing import Dict, List

from swarm_net.mission_checksum import _is_sha256_hex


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


def _require_signing_key(secret_key: bytes) -> None:
    if not secret_key:
        raise ValueError("signing key is required")


def _sign_payload(payload: bytes, secret_key: bytes) -> str:
    return hmac.new(secret_key, payload, hashlib.sha256).hexdigest()


def build_manifest(
    version: str,
    firmware: bytes,
    secret_key: bytes,
    chunk_size: int = 4096,
) -> FirmwareManifest:
    """Split firmware into chunks, hash each chunk, and sign the manifest."""
    if chunk_size <= 0:
        raise ValueError("chunk_size must be positive")
    _require_signing_key(secret_key)
    chunks: List[ChunkMeta] = []
    for idx, offset in enumerate(range(0, len(firmware), chunk_size)):
        part = firmware[offset : offset + chunk_size]
        chunks.append(
            ChunkMeta(index=idx, size=len(part), sha256=hashlib.sha256(part).hexdigest())
        )
    unsigned = FirmwareManifest(
        version=version,
        total_size=len(firmware),
        firmware_sha256=hashlib.sha256(firmware).hexdigest(),
        chunk_size=chunk_size,
        chunks=chunks,
    )
    sig = _sign_payload(unsigned.canonical_payload(), secret_key)
    return FirmwareManifest(
        version=unsigned.version,
        total_size=unsigned.total_size,
        firmware_sha256=unsigned.firmware_sha256,
        chunk_size=unsigned.chunk_size,
        chunks=unsigned.chunks,
        signature=sig,
    )


def verify_manifest_signature(manifest: FirmwareManifest, secret_key: bytes) -> bool:
    """Verify HMAC-SHA256 signature of a firmware manifest."""
    if not _is_sha256_hex(manifest.signature):
        return False
    _require_signing_key(secret_key)
    expected = _sign_payload(manifest.canonical_payload(), secret_key)
    return hmac.compare_digest(expected, manifest.signature.lower())


def verify_chunk(manifest: FirmwareManifest, index: int, data: bytes) -> bool:
    """Verify a single chunk's size and SHA-256 digest against the manifest."""
    if index < 0 or index >= len(manifest.chunks):
        return False
    meta = manifest.chunks[index]
    return len(data) == meta.size and hashlib.sha256(data).hexdigest() == meta.sha256


def assemble_and_verify(manifest: FirmwareManifest, chunks: List[bytes], secret_key: bytes) -> bytes:
    """Verify signature, all chunks, and full firmware SHA-256, returning assembled bytes."""
    if not verify_manifest_signature(manifest, secret_key):
        raise ValueError("invalid manifest signature")
    if len(chunks) != len(manifest.chunks):
        raise ValueError("chunk count mismatch")
    for idx, part in enumerate(chunks):
        if not verify_chunk(manifest, idx, part):
            raise ValueError(f"chunk {idx} failed verification")
    assembled = b"".join(chunks)
    if len(assembled) != manifest.total_size or hashlib.sha256(assembled).hexdigest() != manifest.firmware_sha256:
        raise ValueError("assembled firmware hash mismatch")
    return assembled
