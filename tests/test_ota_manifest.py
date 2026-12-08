"""Unit tests for signed chunked OTA firmware manifest and SHA-256 verification."""

import hashlib
import hmac
from dataclasses import replace

import pytest

import swarm_net.ota_manifest as ota_manifest
from swarm_net.ota_manifest import (
    assemble_and_verify,
    build_manifest,
    verify_chunk,
    verify_manifest_signature,
)

KEY = b"super-secret-ota-key"
FIRMWARE = b"SWARM_FW_V1_" * 100


def test_build_and_verify_manifest_roundtrip() -> None:
    manifest = build_manifest("1.2.3", FIRMWARE, KEY, chunk_size=256)
    assert manifest.version == "1.2.3"
    assert manifest.total_size == len(FIRMWARE)
    assert verify_manifest_signature(manifest, KEY)
    assert not verify_manifest_signature(manifest, b"wrong-key")


def test_verify_chunk_and_assemble() -> None:
    manifest = build_manifest("1.2.3", FIRMWARE, KEY, chunk_size=300)
    chunks = [FIRMWARE[i : i + 300] for i in range(0, len(FIRMWARE), 300)]
    assert all(verify_chunk(manifest, idx, part) for idx, part in enumerate(chunks))
    assert not verify_chunk(manifest, -1, chunks[0])
    assert not verify_chunk(manifest, 0, b"corrupted")
    assert assemble_and_verify(manifest, chunks, KEY) == FIRMWARE


def test_assemble_rejects_tampering_and_invalid_chunk_size() -> None:
    with pytest.raises(ValueError, match="chunk_size"):
        build_manifest("1.0.0", FIRMWARE, KEY, chunk_size=0)
    manifest = build_manifest("1.0.0", FIRMWARE, KEY, chunk_size=300)
    chunks = [FIRMWARE[i : i + 300] for i in range(0, len(FIRMWARE), 300)]
    with pytest.raises(ValueError, match="signature"):
        assemble_and_verify(manifest, chunks, b"wrong-key")
    with pytest.raises(ValueError, match="count"):
        assemble_and_verify(manifest, chunks[:-1], KEY)
    bad_chunks = list(chunks)
    bad_chunks[1] = b"X" * len(bad_chunks[1])
    with pytest.raises(ValueError, match="chunk 1"):
        assemble_and_verify(manifest, bad_chunks, KEY)


def test_signature_verification_rejects_malformed_text() -> None:
    from dataclasses import replace

    manifest = build_manifest("1.0.0", b"fw", KEY, chunk_size=8)
    non_ascii = "ö" * 64
    upper = replace(manifest, signature=manifest.signature.upper())
    assert verify_manifest_signature(upper, KEY)
    assert not verify_manifest_signature(upper, b"wrong-key")
    assert not verify_manifest_signature(replace(manifest, signature=non_ascii), KEY)
    assert not verify_manifest_signature(replace(manifest, signature=""), KEY)
    assert not verify_manifest_signature(replace(manifest, signature=manifest.signature[:8]), KEY)
    assert verify_manifest_signature(manifest, KEY)
    assert not verify_manifest_signature(replace(manifest, signature="ab" * 32), KEY)


def test_empty_key_rejected_before_signing_primitive(monkeypatch: pytest.MonkeyPatch) -> None:
    calls: list[bytes] = []
    real_sign = ota_manifest._sign_payload

    def spy(payload: bytes, secret_key: bytes) -> str:
        calls.append(secret_key)
        return real_sign(payload, secret_key)

    good = build_manifest("1.0.0", b"fw", KEY, chunk_size=8)
    monkeypatch.setattr(ota_manifest, "_sign_payload", spy)
    with pytest.raises(ValueError):
        build_manifest("1.0.0", b"fw", b"", chunk_size=8)
    assert calls == []
    forged = replace(
        good,
        signature=hmac.new(b"", good.canonical_payload(), hashlib.sha256).hexdigest(),
    )
    with pytest.raises(ValueError):
        verify_manifest_signature(forged, b"")
    assert calls == []
    assert verify_manifest_signature(good, KEY)
