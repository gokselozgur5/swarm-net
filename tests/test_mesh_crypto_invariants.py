"""Invariant and boundary tests for swarm_net.mesh_crypto."""

from __future__ import annotations

import pytest

from swarm_net.mesh_crypto import MeshCrypto, NonceWindow, SignedFrame


def test_sign_verify_roundtrip_fidelity() -> None:
    crypto = MeshCrypto("k1", b"super-secret-key")
    for payload in (b"", b"\x00\xff" * 16, b"telemetry-frame"):
        frame = crypto.sign(payload, sender_id="node-a")
        assert frame.key_id == "k1"
        assert frame.sender_id == "node-a"
        assert frame.payload == payload
        assert crypto.verify(frame) is True


def test_empty_and_control_nonce_and_truncated_mac_rejected() -> None:
    crypto = MeshCrypto("k1", b"super-secret-key")
    valid = crypto.sign(b"hello", nonce="42", sender_id="node-a")
    truncated_mac = SignedFrame(valid.key_id, valid.nonce, valid.payload, valid.mac[:-2], valid.sender_id)
    assert crypto.verify(truncated_mac) is False
    empty_nonce = crypto.sign(b"hello", nonce="", sender_id="node-a")
    assert crypto.verify(empty_nonce) is False
    ctrl_nonce = crypto.sign(b"hello", nonce="bad\x00nonce", sender_id="node-a")
    assert crypto.verify(ctrl_nonce) is False


def test_single_bit_tamper_rejected_across_all_fields() -> None:
    crypto = MeshCrypto("k1", b"super-secret-key")
    frame = crypto.sign(b"critical-command", nonce="100", sender_id="node-a")

    flipped_payload = bytes([frame.payload[0] ^ 0x01]) + frame.payload[1:]
    flipped_mac_char = "0" if frame.mac[0] != "0" else "1"
    tampered_frames = [
        SignedFrame(frame.key_id, frame.nonce, flipped_payload, frame.mac, frame.sender_id),
        SignedFrame(frame.key_id, frame.nonce, frame.payload, flipped_mac_char + frame.mac[1:], frame.sender_id),
        SignedFrame(frame.key_id, "101", frame.payload, frame.mac, frame.sender_id),
        SignedFrame(frame.key_id, frame.nonce, frame.payload, frame.mac, "node-b"),
        SignedFrame("k2", frame.nonce, frame.payload, frame.mac, frame.sender_id),
    ]
    for tampered in tampered_frames:
        assert crypto.verify(tampered) is False
    assert crypto.verify(frame) is True


def test_replay_window_rejects_duplicates_and_stale_numeric_nonces() -> None:
    crypto = MeshCrypto("k1", b"super-secret-key", window_capacity=4)
    f10 = crypto.sign(b"m10", nonce="10", sender_id="node-a")
    f8 = crypto.sign(b"m8", nonce="8", sender_id="node-a")
    f5 = crypto.sign(b"m5", nonce="5", sender_id="node-a")

    assert crypto.verify(f10) is True
    assert crypto.verify(f10) is False
    assert crypto.verify(f8) is True
    assert crypto.verify(f8) is False
    assert crypto.verify(f5) is False


def test_replay_window_rejects_duplicate_opaque_nonces() -> None:
    win = NonceWindow(capacity=2)
    assert win.accept("op-1") is True
    assert win.accept("op-1") is False
    assert win.accept("op-2") is True
    assert win.accept("op-3") is True
    assert win.accept("op-1") is True


def test_key_rotation_retains_previous_and_evicts_older_keys() -> None:
    crypto = MeshCrypto("k1", b"secret-1")
    f_k1 = crypto.sign(b"p1", nonce="1", sender_id="node-a")

    crypto.rotate_key("k2", b"secret-2")
    f_k2 = crypto.sign(b"p2", nonce="2", sender_id="node-a")
    assert crypto.verify(f_k1) is True
    assert crypto.verify(f_k2) is True

    crypto.rotate_key("k3", b"secret-3")
    f_k1_late = crypto.sign(b"p1b", nonce="3", sender_id="node-a")
    assert crypto.verify(f_k1) is False
    assert crypto.verify(SignedFrame("k1", "3", b"p1b", f_k1_late.mac, "node-a")) is False

    with pytest.raises(ValueError):
        crypto.rotate_key("k3", b"secret-3-dup")
    with pytest.raises(ValueError):
        crypto.rotate_key("", b"secret-4")
