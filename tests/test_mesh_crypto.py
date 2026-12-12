"""Unit tests for HMAC-SHA256 frame signing, replay-nonce window, and key rotation."""

from dataclasses import replace
import struct
import pytest

from swarm_net.mesh_crypto import MeshCrypto, NonceWindow, SignedFrame


def test_sign_and_verify_roundtrip() -> None:
    sender = MeshCrypto("k1", b"secret-one")
    receiver = MeshCrypto("k1", b"secret-one")
    frame = sender.sign(b"telemetry:42")
    assert receiver.verify(frame) is True


def test_tampered_payload_fails_verification() -> None:
    crypto = MeshCrypto("k1", b"secret-one")
    frame = crypto.sign(b"telemetry:42")
    tampered = replace(frame, payload=b"telemetry:99")
    assert crypto.verify(tampered) is False


def test_replay_nonce_rejected_and_evicted_after_capacity() -> None:
    crypto = MeshCrypto("k1", b"secret-one", window_capacity=2)
    f1 = crypto.sign(b"a", nonce="n1")
    f2 = crypto.sign(b"b", nonce="n2")
    f3 = crypto.sign(b"c", nonce="n3")
    assert crypto.verify(f1) is True
    assert crypto.verify(f1) is False
    assert crypto.verify(f2) is True
    assert crypto.verify(f3) is True
    assert crypto.verify(f1) is True


def test_numeric_nonce_accepts_in_window_gap() -> None:
    window = NonceWindow(capacity=64)
    assert window.accept("100") is True
    assert window.accept("50") is True
    assert window.accept("50") is False


def test_numeric_nonce_behind_bound_rejected_if_unseen() -> None:
    window = NonceWindow(capacity=4)
    assert window.accept("100") is True
    assert window.accept("95") is False


def test_empty_nonce_rejected() -> None:
    assert NonceWindow(capacity=8).accept("") is False


def test_key_rotation_grace_and_eviction() -> None:
    sender = MeshCrypto("k1", b"secret-one")
    receiver = MeshCrypto("k1", b"secret-one")
    f_k1 = sender.sign(b"before-rotate")

    sender.rotate_key("k2", b"secret-two")
    receiver.rotate_key("k2", b"secret-two")
    f_k2 = sender.sign(b"after-rotate")

    assert receiver.verify(f_k1) is True
    assert receiver.verify(f_k2) is True

    receiver.rotate_key("k3", b"secret-three")
    f_k1_late = MeshCrypto("k1", b"secret-one").sign(b"too-old")
    assert receiver.verify(f_k1_late) is False


def test_invalid_inputs_raise() -> None:
    with pytest.raises(ValueError):
        NonceWindow(capacity=0)
    with pytest.raises(ValueError):
        MeshCrypto("", b"secret")


def test_numeric_bitmap_bounded_by_capacity() -> None:
    window = NonceWindow(capacity=64)
    for seq in range(1, 5001):
        assert window.accept(str(seq)) is True
    assert window._bitmap.bit_length() <= 64


def test_opaque_nonces_released_on_key_eviction() -> None:
    crypto = MeshCrypto("k1", b"secret-one", window_capacity=16)
    for idx in range(200):
        frame = crypto.sign(f"msg:{idx}".encode("utf-8"))
        assert crypto.verify(frame) is True

    crypto.rotate_key("k2", b"secret-two")
    crypto.rotate_key("k3", b"secret-three")

    windows = getattr(crypto, "_windows", None)
    if windows is not None:
        assert "k1" not in windows
        total_opaque = sum(len(win._opaque_seen) for win in windows.values())
    else:
        total_opaque = len(crypto._nonces._opaque_seen)
    assert total_opaque == 0


def test_key_rotation_resets_counter_window() -> None:
    sender = MeshCrypto("k1", b"secret-one", window_capacity=64)
    receiver = MeshCrypto("k1", b"secret-one", window_capacity=64)
    for seq in range(1, 501):
        assert receiver.verify(sender.sign(b"m", nonce=str(seq))) is True

    sender.rotate_key("k2", b"secret-two")
    receiver.rotate_key("k2", b"secret-two")
    for seq in ("1", "2", "250", "500"):
        assert receiver.verify(sender.sign(b"m", nonce=seq)) is True


def test_shared_key_isolates_per_sender_windows_and_binds_mac() -> None:
    drone_a = MeshCrypto("k1", b"group-secret", window_capacity=64)
    drone_b = MeshCrypto("k1", b"group-secret", window_capacity=64)
    receiver = MeshCrypto("k1", b"group-secret", window_capacity=64)

    assert receiver.verify(drone_a.sign(b"a", nonce="5000", sender_id="drone-a")) is True
    f_b1 = drone_b.sign(b"b", nonce="1", sender_id="drone-b")
    f_b2 = drone_b.sign(b"b", nonce="2", sender_id="drone-b")
    assert receiver.verify(f_b1) is True
    assert receiver.verify(f_b2) is True
    assert receiver.verify(f_b1) is False

    spoofed = replace(f_b2, sender_id="drone-c")
    assert receiver.verify(spoofed) is False


def test_opaque_nonces_bounded_by_capacity() -> None:
    window = NonceWindow(capacity=64)
    for idx in range(10000):
        assert window.accept(f"opaque-{idx}") is True
    assert len(window._opaque_seen) <= 64
    assert window.accept("opaque-9999") is False


def test_boundary_shifted_payload_into_nonce_rejected() -> None:
    sender = MeshCrypto("k1", b"secret-one")
    receiver = MeshCrypto("k1", b"secret-one")
    frame = sender.sign(b"\x01\x00GOTO 120.0 40.0 30.0")
    assert receiver.verify(frame) is True
    assert receiver.verify(frame) is False

    forged = SignedFrame("k1", frame.nonce + "\x00\x01", b"GOTO 120.0 40.0 30.0", frame.mac)
    assert receiver.verify(forged) is False

    packed = struct.pack("<If", 7, 12.5)
    f41 = sender.sign(packed, nonce="41")
    f42 = sender.sign(b"ok", nonce="42")
    assert receiver.verify(f41) is True
    assert receiver.verify(f42) is True
    shifted = SignedFrame("k1", "41\x00\x07", packed[2:], f41.mac)
    assert receiver.verify(shifted) is False


def test_control_char_nonces_rejected() -> None:
    window = NonceWindow(capacity=16)
    assert window.accept("bad\x00nonce") is False
    assert window.accept("bad\nnonce") is False
    assert window.accept("bad\x7fnonce") is False


def test_frames_older_than_window_cannot_be_replayed() -> None:
    crypto = MeshCrypto("k1", b"secret-one", window_capacity=4)
    first = crypto.sign(b"arm-weapons")
    assert crypto.verify(first) is True
    assert crypto.verify(first) is False
    for _ in range(4):
        assert crypto.verify(crypto.sign(b"fresh")) is True
    assert crypto.verify(first) is False


def test_oversized_integer_nonce_rejected() -> None:
    window = NonceWindow(capacity=4)
    assert window.accept("1") is True
    assert window.accept(str(1 << 64)) is False
    assert window.accept("2") is True


def test_sender_windows_stay_bounded() -> None:
    crypto = MeshCrypto("k1", b"secret-one", window_capacity=4)
    for idx in range(20):
        frame = crypto.sign(b"m", nonce="1", sender_id=f"s{idx}")
        assert crypto.verify(frame) is True
    assert len(crypto._windows) <= 4
