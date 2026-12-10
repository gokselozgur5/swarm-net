"""Unit tests for swarm_net.fletcher16_checksum."""

from swarm_net.fletcher16_checksum import (
    Fletcher16State,
    check_bytes,
    fletcher16,
    verify_packet,
)


def test_standard_abcde_vector() -> None:
    assert fletcher16(b"abcde") == 0xC8F0


def test_streaming_matches_oneshot_and_resets() -> None:
    state = Fletcher16State()
    state.update(b"ab")
    state.update(b"cde")
    assert state.digest() == 0xC8F0
    state.reset()
    assert state.digest() == 0


def test_check_bytes_append_and_verify() -> None:
    payload = b"uav-telemetry-frame"
    packet = bytearray(payload + check_bytes(payload))
    assert verify_packet(packet)
    packet[3] ^= 0x01
    assert not verify_packet(packet)
    assert not verify_packet(b"\x00")
