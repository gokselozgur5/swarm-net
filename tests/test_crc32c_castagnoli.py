"""Unit tests for swarm_net.crc32c_castagnoli."""

from swarm_net.crc32c_castagnoli import Crc32cState, crc32c, verify_crc32c


def test_rfc3720_test_vector() -> None:
    assert crc32c(b"123456789") == 0xE3069283


def test_empty_input_returns_zero() -> None:
    assert crc32c(b"") == 0x00000000


def test_streaming_matches_one_shot_and_reset() -> None:
    hasher = Crc32cState()
    hasher.update(b"1234")
    hasher.update(b"56789")
    assert hasher.finalize() == 0xE3069283

    hasher.reset()
    hasher.update(b"123456789")
    assert hasher.finalize() == 0xE3069283


def test_verify_detects_corruption() -> None:
    payload = b"blackbox-frame-01"
    checksum = crc32c(payload)
    assert verify_crc32c(payload, checksum)
    assert not verify_crc32c(b"blackbox-frame-02", checksum)
    assert not verify_crc32c(payload, checksum ^ 1)
