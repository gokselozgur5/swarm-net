"""Unit tests for CRC-8/MAXIM-DOW checksum and frame verifier."""

from swarm_net.crc8_maxim_dallas import (
    Crc8MaximDallas,
    crc8_maxim_dallas,
    verify_crc8_maxim_dallas,
)


def test_standard_vector_123456789() -> None:
    assert crc8_maxim_dallas(b"123456789") == 0xA1


def test_empty_and_streaming_reset() -> None:
    crc = Crc8MaximDallas()
    assert crc.finalize() == 0x00
    crc.update(b"1234")
    crc.update(b"56789")
    assert crc.finalize() == 0xA1
    crc.reset()
    assert crc.finalize() == 0x00


def test_verify_valid_corrupt_and_empty_frames() -> None:
    payload = bytes([0x28, 0xFF, 0x4C, 0x01, 0x00, 0x00, 0x00])
    frame = bytearray(payload)
    frame.append(crc8_maxim_dallas(payload))
    assert verify_crc8_maxim_dallas(frame) is True

    frame[2] ^= 0x01
    assert verify_crc8_maxim_dallas(frame) is False
    assert verify_crc8_maxim_dallas(b"") is False
