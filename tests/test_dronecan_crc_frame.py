import pytest

from swarm_net.dronecan_crc_frame import (
    TailByte,
    crc16_ccitt_false,
    decode_transfer,
    encode_transfer,
)


def test_crc16_ccitt_false_standard_vector() -> None:
    assert crc16_ccitt_false(b"123456789") == 0x29B1


def test_single_frame_roundtrip() -> None:
    frames = encode_transfer(b"uav!", 7)
    assert len(frames) == 1
    payload, tid = decode_transfer(frames)
    assert payload == b"uav!"
    assert tid == 7


def test_multi_frame_roundtrip_and_toggle() -> None:
    data = b"DroneCAN multi-frame payload"
    frames = encode_transfer(data, 19)
    assert len(frames) >= 4
    assert TailByte.unpack(frames[0][-1]).start_of_transfer
    assert not TailByte.unpack(frames[0][-1]).toggle
    assert TailByte.unpack(frames[1][-1]).toggle
    assert TailByte.unpack(frames[-1][-1]).end_of_transfer
    payload, tid = decode_transfer(frames)
    assert payload == data
    assert tid == 19


def test_rejects_invalid_transfer_id_and_empty_frame() -> None:
    with pytest.raises(ValueError, match="transfer_id"):
        encode_transfer(b"hi", 32)
    with pytest.raises(ValueError, match="empty"):
        decode_transfer([])
    with pytest.raises(ValueError, match="empty"):
        decode_transfer([b""])


def test_rejects_toggle_mismatch() -> None:
    frames = encode_transfer(b"123456789", 5)
    bad = bytearray(frames[1])
    bad[-1] ^= 0x20
    frames[1] = bytes(bad)
    with pytest.raises(ValueError, match="toggle mismatch"):
        decode_transfer(frames)
