"""Unit tests for XOR parity-block FEC packet recovery."""

import pytest

from swarm_net.fec_packet_recovery import encode_parity, recover_packet


def test_roundtrip_recovers_single_erasure() -> None:
    p0 = b"\x10\x20\x30\x40"
    p1 = b"\xaa\xbb\xcc\xdd"
    p2 = b"\x01\x02\x03\x04"
    parity = encode_parity([p0, p1, p2], packet_len=4)
    idx, rec = recover_packet([p0, None, p2], parity, packet_len=4)
    assert idx == 1
    assert rec == p1


def test_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError):
        encode_parity([], packet_len=4)
    with pytest.raises(ValueError):
        encode_parity([b"\x01\x02"], packet_len=4)
    with pytest.raises(ValueError):
        recover_packet([None, None], b"\x00\x00\x00\x00", packet_len=4)
    with pytest.raises(ValueError):
        recover_packet([None], b"\x00\x00", packet_len=4)
    with pytest.raises(ValueError):
        recover_packet([b"\x01\x02\x03\x04"], b"\x00\x00\x00\x00", packet_len=4)
