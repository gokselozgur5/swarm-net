import pytest

from swarm_net.mavlink_crc_frame import (
    MavlinkFrameHeader,
    MavlinkSeqTracker,
    crc16_mcrf4xx,
    encode_mavlink_frame,
    verify_mavlink_frame,
)


def test_crc16_known_vector() -> None:
    assert crc16_mcrf4xx(b"123456789") == 0x6F91


def test_encode_verify_and_seq_wrap() -> None:
    tracker = MavlinkSeqTracker()
    f1 = encode_mavlink_frame(MavlinkFrameHeader(254, 1, 1, 30), b"ok", 50)
    hdr1, p1, g1 = verify_mavlink_frame(f1, 50, tracker)
    assert (hdr1.seq, p1, g1) == (254, b"ok", 0)

    f2 = encode_mavlink_frame(MavlinkFrameHeader(1, 1, 1, 30), b"ok", 50)
    _, _, g2 = verify_mavlink_frame(f2, 50, tracker)
    assert (g2, tracker.total_gaps) == (2, 2)
    with pytest.raises(ValueError, match="crc mismatch"):
        verify_mavlink_frame(f2, 51, tracker)


def test_payload_and_frame_guards() -> None:
    hdr = MavlinkFrameHeader(0, 1, 1, 0)
    with pytest.raises(ValueError, match="invalid payload"):
        encode_mavlink_frame(hdr, b"", 0)
    with pytest.raises(ValueError, match="invalid payload"):
        encode_mavlink_frame(hdr, b"x" * 256, 0)
    with pytest.raises(ValueError, match="frame too short"):
        verify_mavlink_frame(b"short", 0, MavlinkSeqTracker())
