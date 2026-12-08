"""Unit tests for MAVLink v2 bridge frame encoding and decoding."""

import pytest

from swarm_net.mavlink_bridge import (
    MAVLINK_V2_STX,
    MSG_COMMAND_LONG,
    MSG_HEARTBEAT,
    MSG_SET_POSITION_TARGET_LOCAL_NED,
    decode_command_long,
    decode_frame,
    decode_heartbeat,
    decode_set_position_target_local_ned,
    encode_command_long,
    encode_frame,
    encode_heartbeat,
    encode_set_position_target_local_ned,
)


def test_heartbeat_roundtrip() -> None:
    raw = encode_heartbeat(custom_mode=42, mav_type=2, autopilot=3, base_mode=128, system_status=4, seq=7, sys_id=3, comp_id=1)
    seq, sys_id, comp_id, msg_id, payload = decode_frame(raw)
    assert (seq, sys_id, comp_id, msg_id) == (7, 3, 1, MSG_HEARTBEAT)
    decoded = decode_heartbeat(payload)
    assert decoded["custom_mode"] == 42
    assert decoded["base_mode"] == 128


def test_command_long_roundtrip() -> None:
    params = (1.0, 2.0, 0.0, 0.0, 10.5, -3.25, 0.0)
    raw = encode_command_long(command=400, target_system=2, target_component=1, confirmation=1, params=params, seq=9)
    seq, _, _, msg_id, payload = decode_frame(raw)
    assert (seq, msg_id) == (9, MSG_COMMAND_LONG)
    decoded = decode_command_long(payload)
    assert decoded["command"] == 400
    assert decoded["target_system"] == 2
    assert decoded["params"] == pytest.approx(params)


def test_set_position_target_local_ned_roundtrip() -> None:
    raw = encode_set_position_target_local_ned(time_boot_ms=1234, x=1.5, y=-2.5, z=-5.0, yaw=1.57, seq=11)
    seq, _, _, msg_id, payload = decode_frame(raw)
    assert (seq, msg_id) == (11, MSG_SET_POSITION_TARGET_LOCAL_NED)
    decoded = decode_set_position_target_local_ned(payload)
    assert decoded["time_boot_ms"] == 1234
    assert decoded["x"] == pytest.approx(1.5)
    assert decoded["z"] == pytest.approx(-5.0)
    assert decoded["yaw"] == pytest.approx(1.57)


def test_invalid_frame_errors() -> None:
    raw = encode_heartbeat()
    corrupted = raw[:-1] + bytes([raw[-1] ^ 0xFF])
    with pytest.raises(ValueError, match="CRC mismatch"):
        decode_frame(corrupted)
    with pytest.raises(ValueError, match="Invalid MAVLink v2 frame header"):
        decode_frame(b"\xfe\x01\x02")
    with pytest.raises(ValueError, match="Unsupported MAVLink message ID"):
        encode_frame(999, b"\x00")


def test_incompatible_headers_are_rejected_before_payload_processing() -> None:
    header = bytearray(12)
    header[0] = MAVLINK_V2_STX
    for flags in (1, 128, 255):
        header[2] = flags
        with pytest.raises(ValueError, match="incompatibility flags"):
            decode_frame(bytes(header))


def test_encode_payload_length_boundary() -> None:
    payload = bytes(255)
    assert decode_frame(encode_frame(0, payload))[-1] == payload
    with pytest.raises(ValueError):
        encode_frame(0, bytes(256))
