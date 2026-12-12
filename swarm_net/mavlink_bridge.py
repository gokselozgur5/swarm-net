"""Minimal MAVLink v2 frame codec for HEARTBEAT, COMMAND_LONG, and SET_POSITION_TARGET_LOCAL_NED."""

from __future__ import annotations

import struct

MAVLINK_V2_STX = 0xFD
MSG_HEARTBEAT = 0
MSG_COMMAND_LONG = 76
MSG_SET_POSITION_TARGET_LOCAL_NED = 84

CRC_EXTRA: dict[int, int] = {
    MSG_HEARTBEAT: 50,
    MSG_COMMAND_LONG: 152,
    MSG_SET_POSITION_TARGET_LOCAL_NED: 143,
}


def crc16_mcrf4xx(data: bytes, crc_extra: int) -> int:
    """Compute MAVLink X.25 / MCRF4XX CRC-16 over header+payload+crc_extra."""
    crc = 0xFFFF
    for byte in (*data, crc_extra & 0xFF):
        tmp = byte ^ (crc & 0xFF)
        tmp ^= (tmp << 4) & 0xFF
        crc = ((crc >> 8) ^ (tmp << 8) ^ (tmp << 3) ^ (tmp >> 4)) & 0xFFFF
    return crc


def encode_frame(msg_id: int, payload: bytes, seq: int = 0, sys_id: int = 1, comp_id: int = 1) -> bytes:
    """Encode a MAVLink v2 frame with header, payload, and CRC-16."""
    if msg_id not in CRC_EXTRA:
        raise ValueError(f"Unsupported MAVLink message ID: {msg_id}")
    if len(payload) > 255:
        raise ValueError("MAVLink payload exceeds 255 bytes")
    msg_bytes = msg_id.to_bytes(3, "little")
    header = bytes([len(payload), 0, 0, seq & 0xFF, sys_id & 0xFF, comp_id & 0xFF]) + msg_bytes
    crc = crc16_mcrf4xx(header + payload, CRC_EXTRA[msg_id])
    return bytes([MAVLINK_V2_STX]) + header + payload + struct.pack("<H", crc)


def decode_frame(raw: bytes) -> tuple[int, int, int, int, bytes]:
    """Decode and validate a MAVLink v2 frame into (seq, sys_id, comp_id, msg_id, payload)."""
    if len(raw) < 12 or raw[0] != MAVLINK_V2_STX:
        raise ValueError("Invalid MAVLink v2 frame header")
    if raw[2] != 0:
        raise ValueError("Unsupported MAVLink v2 incompatibility flags")
    length = raw[1]
    if len(raw) != 12 + length:
        raise ValueError(f"Frame length mismatch: expected {12 + length}, got {len(raw)}")
    msg_id = int.from_bytes(raw[7:10], "little")
    if msg_id not in CRC_EXTRA:
        raise ValueError(f"Unsupported MAVLink message ID: {msg_id}")
    payload = raw[10 : 10 + length]
    expected_crc = crc16_mcrf4xx(raw[1 : 10 + length], CRC_EXTRA[msg_id])
    (actual_crc,) = struct.unpack("<H", raw[10 + length : 12 + length])
    if actual_crc != expected_crc:
        raise ValueError("MAVLink v2 CRC mismatch")
    return raw[4], raw[5], raw[6], msg_id, payload


_HEARTBEAT_FMT = "<IBBBBB"
_COMMAND_LONG_FMT = "<fffffffHBBB"


def _unpack_padded(fmt: str, payload: bytes) -> tuple[object, ...]:
    """Zero-pad short MAVLink v2 payloads and ignore trailing extension bytes."""
    size = struct.calcsize(fmt)
    return struct.unpack(fmt, payload[:size].ljust(size, b"\x00"))


def _require_int(value: object) -> int:
    if type(value) is int:
        return value
    raise ValueError("MAVLink field is not an integer")


def _require_float(value: object) -> float:
    if type(value) is float:
        return value
    raise ValueError("MAVLink field is not a float")


def encode_heartbeat(
    custom_mode: int = 0,
    mav_type: int = 2,
    autopilot: int = 3,
    base_mode: int = 0,
    system_status: int = 4,
    mavlink_version: int = 3,
    seq: int = 0,
    sys_id: int = 1,
    comp_id: int = 1,
) -> bytes:
    """Encode a MAVLink v2 HEARTBEAT (msg_id=0) frame."""
    payload = struct.pack(_HEARTBEAT_FMT, custom_mode, mav_type, autopilot, base_mode, system_status, mavlink_version)
    return encode_frame(MSG_HEARTBEAT, payload, seq=seq, sys_id=sys_id, comp_id=comp_id)


def decode_heartbeat(payload: bytes) -> dict[str, int]:
    """Decode a HEARTBEAT payload into a dictionary of fields."""
    fields = tuple(_require_int(field) for field in _unpack_padded(_HEARTBEAT_FMT, payload))
    keys = ("custom_mode", "mav_type", "autopilot", "base_mode", "system_status", "mavlink_version")
    return dict(zip(keys, fields, strict=True))


def encode_command_long(
    command: int,
    target_system: int = 1,
    target_component: int = 1,
    confirmation: int = 0,
    params: tuple[float, float, float, float, float, float, float] = (0.0,) * 7,
    seq: int = 0,
    sys_id: int = 1,
    comp_id: int = 1,
) -> bytes:
    """Encode a MAVLink v2 COMMAND_LONG (msg_id=76) frame."""
    payload = struct.pack(_COMMAND_LONG_FMT, *params, command, target_system, target_component, confirmation)
    return encode_frame(MSG_COMMAND_LONG, payload, seq=seq, sys_id=sys_id, comp_id=comp_id)


def decode_command_long(payload: bytes) -> dict[str, float | int | tuple[float, ...]]:
    """Decode a COMMAND_LONG payload into command, targets, confirmation, and params."""
    raw = _unpack_padded(_COMMAND_LONG_FMT, payload)
    params = tuple(_require_float(value) for value in raw[:7])
    command, target_system, target_component, confirmation = (_require_int(value) for value in raw[7:])
    return {
        "command": command,
        "target_system": target_system,
        "target_component": target_component,
        "confirmation": confirmation,
        "params": params,
    }


_POS_TARGET_LOCAL_NED_FMT = "<IfffffffffffHBBB"


def encode_set_position_target_local_ned(
    time_boot_ms: int,
    x: float,
    y: float,
    z: float,
    vx: float = 0.0,
    vy: float = 0.0,
    vz: float = 0.0,
    afx: float = 0.0,
    afy: float = 0.0,
    afz: float = 0.0,
    yaw: float = 0.0,
    yaw_rate: float = 0.0,
    type_mask: int = 0b0000_1111_1111_1000,
    target_system: int = 1,
    target_component: int = 1,
    coordinate_frame: int = 1,
    seq: int = 0,
    sys_id: int = 1,
    comp_id: int = 1,
) -> bytes:
    """Encode a MAVLink v2 SET_POSITION_TARGET_LOCAL_NED (msg_id=84) frame."""
    payload = struct.pack(
        _POS_TARGET_LOCAL_NED_FMT,
        time_boot_ms, x, y, z, vx, vy, vz, afx, afy, afz, yaw, yaw_rate,
        type_mask, target_system, target_component, coordinate_frame,
    )
    return encode_frame(MSG_SET_POSITION_TARGET_LOCAL_NED, payload, seq=seq, sys_id=sys_id, comp_id=comp_id)


def decode_set_position_target_local_ned(payload: bytes) -> dict[str, float | int]:
    """Decode a SET_POSITION_TARGET_LOCAL_NED payload into a field dictionary."""
    raw = _unpack_padded(_POS_TARGET_LOCAL_NED_FMT, payload)
    keys = (
        "time_boot_ms", "x", "y", "z", "vx", "vy", "vz",
        "afx", "afy", "afz", "yaw", "yaw_rate",
        "type_mask", "target_system", "target_component", "coordinate_frame",
    )
    numbers: list[int | float] = [_require_int(raw[0])]
    numbers.extend(_require_float(value) for value in raw[1:12])
    numbers.extend(_require_int(value) for value in raw[12:])
    return dict(zip(keys, numbers, strict=True))
