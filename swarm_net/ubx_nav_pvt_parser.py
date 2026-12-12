from __future__ import annotations

from dataclasses import dataclass
import math
import struct

_I32_MIN = -2147483648
_I32_MAX = 2147483647


def _scaled_i32(value: float, scale: float) -> int:
    if not math.isfinite(value):
        raise ValueError("non-finite UBX field")
    scaled = value * scale
    if scaled >= 0:
        rounded = math.floor(scaled + 0.5)
    else:
        rounded = -math.floor(-scaled + 0.5)
    if rounded < _I32_MIN or rounded > _I32_MAX:
        raise ValueError("UBX field out of int32 range")
    return int(rounded)


@dataclass(frozen=True)
class UbxNavPvt:
    fix_type: int
    lat_deg: float
    lon_deg: float
    height_m: float
    gspeed_mps: float


def fletcher8(data: bytes) -> tuple[int, int]:
    ck_a = 0
    ck_b = 0
    for b in data:
        ck_a = (ck_a + b) & 0xFF
        ck_b = (ck_b + ck_a) & 0xFF
    return ck_a, ck_b


def parse_nav_pvt(frame: bytes) -> UbxNavPvt:
    if len(frame) < 8 or frame[0] != 0xB5 or frame[1] != 0x62:
        raise ValueError("bad UBX sync bytes")
    if frame[2] != 0x01 or frame[3] != 0x07:
        raise ValueError("wrong UBX class/id")
    length = struct.unpack_from("<H", frame, 4)[0]
    if length != 92 or len(frame) != 8 + length:
        raise ValueError("wrong UBX payload length")
    ck_a, ck_b = fletcher8(frame[2 : 6 + length])
    if ck_a != frame[6 + length] or ck_b != frame[7 + length]:
        raise ValueError("bad UBX checksum")
    p = frame[6 : 6 + length]
    lon, lat, height = struct.unpack_from("<iii", p, 24)
    gspeed = struct.unpack_from("<i", p, 60)[0]
    return UbxNavPvt(p[20], lat * 1e-7, lon * 1e-7, height * 1e-3, gspeed * 1e-3)


def encode_nav_pvt(nav: UbxNavPvt) -> bytes:
    if not (-90.0 <= nav.lat_deg <= 90.0) or not (-180.0 <= nav.lon_deg <= 180.0):
        raise ValueError("UBX field out of range")
    lon = _scaled_i32(nav.lon_deg, 1e7)
    lat = _scaled_i32(nav.lat_deg, 1e7)
    height = _scaled_i32(nav.height_m, 1e3)
    speed = _scaled_i32(nav.gspeed_mps, 1e3)
    payload = bytearray(92)
    payload[20] = nav.fix_type & 0xFF
    struct.pack_into("<iii", payload, 24, lon, lat, height)
    struct.pack_into("<i", payload, 60, speed)
    body = b"\x01\x07" + struct.pack("<H", 92) + bytes(payload)
    ck_a, ck_b = fletcher8(body)
    return b"\xb5\x62" + body + bytes([ck_a, ck_b])
