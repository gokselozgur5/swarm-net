"""2D and 3D Morton Z-order bit-interleaving spatial codec."""

from __future__ import annotations

MAX_2D_COORD = 0xFFFF
MAX_3D_COORD = 0x03FF


def _check_bounds(name: str, value: int, limit: int) -> None:
    if not isinstance(value, int) or isinstance(value, bool):
        raise TypeError(f"{name} must be an int")
    if value < 0 or value > limit:
        raise ValueError(f"{name}={value} out of range [0, {limit}]")


def _part1by1(n: int) -> int:
    x = n & 0xFFFF
    x = (x | (x << 8)) & 0x00FF00FF
    x = (x | (x << 4)) & 0x0F0F0F0F
    x = (x | (x << 2)) & 0x33333333
    return (x | (x << 1)) & 0x55555555


def _compact1by1(code: int) -> int:
    x = code & 0x55555555
    x = (x | (x >> 1)) & 0x33333333
    x = (x | (x >> 2)) & 0x0F0F0F0F
    x = (x | (x >> 4)) & 0x00FF00FF
    return (x | (x >> 8)) & 0x0000FFFF


def encode_2d(x: int, y: int) -> int:
    """Encode 2D 16-bit coordinates into a 32-bit Morton Z-order code."""
    _check_bounds("x", x, MAX_2D_COORD)
    _check_bounds("y", y, MAX_2D_COORD)
    return _part1by1(x) | (_part1by1(y) << 1)


def decode_2d(code: int) -> tuple[int, int]:
    """Decode a 32-bit Morton Z-order code into (x, y) 16-bit coordinates."""
    _check_bounds("code", code, 0xFFFFFFFF)
    return (_compact1by1(code), _compact1by1(code >> 1))


def _part1by2(n: int) -> int:
    x = n & 0x03FF
    x = (x | (x << 16)) & 0x030000FF
    x = (x | (x << 8)) & 0x0300F00F
    x = (x | (x << 4)) & 0x030C30C3
    return (x | (x << 2)) & 0x09249249


def _compact1by2(code: int) -> int:
    x = code & 0x09249249
    x = (x | (x >> 2)) & 0x030C30C3
    x = (x | (x >> 4)) & 0x0300F00F
    x = (x | (x >> 8)) & 0x030000FF
    return (x | (x >> 16)) & 0x000003FF


def encode_3d(x: int, y: int, z: int) -> int:
    """Encode 3D 10-bit coordinates into a 30-bit Morton Z-order code."""
    _check_bounds("x", x, MAX_3D_COORD)
    _check_bounds("y", y, MAX_3D_COORD)
    _check_bounds("z", z, MAX_3D_COORD)
    return _part1by2(x) | (_part1by2(y) << 1) | (_part1by2(z) << 2)


def decode_3d(code: int) -> tuple[int, int, int]:
    """Decode a 30-bit Morton Z-order code into (x, y, z) 10-bit coordinates."""
    _check_bounds("code", code, 0x3FFFFFFF)
    return (_compact1by2(code), _compact1by2(code >> 1), _compact1by2(code >> 2))
