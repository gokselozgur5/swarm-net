"""Unit tests for the 2D and 3D Morton Z-order spatial codec."""

import pytest

from swarm_net.morton_zorder_codec import (
    MAX_2D_COORD,
    MAX_3D_COORD,
    decode_2d,
    decode_3d,
    encode_2d,
    encode_3d,
)


def test_z_order_2d_quadrant_layout() -> None:
    assert encode_2d(0, 0) == 0
    assert encode_2d(1, 0) == 1
    assert encode_2d(0, 1) == 2
    assert encode_2d(1, 1) == 3


@pytest.mark.parametrize(
    ("x", "y"),
    [(0, 0), (MAX_2D_COORD, MAX_2D_COORD), (0xAAAA, 0x5555), (12345, 54321)],
)
def test_roundtrip_2d(x: int, y: int) -> None:
    assert decode_2d(encode_2d(x, y)) == (x, y)


def test_z_order_3d_octant_layout() -> None:
    assert encode_3d(0, 0, 0) == 0
    assert encode_3d(1, 0, 0) == 1
    assert encode_3d(0, 1, 0) == 2
    assert encode_3d(0, 0, 1) == 4


@pytest.mark.parametrize(
    ("x", "y", "z"),
    [(0, 0, 0), (MAX_3D_COORD, MAX_3D_COORD, MAX_3D_COORD), (512, 255, 768)],
)
def test_roundtrip_3d(x: int, y: int, z: int) -> None:
    assert decode_3d(encode_3d(x, y, z)) == (x, y, z)


def test_out_of_range_raises() -> None:
    with pytest.raises(ValueError):
        encode_2d(MAX_2D_COORD + 1, 0)
    with pytest.raises(ValueError):
        encode_3d(0, MAX_3D_COORD + 1, 0)
    with pytest.raises(TypeError):
        encode_2d(True, 0)
