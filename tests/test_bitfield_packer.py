"""Unit tests for MSB-first telemetry bitfield_packer."""

import pytest

from swarm_net.bitfield_packer import BitPacker, BitUnpacker


def test_round_trip_unaligned_telemetry_fields() -> None:
    packer = BitPacker()
    packer.write_bits(0b101, 3)
    packer.write_bits(0xABC, 12)
    packer.write_bits(1, 1)
    packer.write_bits((1 << 64) - 1, 64)
    assert packer.bit_len == 80

    unpacker = BitUnpacker(packer.to_bytes())
    assert unpacker.read_bits(3) == 0b101
    assert unpacker.read_bits(12) == 0xABC
    assert unpacker.read_bits(1) == 1
    assert unpacker.read_bits(64) == (1 << 64) - 1
    assert unpacker.remaining_bits == 0


def test_rejects_invalid_width_overflow_and_oob() -> None:
    packer = BitPacker()
    with pytest.raises(ValueError):
        packer.write_bits(0, 0)
    with pytest.raises(ValueError):
        packer.write_bits(0, 65)
    with pytest.raises(ValueError):
        packer.write_bits(16, 4)

    unpacker = BitUnpacker(b"\xff")
    with pytest.raises(EOFError):
        unpacker.read_bits(9)
