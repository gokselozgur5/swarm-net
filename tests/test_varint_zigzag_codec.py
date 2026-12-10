import pytest

from swarm_net.varint_zigzag_codec import (
    TruncatedStreamError,
    VarintOverflowError,
    decode_signed_varint,
    decode_varint_u64,
    encode_signed_varint,
    encode_varint_u64,
)


@pytest.mark.parametrize("value", [0, 1, 127, 128, 16383, 16384, (1 << 64) - 1])
def test_u64_roundtrip_boundaries(value: int) -> None:
    encoded = encode_varint_u64(value)
    decoded, used = decode_varint_u64(encoded)
    assert decoded == value
    assert used == len(encoded)


@pytest.mark.parametrize("value", [0, -1, 1, -2, 2, -64, 64, -(1 << 63), (1 << 63) - 1])
def test_signed_zigzag_roundtrip_boundaries(value: int) -> None:
    encoded = encode_signed_varint(value)
    decoded, used = decode_signed_varint(encoded)
    assert decoded == value
    assert used == len(encoded)


def test_truncated_and_overflow_guards() -> None:
    with pytest.raises(TruncatedStreamError):
        decode_varint_u64(b"")
    with pytest.raises(TruncatedStreamError):
        decode_varint_u64(b"\x80")
    with pytest.raises(VarintOverflowError):
        decode_varint_u64(b"\x80" * 9 + b"\x02")
    with pytest.raises(VarintOverflowError):
        decode_varint_u64(b"\x80" * 11)
    with pytest.raises(VarintOverflowError):
        encode_varint_u64(-1)
    with pytest.raises(VarintOverflowError):
        encode_signed_varint(1 << 63)
