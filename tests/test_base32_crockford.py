"""Unit tests for swarm_net.base32_crockford."""

import pytest

from swarm_net.base32_crockford import decode, encode


def test_roundtrip_and_zero() -> None:
    assert encode(0) == "0"
    assert decode("0") == 0
    val = 0xDEAD_BEEF_CAFE_BABE
    assert decode(encode(val)) == val


def test_normalization_hyphens_and_check_symbol() -> None:
    enc = encode(123_456_789, with_check_symbol=True, group_size=4)
    assert "-" in enc
    assert decode(enc.lower(), with_check_symbol=True) == 123_456_789
    assert decode("iIlLoO-0") == 0b00001_00001_00001_00001_00000_00000_00000


def test_error_cases() -> None:
    with pytest.raises(ValueError, match="empty"):
        decode("")
    with pytest.raises(ValueError, match="empty"):
        decode("A", with_check_symbol=True)
    with pytest.raises(ValueError, match="invalid Crockford Base32 character"):
        decode("12U4")
    with pytest.raises(ValueError, match="exceeds u64"):
        decode("10000000000000")
    enc = encode(42, with_check_symbol=True)
    bad = enc[:-1] + ("Z" if enc[-1] != "Z" else "Y")
    with pytest.raises(ValueError, match="invalid check symbol"):
        decode(bad, with_check_symbol=True)
