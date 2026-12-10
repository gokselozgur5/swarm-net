"""Unit tests for Hamming(7,4) single-bit-error-correcting codec."""

import pytest

from swarm_net.hamming_74_ecc import (
    MAX_CODEWORD,
    MAX_NIBBLE,
    decode_codeword,
    encode_nibble,
)


def test_roundtrip_all_nibbles_no_error() -> None:
    for nibble in range(MAX_NIBBLE + 1):
        cw = encode_nibble(nibble)
        assert 0 <= cw <= MAX_CODEWORD
        res = decode_codeword(cw)
        assert res.nibble == nibble
        assert res.syndrome == 0
        assert res.corrected is False


def test_corrects_every_single_bit_flip() -> None:
    for nibble in range(MAX_NIBBLE + 1):
        cw = encode_nibble(nibble)
        for bit in range(7):
            corrupted = cw ^ (1 << bit)
            res = decode_codeword(corrupted)
            assert res.nibble == nibble
            assert res.syndrome == bit + 1
            assert res.corrected is True


@pytest.mark.parametrize("bad_nibble", [-1, 16, 255, True])
def test_rejects_out_of_range_nibble(bad_nibble: int) -> None:
    with pytest.raises(ValueError):
        encode_nibble(bad_nibble)


@pytest.mark.parametrize("bad_codeword", [-1, 128, 255, False])
def test_rejects_out_of_range_codeword(bad_codeword: int) -> None:
    with pytest.raises(ValueError):
        decode_codeword(bad_codeword)
