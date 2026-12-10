"""Hamming(7,4) single-bit-error-correcting nibble codec for noisy RF telemetry headers."""

from dataclasses import dataclass

MAX_NIBBLE = 0x0F
MAX_CODEWORD = 0x7F


@dataclass(frozen=True)
class HammingDecodeResult:
    """Result of decoding a 7-bit Hamming(7,4) codeword."""

    nibble: int
    syndrome: int
    corrected: bool


def validate_nibble(nibble: int) -> int:
    """Validate that a nibble is in 0..=15."""
    if not isinstance(nibble, int) or isinstance(nibble, bool) or not (0 <= nibble <= MAX_NIBBLE):
        raise ValueError(f"nibble out of range (0..=15): {nibble!r}")
    return nibble


def validate_codeword(codeword: int) -> int:
    """Validate that a codeword is in 0..=127."""
    if not isinstance(codeword, int) or isinstance(codeword, bool) or not (0 <= codeword <= MAX_CODEWORD):
        raise ValueError(f"codeword out of range (0..=127): {codeword!r}")
    return codeword


def encode_nibble(nibble: int) -> int:
    """Encode a 4-bit data nibble (0..=15) into a 7-bit Hamming(7,4) codeword."""
    n = validate_nibble(nibble)
    d0, d1, d2, d3 = n & 1, (n >> 1) & 1, (n >> 2) & 1, (n >> 3) & 1
    p1 = d0 ^ d1 ^ d3
    p2 = d0 ^ d2 ^ d3
    p4 = d1 ^ d2 ^ d3
    return p1 | (p2 << 1) | (d0 << 2) | (p4 << 3) | (d1 << 4) | (d2 << 5) | (d3 << 6)


def decode_codeword(codeword: int) -> HammingDecodeResult:
    """Decode a 7-bit Hamming(7,4) codeword, correcting any single-bit flip."""
    cw = validate_codeword(codeword)
    s1 = ((cw >> 0) ^ (cw >> 2) ^ (cw >> 4) ^ (cw >> 6)) & 1
    s2 = ((cw >> 1) ^ (cw >> 2) ^ (cw >> 5) ^ (cw >> 6)) & 1
    s4 = ((cw >> 3) ^ (cw >> 4) ^ (cw >> 5) ^ (cw >> 6)) & 1
    syndrome = s1 | (s2 << 1) | (s4 << 2)
    corrected = syndrome != 0
    fixed = cw ^ (1 << (syndrome - 1)) if corrected else cw
    nibble = ((fixed >> 2) & 1) | (((fixed >> 4) & 1) << 1) | (((fixed >> 5) & 1) << 2) | (((fixed >> 6) & 1) << 3)
    return HammingDecodeResult(nibble=nibble, syndrome=syndrome, corrected=corrected)
