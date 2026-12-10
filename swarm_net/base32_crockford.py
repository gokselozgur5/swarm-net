"""Crockford Base32 u64 encoder and decoder for mission/drone IDs."""

from __future__ import annotations

ALPHABET = "0123456789ABCDEFGHJKMNPQRSTVWXYZ"
CHECK_ALPHABET = "0123456789ABCDEFGHJKMNPQRSTVWXYZ*~$=U"
_DECODE_MAP = {ch: idx for idx, ch in enumerate(ALPHABET)}
_DECODE_MAP.update({"I": 1, "L": 1, "O": 0})
_U64_MAX = (1 << 64) - 1


def encode(value: int, *, with_check_symbol: bool = False, group_size: int = 0) -> str:
    """Encode an unsigned 64-bit integer into Crockford Base32."""
    if value < 0 or value > _U64_MAX:
        raise ValueError("value must be an unsigned 64-bit integer")
    digits: list[str] = []
    n = value
    while True:
        digits.append(ALPHABET[n & 31])
        n >>= 5
        if n == 0:
            break
    digits.reverse()
    if with_check_symbol:
        digits.append(CHECK_ALPHABET[value % 37])
    text = "".join(digits)
    if group_size <= 0:
        return text
    return "-".join(text[i : i + group_size] for i in range(0, len(text), group_size))


def decode(text: str, *, with_check_symbol: bool = False) -> int:
    """Decode a Crockford Base32 string (stripping hyphens, normalizing I/L/O) into u64."""
    clean = text.replace("-", "")
    if not clean or (with_check_symbol and len(clean) < 2):
        raise ValueError("empty Crockford Base32 input")
    body, check = (clean[:-1], clean[-1]) if with_check_symbol else (clean, None)
    acc = 0
    for ch in body.upper():
        if ch not in _DECODE_MAP:
            raise ValueError(f"invalid Crockford Base32 character: {ch!r}")
        acc = (acc << 5) | _DECODE_MAP[ch]
        if acc > _U64_MAX:
            raise ValueError("decoded value exceeds u64 range")
    if check is not None:
        expected = CHECK_ALPHABET[acc % 37]
        if check.upper() != expected:
            raise ValueError(f"invalid check symbol: expected {expected!r}, got {check.upper()!r}")
    return acc
