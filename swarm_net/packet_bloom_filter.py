"""Fixed-bit-array double-hashing Bloom filter for mesh packet deduplication."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class BloomConfig:
    """Configuration for PacketBloomFilter."""

    num_bits: int
    num_hashes: int


def _fnv1a_64(data: bytes) -> int:
    h = 0xCBF29CE484222325
    for b in data:
        h = ((h ^ b) * 0x100000001B3) & 0xFFFFFFFFFFFFFFFF
    return h


def _djb2_64(data: bytes) -> int:
    h = 5381
    for b in data:
        h = (((h << 5) + h) + b) & 0xFFFFFFFFFFFFFFFF
    return h


class PacketBloomFilter:
    """Fixed-size double-hashing Bloom filter."""

    def __init__(self, config: BloomConfig) -> None:
        if config.num_bits <= 0:
            raise ValueError("num_bits must be greater than zero")
        if config.num_hashes <= 0:
            raise ValueError("num_hashes must be greater than zero")
        self.config = config
        self._words = [0] * ((config.num_bits + 63) // 64)
        self._inserted_count = 0

    def _probe_bit(self, h1: int, h2: int, i: int) -> int:
        return ((h1 + i * h2) & 0xFFFFFFFFFFFFFFFF) % self.config.num_bits

    def insert(self, item: bytes) -> None:
        h1, h2 = _fnv1a_64(item), _djb2_64(item)
        for i in range(self.config.num_hashes):
            bit = self._probe_bit(h1, h2, i)
            self._words[bit >> 6] |= 1 << (bit & 63)
        self._inserted_count += 1

    def contains(self, item: bytes) -> bool:
        h1, h2 = _fnv1a_64(item), _djb2_64(item)
        return all(
            (self._words[b >> 6] & (1 << (b & 63))) != 0
            for b in (self._probe_bit(h1, h2, i) for i in range(self.config.num_hashes))
        )

    def clear(self) -> None:
        self._words = [0] * len(self._words)
        self._inserted_count = 0

    def fill_ratio(self) -> float:
        set_bits = sum(w.bit_count() for w in self._words)
        return set_bits / self.config.num_bits

    def estimated_fp_rate(self) -> float:
        k, n, m = self.config.num_hashes, self._inserted_count, self.config.num_bits
        return (1.0 - math.exp(-k * n / m)) ** k
