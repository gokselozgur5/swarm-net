"""RFC 1950 Adler-32 checksum with O(1) rolling window update and block combine."""

MOD_ADLER = 65521


class Adler32RollingHash:
    """Stateful RFC 1950 Adler-32 rolling hash over a fixed-size byte window."""

    def __init__(self, window_size: int) -> None:
        if window_size <= 0:
            raise ValueError("window_size must be at least 1")
        self.window_size = window_size
        self.s1 = 1
        self.s2 = 0

    def digest(self) -> int:
        """Return the current 32-bit Adler-32 checksum."""
        return (self.s2 << 16) | self.s1

    def reset(self) -> None:
        """Reset the rolling state to the RFC 1950 initial value."""
        self.s1 = 1
        self.s2 = 0

    def update(self, data: bytes) -> None:
        """Feed bytes into the Adler-32 state."""
        for b in data:
            self.s1 = (self.s1 + b) % MOD_ADLER
            self.s2 = (self.s2 + self.s1) % MOD_ADLER

    def slide(self, out_byte: int, in_byte: int) -> int:
        """Update the rolling checksum in O(1) as out_byte leaves and in_byte enters."""
        w = self.window_size % MOD_ADLER
        self.s1 = (self.s1 + MOD_ADLER - out_byte + in_byte) % MOD_ADLER
        sub = (w * out_byte + 1) % MOD_ADLER
        self.s2 = (self.s2 + MOD_ADLER - sub + self.s1) % MOD_ADLER
        return self.digest()


def adler32(data: bytes) -> int:
    """Compute the one-shot RFC 1950 Adler-32 checksum of data."""
    s1 = 1
    s2 = 0
    for b in data:
        s1 = (s1 + b) % MOD_ADLER
        s2 = (s2 + s1) % MOD_ADLER
    return (s2 << 16) | s1


def combine(adler1: int, adler2: int, len2: int) -> int:
    """Combine two Adler-32 checksums where adler2 covers len2 bytes following adler1."""
    rem = len2 % MOD_ADLER
    sum1 = adler1 & 0xFFFF
    sum2 = (rem * sum1) % MOD_ADLER
    sum1 = (sum1 + (adler2 & 0xFFFF) + MOD_ADLER - 1) % MOD_ADLER
    sum2 = (sum2 + ((adler1 >> 16) & 0xFFFF) + ((adler2 >> 16) & 0xFFFF) + MOD_ADLER - rem) % MOD_ADLER
    return (sum2 << 16) | sum1
