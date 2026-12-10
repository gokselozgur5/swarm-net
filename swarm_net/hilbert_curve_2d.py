"""2D Hilbert space-filling curve encoder and decoder."""


def _rot(n: int, x: int, y: int, rx: int, ry: int) -> tuple[int, int]:
    """Rotate and flip a quadrant."""
    if ry == 0:
        if rx == 1:
            x = n - 1 - x
            y = n - 1 - y
        x, y = y, x
    return x, y


class HilbertCurve2d:
    """2D Hilbert curve mapper over an n x n grid (n = 2^k, k >= 1)."""

    def __init__(self, n: int) -> None:
        if n < 2 or (n & (n - 1)) != 0:
            raise ValueError(f"grid order {n} must be a power of two >= 2")
        self.n = n
        self.max_distance = n * n

    def xy_to_d(self, x: int, y: int) -> int:
        """Encode (x, y) coordinates into a 1D Hilbert curve distance."""
        if not (0 <= x < self.n and 0 <= y < self.n):
            raise ValueError(f"({x}, {y}) out of bounds for {self.n}x{self.n}")
        d = 0
        s = self.n // 2
        while s > 0:
            rx = int((x & s) != 0)
            ry = int((y & s) != 0)
            d += s * s * ((3 * rx) ^ ry)
            x, y = _rot(self.n, x, y, rx, ry)
            s //= 2
        return d

    def d_to_xy(self, d: int) -> tuple[int, int]:
        """Decode a 1D Hilbert curve distance into (x, y) coordinates."""
        if not (0 <= d < self.max_distance):
            raise ValueError(f"distance {d} out of bounds [0, {self.max_distance})")
        t = d
        x = y = 0
        s = 1
        while s < self.n:
            rx = 1 & (t // 2)
            ry = 1 & (t ^ rx)
            x, y = _rot(s, x, y, rx, ry)
            x += s * rx
            y += s * ry
            t //= 4
            s *= 2
        return x, y
