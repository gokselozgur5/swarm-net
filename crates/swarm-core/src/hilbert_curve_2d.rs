//! 2D Hilbert space-filling curve encoder and decoder.

use std::fmt;

/// Errors returned by [`HilbertCurve2d`] operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HilbertError {
    /// Grid side length must be a power of two and at least 2.
    InvalidOrder(u32),
    /// Coordinates `(x, y)` must be strictly less than `n`.
    OutOfBounds { x: u32, y: u32, n: u32 },
    /// Distance `d` must be strictly less than `n * n`.
    DistanceOutOfBounds { d: u64, max_d: u64 },
}

impl fmt::Display for HilbertError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidOrder(n) => write!(f, "grid order {n} must be a power of two >= 2"),
            Self::OutOfBounds { x, y, n } => write!(f, "({x}, {y}) out of bounds for {n}x{n}"),
            Self::DistanceOutOfBounds { d, max_d } => write!(f, "distance {d} >= {max_d}"),
        }
    }
}

impl std::error::Error for HilbertError {}

/// 2D Hilbert curve mapper over an `n x n` grid (`n = 2^k`, `k >= 1`).
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct HilbertCurve2d {
    n: u32,
}

impl HilbertCurve2d {
    /// Creates a new Hilbert curve mapper for an `n x n` grid.
    pub fn new(n: u32) -> Result<Self, HilbertError> {
        if n < 2 || !n.is_power_of_two() {
            return Err(HilbertError::InvalidOrder(n));
        }
        Ok(Self { n })
    }

    /// Returns the grid side length `n`.
    pub fn order(&self) -> u32 {
        self.n
    }

    /// Returns the total number of cells (`n * n`).
    pub fn max_distance(&self) -> u64 {
        (self.n as u64) * (self.n as u64)
    }

    fn validate_xy(&self, x: u32, y: u32) -> Result<(), HilbertError> {
        if x >= self.n || y >= self.n {
            return Err(HilbertError::OutOfBounds { x, y, n: self.n });
        }
        Ok(())
    }

    fn validate_d(&self, d: u64) -> Result<(), HilbertError> {
        let max_d = self.max_distance();
        if d >= max_d {
            return Err(HilbertError::DistanceOutOfBounds { d, max_d });
        }
        Ok(())
    }

    /// Encodes `(x, y)` coordinates into a 1D Hilbert curve distance.
    pub fn xy_to_d(&self, mut x: u32, mut y: u32) -> Result<u64, HilbertError> {
        self.validate_xy(x, y)?;
        let mut d: u64 = 0;
        let mut s = self.n / 2;
        while s > 0 {
            let rx = u32::from((x & s) != 0);
            let ry = u32::from((y & s) != 0);
            d += (s as u64) * (s as u64) * (((3 * rx) ^ ry) as u64);
            rot(self.n, &mut x, &mut y, rx, ry);
            s /= 2;
        }
        Ok(d)
    }

    /// Decodes a 1D Hilbert curve distance into `(x, y)` coordinates.
    pub fn d_to_xy(&self, d: u64) -> Result<(u32, u32), HilbertError> {
        self.validate_d(d)?;
        let mut t = d;
        let mut x: u32 = 0;
        let mut y: u32 = 0;
        let mut s: u32 = 1;
        while s < self.n {
            let rx = 1 & ((t / 2) as u32);
            let ry = 1 & ((t ^ (rx as u64)) as u32);
            rot(s, &mut x, &mut y, rx, ry);
            x += s * rx;
            y += s * ry;
            t /= 4;
            s *= 2;
        }
        Ok((x, y))
    }
}

fn rot(n: u32, x: &mut u32, y: &mut u32, rx: u32, ry: u32) {
    if ry == 0 {
        if rx == 1 {
            *x = n - 1 - *x;
            *y = n - 1 - *y;
        }
        std::mem::swap(x, y);
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_orders_and_bounds() {
        for bad in [0, 1, 3, 6] {
            assert_eq!(
                HilbertCurve2d::new(bad),
                Err(HilbertError::InvalidOrder(bad))
            );
        }
        let h = HilbertCurve2d::new(4).unwrap();
        assert_eq!(
            h.xy_to_d(4, 0),
            Err(HilbertError::OutOfBounds { x: 4, y: 0, n: 4 })
        );
        assert_eq!(
            h.d_to_xy(16),
            Err(HilbertError::DistanceOutOfBounds { d: 16, max_d: 16 })
        );
    }

    #[test]
    fn roundtrip_and_unit_step_continuity() {
        for n in [2_u32, 4, 8] {
            let h = HilbertCurve2d::new(n).unwrap();
            let mut prev = h.d_to_xy(0).unwrap();
            assert_eq!(h.xy_to_d(prev.0, prev.1).unwrap(), 0);
            for d in 1..h.max_distance() {
                let cur = h.d_to_xy(d).unwrap();
                assert_eq!(h.xy_to_d(cur.0, cur.1).unwrap(), d);
                let manhattan = cur.0.abs_diff(prev.0) + cur.1.abs_diff(prev.1);
                assert_eq!(manhattan, 1);
                prev = cur;
            }
        }
    }
}
