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
}
