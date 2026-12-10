//! RFC-style Fletcher-16 (mod 255) checksum, check-byte generator, and packet verifier.

/// Streaming state for incremental Fletcher-16 checksum computation.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct Fletcher16State {
    sum1: u16,
    sum2: u16,
}

impl Fletcher16State {
    /// Creates a new zeroed Fletcher-16 streaming state.
    pub const fn new() -> Self {
        Self { sum1: 0, sum2: 0 }
    }

    /// Returns the current 16-bit checksum `(sum2 << 8) | sum1`.
    pub const fn digest(self) -> u16 {
        (self.sum2 << 8) | self.sum1
    }

    /// Resets the internal accumulators to zero.
    pub fn reset(&mut self) {
        self.sum1 = 0;
        self.sum2 = 0;
    }
}
