//! Second-order delta-of-delta integer time-series codec for blackbox logs.

/// Errors returned by delta-of-delta encoding and decoding.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DeltaCodecError {
    /// Arithmetic overflow occurred during delta or reconstruction math.
    Overflow,
    /// Encoded block metadata count does not match the payload length.
    CorruptLength,
}

/// Compressed representation of an integer time-series using 2nd-order deltas.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct EncodedDeltaSeries {
    pub count: usize,
    pub base: i64,
    pub first_delta: i64,
    pub dod_values: Vec<i64>,
}

impl EncodedDeltaSeries {
    /// Creates an empty encoded series.
    pub fn empty() -> Self {
        Self {
            count: 0,
            base: 0,
            first_delta: 0,
            dod_values: Vec::new(),
        }
    }
}
