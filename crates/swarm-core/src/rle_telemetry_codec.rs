//! PackBits-style run-length codec for compact telemetry and occupancy grids.

/// Maximum number of bytes in a single literal or repeat run.
pub const MAX_RUN_LEN: usize = 128;

/// Errors returned during PackBits telemetry decoding.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum RleError {
    /// Input ended before the expected literal or repeat payload bytes.
    TruncatedInput,
    /// Decoded output would exceed the configured decompression-bomb limit.
    OutputLimitExceeded { max_bytes: usize },
}

/// Ensures appending `additional` bytes stays within `max_output_bytes`.
pub(crate) fn ensure_output_capacity(
    current_len: usize,
    additional: usize,
    max_output_bytes: usize,
) -> Result<(), RleError> {
    match current_len.checked_add(additional) {
        Some(next) if next <= max_output_bytes => Ok(()),
        _ => Err(RleError::OutputLimitExceeded {
            max_bytes: max_output_bytes,
        }),
    }
}
