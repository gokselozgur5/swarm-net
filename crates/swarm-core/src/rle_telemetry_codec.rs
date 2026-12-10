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

/// Encodes `input` using PackBits run-length compression.
pub fn encode_packbits(input: &[u8]) -> Vec<u8> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < input.len() {
        let mut run = 1;
        while i + run < input.len() && run < MAX_RUN_LEN && input[i + run] == input[i] {
            run += 1;
        }
        if run >= 2 {
            out.push((257 - run) as u8);
            out.push(input[i]);
            i += run;
            continue;
        }
        let start = i;
        while i < input.len() && (i - start) < MAX_RUN_LEN {
            if i + 1 < input.len() && input[i] == input[i + 1] {
                break;
            }
            i += 1;
        }
        let lit_len = i - start;
        out.push((lit_len - 1) as u8);
        out.extend_from_slice(&input[start..i]);
    }
    out
}

/// Decodes PackBits `input` while enforcing `max_output_bytes`.
pub fn decode_packbits(input: &[u8], max_output_bytes: usize) -> Result<Vec<u8>, RleError> {
    let mut out = Vec::new();
    let mut i = 0;
    while i < input.len() {
        let header = input[i];
        i += 1;
        if header < 128 {
            let count = (header as usize) + 1;
            if i + count > input.len() {
                return Err(RleError::TruncatedInput);
            }
            ensure_output_capacity(out.len(), count, max_output_bytes)?;
            out.extend_from_slice(&input[i..i + count]);
            i += count;
        } else if header > 128 {
            if i >= input.len() {
                return Err(RleError::TruncatedInput);
            }
            let count = 257 - (header as usize);
            ensure_output_capacity(out.len(), count, max_output_bytes)?;
            out.resize(out.len() + count, input[i]);
            i += 1;
        }
    }
    Ok(out)
}
