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

/// Encodes a slice of `i64` timestamps or quantized sensor values using 2nd-order delta-of-delta.
pub fn encode(values: &[i64]) -> Result<EncodedDeltaSeries, DeltaCodecError> {
    if values.is_empty() {
        return Ok(EncodedDeltaSeries::empty());
    }
    let base = values[0];
    if values.len() == 1 {
        return Ok(EncodedDeltaSeries {
            count: 1,
            base,
            first_delta: 0,
            dod_values: Vec::new(),
        });
    }
    let first_delta = values[1]
        .checked_sub(base)
        .ok_or(DeltaCodecError::Overflow)?;
    let mut prev_delta = first_delta;
    let mut dod_values = Vec::with_capacity(values.len().saturating_sub(2));
    for i in 2..values.len() {
        let delta = values[i]
            .checked_sub(values[i - 1])
            .ok_or(DeltaCodecError::Overflow)?;
        let dod = delta
            .checked_sub(prev_delta)
            .ok_or(DeltaCodecError::Overflow)?;
        dod_values.push(dod);
        prev_delta = delta;
    }
    Ok(EncodedDeltaSeries {
        count: values.len(),
        base,
        first_delta,
        dod_values,
    })
}

/// Decodes an [`EncodedDeltaSeries`] back into the exact original `i64` sequence.
pub fn decode(encoded: &EncodedDeltaSeries) -> Result<Vec<i64>, DeltaCodecError> {
    if encoded.count == 0 {
        return Ok(Vec::new());
    }
    if encoded.count == 1 {
        return Ok(vec![encoded.base]);
    }
    if encoded.dod_values.len() != encoded.count - 2 {
        return Err(DeltaCodecError::CorruptLength);
    }
    let mut out = Vec::with_capacity(encoded.count);
    out.push(encoded.base);
    let second = encoded
        .base
        .checked_add(encoded.first_delta)
        .ok_or(DeltaCodecError::Overflow)?;
    out.push(second);
    let mut prev_val = second;
    let mut prev_delta = encoded.first_delta;
    for &dod in &encoded.dod_values {
        let delta = prev_delta
            .checked_add(dod)
            .ok_or(DeltaCodecError::Overflow)?;
        let val = prev_val
            .checked_add(delta)
            .ok_or(DeltaCodecError::Overflow)?;
        out.push(val);
        prev_delta = delta;
        prev_val = val;
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_empty_and_single() {
        let empty = encode(&[]).unwrap();
        assert_eq!(decode(&empty).unwrap(), Vec::<i64>::new());
        let single = encode(&[42]).unwrap();
        assert_eq!(decode(&single).unwrap(), vec![42]);
    }

    #[test]
    fn roundtrip_constant_rate_timestamps() {
        let ts = vec![1000, 1020, 1040, 1060, 1080];
        let enc = encode(&ts).unwrap();
        assert_eq!(enc.base, 1000);
        assert_eq!(enc.first_delta, 20);
        assert_eq!(enc.dod_values, vec![0, 0, 0]);
        assert_eq!(decode(&enc).unwrap(), ts);
    }

    #[test]
    fn roundtrip_jittered_and_negative_deltas() {
        let vals = vec![100, 110, 115, 115, 90, 130];
        let enc = encode(&vals).unwrap();
        assert_eq!(decode(&enc).unwrap(), vals);
    }

    #[test]
    fn rejects_overflow_and_corrupt_length() {
        assert_eq!(
            encode(&[i64::MIN, i64::MAX]),
            Err(DeltaCodecError::Overflow)
        );
        let bad = EncodedDeltaSeries {
            count: 4,
            base: 10,
            first_delta: 5,
            dod_values: vec![0],
        };
        assert_eq!(decode(&bad), Err(DeltaCodecError::CorruptLength));
    }
}
