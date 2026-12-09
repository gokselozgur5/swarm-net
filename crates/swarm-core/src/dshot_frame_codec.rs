/// Maximum 11-bit DShot throttle value.
pub const DSHOT_MAX_THROTTLE: u16 = 2047;

/// Minimum armed throttle command (0..=47 are reserved for special commands).
pub const DSHOT_MIN_ARMED_THROTTLE: u16 = 48;

/// Errors returned during DShot frame encoding or decoding.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DShotError {
    /// Throttle value exceeded 11-bit maximum (2047).
    ThrottleOutOfRange(u16),
    /// Normalized throttle must be finite and within [0.0, 1.0].
    NormalizedOutOfRange,
    /// Decoded 4-bit XOR checksum did not match expected value.
    InvalidCrc { expected: u8, actual: u8 },
}

/// Decoded 16-bit DShot frame payload.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DShotFrame {
    pub throttle: u16,
    pub telemetry: bool,
    pub crc: u8,
}

/// Validate that `throttle` fits within 11 bits (`0..=2047`).
pub fn validate_throttle(throttle: u16) -> Result<u16, DShotError> {
    if throttle > DSHOT_MAX_THROTTLE {
        return Err(DShotError::ThrottleOutOfRange(throttle));
    }
    Ok(throttle)
}

/// Compute 4-bit XOR checksum over the 12-bit DShot payload (throttle + telemetry).
#[inline]
pub fn compute_crc(payload_12bit: u16) -> u8 {
    let p = payload_12bit & 0x0FFF;
    ((p ^ (p >> 4) ^ (p >> 8)) & 0x0F) as u8
}

/// Encode 11-bit throttle and telemetry bit into a 16-bit DShot frame.
pub fn encode_dshot_frame(throttle: u16, telemetry: bool) -> Result<u16, DShotError> {
    let t = validate_throttle(throttle)?;
    let payload = (t << 1) | u16::from(telemetry);
    let crc = u16::from(compute_crc(payload));
    Ok((payload << 4) | crc)
}

/// Decode and verify a 16-bit DShot frame.
pub fn decode_dshot_frame(frame: u16) -> Result<DShotFrame, DShotError> {
    let payload = frame >> 4;
    let actual = (frame & 0x0F) as u8;
    let expected = compute_crc(payload);
    if actual != expected {
        return Err(DShotError::InvalidCrc { expected, actual });
    }
    Ok(DShotFrame {
        throttle: payload >> 1,
        telemetry: (payload & 1) == 1,
        crc: actual,
    })
}

/// Map normalized throttle `[0.0, 1.0]` to armed DShot range `[48, 2047]` (`0.0` -> `0`).
pub fn encode_normalized_throttle(norm: f64, telemetry: bool) -> Result<u16, DShotError> {
    if !norm.is_finite() || !(0.0..=1.0).contains(&norm) {
        return Err(DShotError::NormalizedOutOfRange);
    }
    let throttle = if norm == 0.0 {
        0
    } else {
        let span = f64::from(DSHOT_MAX_THROTTLE - DSHOT_MIN_ARMED_THROTTLE);
        DSHOT_MIN_ARMED_THROTTLE + (norm * span).round() as u16
    };
    encode_dshot_frame(throttle, telemetry)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_valid_frames() {
        for (throttle, tel) in [(0, false), (48, true), (1046, false), (2047, true)] {
            let raw = encode_dshot_frame(throttle, tel).unwrap();
            let dec = decode_dshot_frame(raw).unwrap();
            assert_eq!(dec.throttle, throttle);
            assert_eq!(dec.telemetry, tel);
            assert_eq!(dec.crc, (raw & 0x0F) as u8);
        }
    }

    #[test]
    fn rejects_out_of_range_throttle() {
        assert_eq!(
            encode_dshot_frame(2048, false),
            Err(DShotError::ThrottleOutOfRange(2048))
        );
        assert_eq!(
            encode_normalized_throttle(1.01, false),
            Err(DShotError::NormalizedOutOfRange)
        );
        assert_eq!(
            encode_normalized_throttle(f64::NAN, false),
            Err(DShotError::NormalizedOutOfRange)
        );
    }

    #[test]
    fn rejects_corrupted_crc() {
        let raw = encode_dshot_frame(1000, true).unwrap();
        let corrupted = raw ^ 0x0001;
        assert!(matches!(
            decode_dshot_frame(corrupted),
            Err(DShotError::InvalidCrc { .. })
        ));
    }

    #[test]
    fn normalized_throttle_mapping() {
        assert_eq!(
            decode_dshot_frame(encode_normalized_throttle(0.0, false).unwrap())
                .unwrap()
                .throttle,
            0
        );
        assert_eq!(
            decode_dshot_frame(encode_normalized_throttle(1.0, false).unwrap())
                .unwrap()
                .throttle,
            2047
        );
    }
}
