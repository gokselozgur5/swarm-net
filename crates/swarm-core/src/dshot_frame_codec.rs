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
