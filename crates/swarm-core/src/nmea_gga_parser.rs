//! NMEA-0183 GGA sentence XOR checksum verifier and GPS fix parser.

/// Errors returned while validating or parsing an NMEA-0183 GGA sentence.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum NmeaError {
    MalformedFraming,
    InvalidChecksum,
    UnsupportedTalker,
    InvalidFieldCount,
    InvalidCoordinate,
    InvalidNumericField,
}

/// Parsed GPS fix extracted from a `$GPGGA` or `$GNGGA` sentence.
#[derive(Debug, Clone, PartialEq)]
pub struct GgaFix {
    pub utc_time: String,
    pub latitude_deg: f64,
    pub longitude_deg: f64,
    pub fix_quality: u8,
    pub satellites: u8,
    pub hdop: f64,
    pub altitude_m: f64,
}

/// Validates NMEA framing (`$...*HH`) and returns the payload before `*`.
pub fn validate_framing_and_checksum(sentence: &str) -> Result<&str, NmeaError> {
    let trimmed = sentence.trim();
    if !trimmed.starts_with('$') {
        return Err(NmeaError::MalformedFraming);
    }
    let body = &trimmed[1..];
    let (payload, hex_csum) = body.split_once('*').ok_or(NmeaError::MalformedFraming)?;
    if hex_csum.len() != 2 {
        return Err(NmeaError::MalformedFraming);
    }
    let expected = u8::from_str_radix(hex_csum, 16).map_err(|_| NmeaError::MalformedFraming)?;
    let actual = payload.bytes().fold(0u8, |acc, b| acc ^ b);
    if actual != expected {
        return Err(NmeaError::InvalidChecksum);
    }
    Ok(payload)
}
