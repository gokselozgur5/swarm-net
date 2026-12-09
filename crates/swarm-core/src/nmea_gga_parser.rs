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

/// Converts NMEA `DDMM.MMMM` (or `DDDMM.MMMM`) coordinate with hemisphere to signed degrees.
pub fn ddmm_to_decimal_deg(raw: &str, hemi: &str) -> Result<f64, NmeaError> {
    let val: f64 = raw.parse().map_err(|_| NmeaError::InvalidCoordinate)?;
    if !val.is_finite() || val < 0.0 {
        return Err(NmeaError::InvalidCoordinate);
    }
    let degrees = (val / 100.0).floor();
    let minutes = val - degrees * 100.0;
    if minutes >= 60.0 {
        return Err(NmeaError::InvalidCoordinate);
    }
    let dec = degrees + minutes / 60.0;
    match hemi {
        "N" | "E" => Ok(dec),
        "S" | "W" => Ok(-dec),
        _ => Err(NmeaError::InvalidCoordinate),
    }
}

/// Parses and verifies a `$GPGGA` or `$GNGGA` NMEA-0183 sentence.
pub fn parse_nmea_gga(sentence: &str) -> Result<GgaFix, NmeaError> {
    let payload = validate_framing_and_checksum(sentence)?;
    let fields: Vec<&str> = payload.split(',').collect();
    if fields.len() < 15 {
        return Err(NmeaError::InvalidFieldCount);
    }
    if fields[0] != "GPGGA" && fields[0] != "GNGGA" {
        return Err(NmeaError::UnsupportedTalker);
    }
    let latitude_deg = ddmm_to_decimal_deg(fields[2], fields[3])?;
    let longitude_deg = ddmm_to_decimal_deg(fields[4], fields[5])?;
    let fix_quality: u8 = fields[6].parse().map_err(|_| NmeaError::InvalidNumericField)?;
    let satellites: u8 = fields[7].parse().map_err(|_| NmeaError::InvalidNumericField)?;
    let hdop: f64 = fields[8].parse().map_err(|_| NmeaError::InvalidNumericField)?;
    let altitude_m: f64 = fields[9].parse().map_err(|_| NmeaError::InvalidNumericField)?;
    Ok(GgaFix {
        utc_time: fields[1].to_string(),
        latitude_deg,
        longitude_deg,
        fix_quality,
        satellites,
        hdop,
        altitude_m,
    })
}
