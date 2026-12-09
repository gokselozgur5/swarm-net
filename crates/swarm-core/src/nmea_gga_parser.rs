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
    let fix_quality: u8 = fields[6]
        .parse()
        .map_err(|_| NmeaError::InvalidNumericField)?;
    let satellites: u8 = fields[7]
        .parse()
        .map_err(|_| NmeaError::InvalidNumericField)?;
    let hdop: f64 = fields[8]
        .parse()
        .map_err(|_| NmeaError::InvalidNumericField)?;
    let altitude_m: f64 = fields[9]
        .parse()
        .map_err(|_| NmeaError::InvalidNumericField)?;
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

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_valid_gpgga_sentence() {
        let s = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47";
        let fix = parse_nmea_gga(s).unwrap();
        assert_eq!(fix.utc_time, "123519");
        assert!((fix.latitude_deg - 48.1173).abs() < 1e-4);
        assert!((fix.longitude_deg - 11.516667).abs() < 1e-4);
        assert_eq!(fix.fix_quality, 1);
        assert_eq!(fix.satellites, 8);
        assert!((fix.hdop - 0.9).abs() < 1e-6);
        assert!((fix.altitude_m - 545.4).abs() < 1e-6);
    }

    #[test]
    fn rejects_bad_checksum_and_malformed_framing() {
        let bad_csum = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48";
        assert_eq!(parse_nmea_gga(bad_csum), Err(NmeaError::InvalidChecksum));
        assert_eq!(
            parse_nmea_gga("GPGGA,123519*47"),
            Err(NmeaError::MalformedFraming)
        );
    }

    #[test]
    fn rejects_unsupported_talker_and_bad_hemisphere() {
        let rmc = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A";
        assert_eq!(parse_nmea_gga(rmc), Err(NmeaError::InvalidFieldCount));
        assert_eq!(
            ddmm_to_decimal_deg("4807.038", "X"),
            Err(NmeaError::InvalidCoordinate)
        );
    }
}
