//! Base-32 Geohash encoder, decoder, and bounding-box error margin codec.

const BASE32: &[u8; 32] = b"0123456789bcdefghjkmnpqrstuvwxyz";
pub const MAX_PRECISION: usize = 12;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeohashError {
    InvalidCoordinate,
    InvalidPrecision,
    EmptyHash,
    InvalidChar(char),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeohashBbox {
    pub lat: f64,
    pub lon: f64,
    pub lat_err: f64,
    pub lon_err: f64,
}

pub(crate) fn validate_coords(lat: f64, lon: f64) -> Result<(), GeohashError> {
    if !lat.is_finite() || !lon.is_finite() || !(-90.0..=90.0).contains(&lat) || !(-180.0..=180.0).contains(&lon) {
        return Err(GeohashError::InvalidCoordinate);
    }
    Ok(())
}

pub(crate) fn validate_precision(precision: usize) -> Result<(), GeohashError> {
    if precision == 0 || precision > MAX_PRECISION {
        return Err(GeohashError::InvalidPrecision);
    }
    Ok(())
}

pub(crate) fn char_to_bits(ch: char) -> Result<u8, GeohashError> {
    let lower = ch.to_ascii_lowercase();
    BASE32
        .iter()
        .position(|&b| b as char == lower)
        .map(|idx| idx as u8)
        .ok_or(GeohashError::InvalidChar(ch))
}
