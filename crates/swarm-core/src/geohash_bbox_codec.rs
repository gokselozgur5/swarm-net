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
    if !lat.is_finite()
        || !lon.is_finite()
        || !(-90.0..=90.0).contains(&lat)
        || !(-180.0..=180.0).contains(&lon)
    {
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

pub fn encode(lat: f64, lon: f64, precision: usize) -> Result<String, GeohashError> {
    validate_coords(lat, lon)?;
    validate_precision(precision)?;
    let (mut lat_min, mut lat_max) = (-90.0_f64, 90.0_f64);
    let (mut lon_min, mut lon_max) = (-180.0_f64, 180.0_f64);
    let mut out = String::with_capacity(precision);
    let (mut is_lon, mut bit, mut ch_idx) = (true, 0u8, 0usize);
    while out.len() < precision {
        let mid = if is_lon {
            (lon_min + lon_max) * 0.5
        } else {
            (lat_min + lat_max) * 0.5
        };
        let val = if is_lon { lon } else { lat };
        if val >= mid {
            ch_idx = (ch_idx << 1) | 1;
            if is_lon {
                lon_min = mid;
            } else {
                lat_min = mid;
            }
        } else {
            ch_idx <<= 1;
            if is_lon {
                lon_max = mid;
            } else {
                lat_max = mid;
            }
        }
        is_lon = !is_lon;
        bit += 1;
        if bit == 5 {
            out.push(BASE32[ch_idx] as char);
            bit = 0;
            ch_idx = 0;
        }
    }
    Ok(out)
}

pub fn decode(hash: &str) -> Result<GeohashBbox, GeohashError> {
    if hash.is_empty() {
        return Err(GeohashError::EmptyHash);
    }
    let (mut lat_min, mut lat_max) = (-90.0_f64, 90.0_f64);
    let (mut lon_min, mut lon_max) = (-180.0_f64, 180.0_f64);
    let mut is_lon = true;
    for ch in hash.chars() {
        let bits = char_to_bits(ch)?;
        for shift in (0..5).rev() {
            let bit = (bits >> shift) & 1;
            if is_lon {
                let mid = (lon_min + lon_max) * 0.5;
                if bit == 1 {
                    lon_min = mid;
                } else {
                    lon_max = mid;
                }
            } else {
                let mid = (lat_min + lat_max) * 0.5;
                if bit == 1 {
                    lat_min = mid;
                } else {
                    lat_max = mid;
                }
            }
            is_lon = !is_lon;
        }
    }
    Ok(GeohashBbox {
        lat: (lat_min + lat_max) * 0.5,
        lon: (lon_min + lon_max) * 0.5,
        lat_err: (lat_max - lat_min) * 0.5,
        lon_err: (lon_max - lon_min) * 0.5,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn roundtrip_known_coordinate() {
        let hash = encode(37.7749, -122.4194, 8).unwrap();
        assert_eq!(hash, "9q8yyk8y");
        let bbox = decode(&hash).unwrap();
        assert!((bbox.lat - 37.7749).abs() <= bbox.lat_err);
        assert!((bbox.lon - (-122.4194)).abs() <= bbox.lon_err);
    }

    #[test]
    fn rejects_invalid_coordinates_and_precision() {
        assert_eq!(
            encode(f64::NAN, 0.0, 5),
            Err(GeohashError::InvalidCoordinate)
        );
        assert_eq!(
            encode(0.0, f64::INFINITY, 5),
            Err(GeohashError::InvalidCoordinate)
        );
        assert_eq!(encode(91.0, 0.0, 5), Err(GeohashError::InvalidCoordinate));
        assert_eq!(encode(0.0, -181.0, 5), Err(GeohashError::InvalidCoordinate));
        assert_eq!(encode(0.0, 0.0, 0), Err(GeohashError::InvalidPrecision));
        assert_eq!(
            encode(0.0, 0.0, MAX_PRECISION + 1),
            Err(GeohashError::InvalidPrecision)
        );
    }

    #[test]
    fn rejects_empty_and_invalid_chars() {
        assert_eq!(decode(""), Err(GeohashError::EmptyHash));
        assert_eq!(decode("9q8ya"), Err(GeohashError::InvalidChar('a')));
        assert_eq!(
            decode("9Q8YYK8Y").unwrap().lat_err,
            decode("9q8yyk8y").unwrap().lat_err
        );
    }
}
