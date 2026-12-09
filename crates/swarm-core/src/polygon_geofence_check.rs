//! 2D polygon geofence inclusion, signed boundary distance, and violation classifier.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GeofenceMode {
    KeepIn,
    KeepOut,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GeofenceResult {
    pub inside: bool,
    pub signed_distance_m: f64,
    pub violation: bool,
}

#[derive(Debug, Clone, PartialEq, Eq)]
pub enum GeofenceError {
    TooFewVertices,
    NonFiniteCoordinate,
}

/// Validates polygon vertices and query point coordinates.
pub fn validate_geofence_inputs(polygon: &[(f64, f64)], point: (f64, f64)) -> Result<(), GeofenceError> {
    if polygon.len() < 3 {
        return Err(GeofenceError::TooFewVertices);
    }
    if !point.0.is_finite() || !point.1.is_finite() {
        return Err(GeofenceError::NonFiniteCoordinate);
    }
    if polygon.iter().any(|&(x, y)| !x.is_finite() || !y.is_finite()) {
        return Err(GeofenceError::NonFiniteCoordinate);
    }
    Ok(())
}
