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
pub fn validate_geofence_inputs(
    polygon: &[(f64, f64)],
    point: (f64, f64),
) -> Result<(), GeofenceError> {
    if polygon.len() < 3 {
        return Err(GeofenceError::TooFewVertices);
    }
    if !point.0.is_finite() || !point.1.is_finite() {
        return Err(GeofenceError::NonFiniteCoordinate);
    }
    if polygon
        .iter()
        .any(|&(x, y)| !x.is_finite() || !y.is_finite())
    {
        return Err(GeofenceError::NonFiniteCoordinate);
    }
    Ok(())
}

fn point_to_segment_distance(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let dx = b.0 - a.0;
    let dy = b.1 - a.1;
    let len_sq = dx * dx + dy * dy;
    if len_sq == 0.0 {
        return ((p.0 - a.0).powi(2) + (p.1 - a.1).powi(2)).sqrt();
    }
    let t = (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len_sq).clamp(0.0, 1.0);
    let proj = (a.0 + t * dx, a.1 + t * dy);
    ((p.0 - proj.0).powi(2) + (p.1 - proj.1).powi(2)).sqrt()
}

fn ray_cast_inside(point: (f64, f64), polygon: &[(f64, f64)]) -> bool {
    let mut inside = false;
    let n = polygon.len();
    for i in 0..n {
        let (x1, y1) = polygon[i];
        let (x2, y2) = polygon[(i + 1) % n];
        if (y1 > point.1) != (y2 > point.1) {
            let x_intersect = (x2 - x1) * (point.1 - y1) / (y2 - y1) + x1;
            if point.0 < x_intersect {
                inside = !inside;
            }
        }
    }
    inside
}

/// Evaluates point-in-polygon inclusion, signed boundary distance, and violation status.
pub fn polygon_geofence_check(
    polygon: &[(f64, f64)],
    point: (f64, f64),
    mode: GeofenceMode,
) -> Result<GeofenceResult, GeofenceError> {
    validate_geofence_inputs(polygon, point)?;
    let inside = ray_cast_inside(point, polygon);
    let min_dist = (0..polygon.len())
        .map(|i| point_to_segment_distance(point, polygon[i], polygon[(i + 1) % polygon.len()]))
        .fold(f64::INFINITY, f64::min);
    let signed_distance_m = if inside { min_dist } else { -min_dist };
    let violation = match mode {
        GeofenceMode::KeepIn => !inside,
        GeofenceMode::KeepOut => inside,
    };
    Ok(GeofenceResult {
        inside,
        signed_distance_m,
        violation,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn square() -> Vec<(f64, f64)> {
        vec![(0.0, 0.0), (10.0, 0.0), (10.0, 10.0), (0.0, 10.0)]
    }

    #[test]
    fn inside_keep_in_and_keep_out() {
        let res_in = polygon_geofence_check(&square(), (5.0, 5.0), GeofenceMode::KeepIn).unwrap();
        assert!(res_in.inside && !res_in.violation);
        assert!((res_in.signed_distance_m - 5.0).abs() < 1e-9);
        let res_out = polygon_geofence_check(&square(), (5.0, 5.0), GeofenceMode::KeepOut).unwrap();
        assert!(res_out.inside && res_out.violation);
    }

    #[test]
    fn outside_keep_in_and_keep_out() {
        let res_in = polygon_geofence_check(&square(), (12.0, 5.0), GeofenceMode::KeepIn).unwrap();
        assert!(!res_in.inside && res_in.violation);
        assert!((res_in.signed_distance_m + 2.0).abs() < 1e-9);
        let res_out =
            polygon_geofence_check(&square(), (12.0, 5.0), GeofenceMode::KeepOut).unwrap();
        assert!(!res_out.inside && !res_out.violation);
    }

    #[test]
    fn guards_reject_invalid_inputs() {
        assert_eq!(
            polygon_geofence_check(&[(0.0, 0.0), (1.0, 1.0)], (0.5, 0.5), GeofenceMode::KeepIn),
            Err(GeofenceError::TooFewVertices)
        );
        assert_eq!(
            polygon_geofence_check(&square(), (f64::NAN, 5.0), GeofenceMode::KeepIn),
            Err(GeofenceError::NonFiniteCoordinate)
        );
        assert_eq!(
            polygon_geofence_check(
                &[(0.0, 0.0), (f64::INFINITY, 0.0), (0.0, 1.0)],
                (0.5, 0.5),
                GeofenceMode::KeepIn
            ),
            Err(GeofenceError::NonFiniteCoordinate)
        );
    }
}
