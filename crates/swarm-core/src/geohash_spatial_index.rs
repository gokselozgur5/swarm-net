use std::collections::HashSet;

/// Uniform grid cell size in meters.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridConfig {
    pub cell_size_m: f64,
}

/// One planar point keyed by a unique id.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct GridPoint {
    pub id: u32,
    pub x_m: f64,
    pub y_m: f64,
}

/// Reject a bad cell size, non-finite coordinates, duplicate ids, or a bad radius.
pub fn validate_grid(
    config: GridConfig,
    points: &[GridPoint],
    radius_m: f64,
) -> Result<(), String> {
    if !config.cell_size_m.is_finite() || config.cell_size_m <= 0.0 {
        return Err("cell_size_m must be finite and > 0".to_string());
    }
    let mut seen = HashSet::with_capacity(points.len());
    for point in points {
        if !point.x_m.is_finite() {
            return Err("x_m must be finite".to_string());
        }
        if !point.y_m.is_finite() {
            return Err("y_m must be finite".to_string());
        }
        if !seen.insert(point.id) {
            return Err(format!("duplicate id {}", point.id));
        }
    }
    if !radius_m.is_finite() || radius_m < 0.0 {
        return Err("radius_m must be finite and >= 0".to_string());
    }
    Ok(())
}
