//! Smooth potential-field repulsion near cylindrical and box geofence boundaries.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RepulsionConfig {
    pub margin_m: f64,
    pub gain: f64,
    pub max_speed: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum GeofenceShape {
    Cylinder { cx: f64, cy: f64, radius_m: f64 },
    Box2D { min_x: f64, max_x: f64, min_y: f64, max_y: f64 },
}

pub fn is_valid_config(cfg: &RepulsionConfig) -> bool {
    cfg.margin_m.is_finite()
        && cfg.margin_m > 0.0
        && cfg.gain.is_finite()
        && cfg.gain >= 0.0
        && cfg.max_speed.is_finite()
        && cfg.max_speed >= 0.0
}

pub fn is_valid_pos(x: f64, y: f64) -> bool {
    x.is_finite() && y.is_finite()
}
