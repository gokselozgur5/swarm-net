//! 2D lookahead carrot-chasing waypoint-segment path follower.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Point2D {
    pub x: f64,
    pub y: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarrotChasingConfig {
    pub lookahead_dist: f64,
    pub yaw_gain: f64,
    pub max_yaw_rate: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CarrotChasingOutput {
    pub carrot_point: Point2D,
    pub desired_heading_rad: f64,
    pub yaw_rate_cmd: f64,
    pub cross_track_error: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CarrotChasingError {
    NonFiniteInput,
    InvalidConfig,
    ZeroLengthSegment,
}

pub fn validate_inputs(
    pos: Point2D,
    heading_rad: f64,
    wp_start: Point2D,
    wp_end: Point2D,
    cfg: CarrotChasingConfig,
) -> Result<(), CarrotChasingError> {
    let vals = [
        pos.x,
        pos.y,
        heading_rad,
        wp_start.x,
        wp_start.y,
        wp_end.x,
        wp_end.y,
        cfg.lookahead_dist,
        cfg.yaw_gain,
        cfg.max_yaw_rate,
    ];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(CarrotChasingError::NonFiniteInput);
    }
    if cfg.lookahead_dist <= 0.0 || cfg.yaw_gain <= 0.0 || cfg.max_yaw_rate <= 0.0 {
        return Err(CarrotChasingError::InvalidConfig);
    }
    if (wp_end.x - wp_start.x).hypot(wp_end.y - wp_start.y) <= 1e-12 {
        return Err(CarrotChasingError::ZeroLengthSegment);
    }
    Ok(())
}
