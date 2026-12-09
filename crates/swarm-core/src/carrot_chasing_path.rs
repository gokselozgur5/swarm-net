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

pub fn wrap_angle_pi(angle_rad: f64) -> f64 {
    let mut wrapped = (angle_rad + std::f64::consts::PI) % (2.0 * std::f64::consts::PI);
    if wrapped < 0.0 {
        wrapped += 2.0 * std::f64::consts::PI;
    }
    wrapped - std::f64::consts::PI
}

pub fn compute_carrot_chasing(
    pos: Point2D,
    heading_rad: f64,
    wp_start: Point2D,
    wp_end: Point2D,
    cfg: CarrotChasingConfig,
) -> Result<CarrotChasingOutput, CarrotChasingError> {
    validate_inputs(pos, heading_rad, wp_start, wp_end, cfg)?;
    let dx = wp_end.x - wp_start.x;
    let dy = wp_end.y - wp_start.y;
    let seg_len = dx.hypot(dy);
    let ux = dx / seg_len;
    let uy = dy / seg_len;
    let rel_x = pos.x - wp_start.x;
    let rel_y = pos.y - wp_start.y;
    let proj = (rel_x * ux + rel_y * uy).clamp(0.0, seg_len);
    let carrot_s = (proj + cfg.lookahead_dist).min(seg_len);
    let carrot_point = Point2D {
        x: wp_start.x + carrot_s * ux,
        y: wp_start.y + carrot_s * uy,
    };
    let desired_heading_rad = (carrot_point.y - pos.y).atan2(carrot_point.x - pos.x);
    let heading_err = wrap_angle_pi(desired_heading_rad - heading_rad);
    let yaw_rate_cmd = (cfg.yaw_gain * heading_err).clamp(-cfg.max_yaw_rate, cfg.max_yaw_rate);
    let cross_track_error = rel_x * uy - rel_y * ux;
    Ok(CarrotChasingOutput {
        carrot_point,
        desired_heading_rad,
        yaw_rate_cmd,
        cross_track_error,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn cfg() -> CarrotChasingConfig {
        CarrotChasingConfig {
            lookahead_dist: 2.0,
            yaw_gain: 1.5,
            max_yaw_rate: 1.0,
        }
    }

    #[test]
    fn test_on_path_tracking_and_clamped_carrot() {
        let out = compute_carrot_chasing(
            Point2D { x: 1.0, y: 0.0 },
            0.0,
            Point2D { x: 0.0, y: 0.0 },
            Point2D { x: 2.5, y: 0.0 },
            cfg(),
        )
        .unwrap();
        assert!((out.carrot_point.x - 2.5).abs() < 1e-9);
        assert!(out.yaw_rate_cmd.abs() < 1e-9);
        assert!(out.cross_track_error.abs() < 1e-9);
    }

    #[test]
    fn test_cross_track_and_yaw_saturation() {
        let out = compute_carrot_chasing(
            Point2D { x: 0.0, y: 2.0 },
            -std::f64::consts::FRAC_PI_2,
            Point2D { x: 0.0, y: 0.0 },
            Point2D { x: 10.0, y: 0.0 },
            cfg(),
        )
        .unwrap();
        assert!(out.yaw_rate_cmd > 0.0 && out.yaw_rate_cmd <= 1.0);
        assert!((out.cross_track_error + 2.0).abs() < 1e-9);
    }

    #[test]
    fn test_error_guards() {
        let p = Point2D { x: 0.0, y: 0.0 };
        let end = Point2D { x: 5.0, y: 0.0 };
        assert_eq!(
            compute_carrot_chasing(
                Point2D {
                    x: f64::NAN,
                    y: 0.0
                },
                0.0,
                p,
                end,
                cfg()
            ),
            Err(CarrotChasingError::NonFiniteInput)
        );
        assert_eq!(
            compute_carrot_chasing(p, 0.0, p, p, cfg()),
            Err(CarrotChasingError::ZeroLengthSegment)
        );
        let bad_cfg = CarrotChasingConfig {
            lookahead_dist: 0.0,
            ..cfg()
        };
        assert_eq!(
            compute_carrot_chasing(p, 0.0, p, end, bad_cfg),
            Err(CarrotChasingError::InvalidConfig)
        );
    }
}
