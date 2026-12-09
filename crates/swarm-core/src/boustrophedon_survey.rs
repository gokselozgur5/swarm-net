//! Rotated rectangular ROI boustrophedon (lawnmower) aerial survey generator.

use std::fmt;

/// Errors returned when validating or generating a survey plan.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SurveyError {
    /// One or more numeric parameters are NaN or infinite.
    NonFiniteParameter,
    /// Width, height, or lane spacing is not strictly positive.
    NonPositiveDimension,
    /// Overshoot margin is negative.
    NegativeOvershoot,
}

impl fmt::Display for SurveyError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteParameter => write!(f, "survey parameters must be finite"),
            Self::NonPositiveDimension => {
                write!(f, "width, height, and lane_spacing must be positive")
            }
            Self::NegativeOvershoot => write!(f, "overshoot_m must be non-negative"),
        }
    }
}

impl std::error::Error for SurveyError {}

/// Configuration for a rotated rectangular boustrophedon survey.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurveyConfig {
    pub center_x: f64,
    pub center_y: f64,
    pub width_m: f64,
    pub height_m: f64,
    pub lane_spacing_m: f64,
    pub heading_rad: f64,
    pub overshoot_m: f64,
}

impl SurveyConfig {
    /// Validates all survey configuration parameters.
    pub fn validate(&self) -> Result<(), SurveyError> {
        let vals = [
            self.center_x,
            self.center_y,
            self.width_m,
            self.height_m,
            self.lane_spacing_m,
            self.heading_rad,
            self.overshoot_m,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(SurveyError::NonFiniteParameter);
        }
        if self.width_m <= 0.0 || self.height_m <= 0.0 || self.lane_spacing_m <= 0.0 {
            return Err(SurveyError::NonPositiveDimension);
        }
        if self.overshoot_m < 0.0 {
            return Err(SurveyError::NegativeOvershoot);
        }
        Ok(())
    }
}

/// A 2D survey waypoint in local-tangent coordinates.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SurveyWaypoint {
    pub x: f64,
    pub y: f64,
}

/// Generated boustrophedon survey plan.
#[derive(Debug, Clone, PartialEq)]
pub struct SurveyPlan {
    pub waypoints: Vec<SurveyWaypoint>,
    pub lane_count: usize,
    pub total_distance_m: f64,
}

fn rotate_point(cx: f64, cy: f64, lx: f64, ly: f64, cos_h: f64, sin_h: f64) -> SurveyWaypoint {
    SurveyWaypoint {
        x: cx + lx * cos_h - ly * sin_h,
        y: cy + lx * sin_h + ly * cos_h,
    }
}

/// Generates alternating-lane lawnmower waypoints for a rotated rectangular ROI.
pub fn generate_survey(config: &SurveyConfig) -> Result<SurveyPlan, SurveyError> {
    config.validate()?;
    let half_w = config.width_m * 0.5 + config.overshoot_m;
    let half_h = config.height_m * 0.5;
    let lane_count = (config.height_m / config.lane_spacing_m).floor() as usize + 1;
    let (sin_h, cos_h) = config.heading_rad.sin_cos();
    let mut waypoints = Vec::with_capacity(lane_count * 2);
    for i in 0..lane_count {
        let ly = (-half_h + (i as f64) * config.lane_spacing_m).min(half_h);
        let (x_start, x_end) = if i % 2 == 0 {
            (-half_w, half_w)
        } else {
            (half_w, -half_w)
        };
        waypoints.push(rotate_point(
            config.center_x,
            config.center_y,
            x_start,
            ly,
            cos_h,
            sin_h,
        ));
        waypoints.push(rotate_point(
            config.center_x,
            config.center_y,
            x_end,
            ly,
            cos_h,
            sin_h,
        ));
    }
    let total_distance_m = waypoints
        .windows(2)
        .map(|w| (w[1].x - w[0].x).hypot(w[1].y - w[0].y))
        .sum();
    Ok(SurveyPlan {
        waypoints,
        lane_count,
        total_distance_m,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    fn base_cfg() -> SurveyConfig {
        SurveyConfig {
            center_x: 0.0,
            center_y: 0.0,
            width_m: 100.0,
            height_m: 50.0,
            lane_spacing_m: 25.0,
            heading_rad: 0.0,
            overshoot_m: 5.0,
        }
    }

    #[test]
    fn rejects_invalid_configs() {
        let mut cfg = base_cfg();
        cfg.width_m = 0.0;
        assert_eq!(
            generate_survey(&cfg),
            Err(SurveyError::NonPositiveDimension)
        );
        cfg.width_m = 100.0;
        cfg.center_x = f64::NAN;
        assert_eq!(generate_survey(&cfg), Err(SurveyError::NonFiniteParameter));
        cfg.center_x = 0.0;
        cfg.overshoot_m = -1.0;
        assert_eq!(generate_survey(&cfg), Err(SurveyError::NegativeOvershoot));
    }

    #[test]
    fn generates_unrotated_alternating_lanes() {
        let plan = generate_survey(&base_cfg()).unwrap();
        assert_eq!(plan.lane_count, 3);
        assert_eq!(plan.waypoints.len(), 6);
        assert!((plan.waypoints[0].x - (-55.0)).abs() < 1e-9);
        assert!((plan.waypoints[1].x - 55.0).abs() < 1e-9);
        assert!((plan.waypoints[2].x - 55.0).abs() < 1e-9);
        assert!((plan.total_distance_m - 380.0).abs() < 1e-9);
    }

    #[test]
    fn rotates_waypoints_by_90_degrees() {
        let mut cfg = base_cfg();
        cfg.heading_rad = FRAC_PI_2;
        cfg.overshoot_m = 0.0;
        let plan = generate_survey(&cfg).unwrap();
        assert!((plan.waypoints[0].x - 25.0).abs() < 1e-9);
        assert!((plan.waypoints[0].y - (-50.0)).abs() < 1e-9);
    }
}
