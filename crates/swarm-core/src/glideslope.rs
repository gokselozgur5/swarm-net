//! Precision approach, flare profile, and go-around glideslope controller.

use crate::vec3::Vec3;

/// Errors returned by glideslope validation and guidance computation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GlideslopeError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    NonPositiveValue,
    DegenerateApproach,
}

/// Active phase of the precision approach and landing controller.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ApproachPhase {
    Glideslope,
    Flare,
    Touchdown,
    GoAround,
}

/// Reason a missed-approach go-around maneuver was triggered.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum GoAroundReason {
    VerticalDeviation,
    LateralDeviation,
    Overshoot,
    UnstableAtDecisionHeight,
}

/// Tuning and envelope parameters for precision glideslope and flare control.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct GlideslopeConfig {
    pub glideslope_angle_rad: f64,
    pub flare_altitude_m: f64,
    pub touchdown_altitude_m: f64,
    pub flare_tau_s: f64,
    pub flare_sink_rate_mps: f64,
    pub max_descent_rate_mps: f64,
    pub max_climb_rate_mps: f64,
    pub altitude_gain: f64,
    pub lateral_gain: f64,
    pub max_lateral_vel_mps: f64,
    pub max_vertical_dev_m: f64,
    pub max_lateral_dev_m: f64,
    pub decision_height_m: f64,
    pub overshoot_margin_m: f64,
    pub go_around_climb_mps: f64,
}
