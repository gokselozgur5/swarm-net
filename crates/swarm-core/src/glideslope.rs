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

impl Default for GlideslopeConfig {
    fn default() -> Self {
        Self {
            glideslope_angle_rad: 5.0_f64.to_radians(),
            flare_altitude_m: 6.0,
            touchdown_altitude_m: 0.25,
            flare_tau_s: 2.0,
            flare_sink_rate_mps: 0.4,
            max_descent_rate_mps: 4.5,
            max_climb_rate_mps: 3.0,
            altitude_gain: 0.8,
            lateral_gain: 0.6,
            max_lateral_vel_mps: 5.0,
            max_vertical_dev_m: 4.0,
            max_lateral_dev_m: 5.0,
            decision_height_m: 3.0,
            overshoot_margin_m: 3.0,
            go_around_climb_mps: 2.5,
        }
    }
}

/// 3D approach corridor anchored by an initial approach fix and touchdown aim point.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ApproachGeometry {
    pub initial_fix: Vec3,
    pub touchdown: Vec3,
}

impl ApproachGeometry {
    /// Validates approach endpoints and returns the horizontal unit course vector.
    pub fn course_unit_xy(&self) -> Result<Vec3, GlideslopeError> {
        let coords = [
            self.initial_fix.x, self.initial_fix.y, self.initial_fix.z,
            self.touchdown.x, self.touchdown.y, self.touchdown.z,
        ];
        if coords.iter().any(|v| !v.is_finite()) {
            return Err(GlideslopeError::NonFiniteInput);
        }
        let dx = self.touchdown.x - self.initial_fix.x;
        let dy = self.touchdown.y - self.initial_fix.y;
        let horiz = dx.hypot(dy);
        if horiz < 1e-6 {
            return Err(GlideslopeError::DegenerateApproach);
        }
        Ok(Vec3::new(dx / horiz, dy / horiz, 0.0))
    }
}
