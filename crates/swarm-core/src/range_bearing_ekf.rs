//! 2D landmark range-bearing Extended Kalman Filter (EKF) measurement update.

use std::f64::consts::PI;

/// Error returned when EKF inputs or noise parameters are invalid.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RangeBearingError {
    NonFiniteInput,
    NonPositiveVariance,
    ZeroRange,
    SingularInnovation,
}

/// 2D state `[x, y]` and its symmetric 2x2 covariance matrix `[[p00, p01], [p10, p11]]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EkfState2D {
    pub x: f64,
    pub y: f64,
    pub cov: [[f64; 2]; 2],
}

/// Range-bearing measurement relative to a known 2D landmark.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RangeBearingMeas {
    pub landmark_x: f64,
    pub landmark_y: f64,
    pub range: f64,
    pub bearing_rad: f64,
    pub var_range: f64,
    pub var_bearing: f64,
}

pub(crate) fn validate_inputs(state: &EkfState2D, meas: &RangeBearingMeas) -> Result<(), RangeBearingError> {
    let vals = [
        state.x, state.y, state.cov[0][0], state.cov[0][1], state.cov[1][0], state.cov[1][1],
        meas.landmark_x, meas.landmark_y, meas.range, meas.bearing_rad, meas.var_range, meas.var_bearing,
    ];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(RangeBearingError::NonFiniteInput);
    }
    if meas.var_range <= 0.0 || meas.var_bearing <= 0.0 {
        return Err(RangeBearingError::NonPositiveVariance);
    }
    if meas.range <= 0.0 {
        return Err(RangeBearingError::ZeroRange);
    }
    Ok(())
}

pub(crate) fn wrap_angle(angle: f64) -> f64 {
    let mut a = (angle + PI).rem_euclid(2.0 * PI) - PI;
    if a <= -PI {
        a += 2.0 * PI;
    }
    a
}
