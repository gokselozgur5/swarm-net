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

pub(crate) fn validate_inputs(
    state: &EkfState2D,
    meas: &RangeBearingMeas,
) -> Result<(), RangeBearingError> {
    let vals = [
        state.x,
        state.y,
        state.cov[0][0],
        state.cov[0][1],
        state.cov[1][0],
        state.cov[1][1],
        meas.landmark_x,
        meas.landmark_y,
        meas.range,
        meas.bearing_rad,
        meas.var_range,
        meas.var_bearing,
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

/// Performs one 2D range-bearing EKF measurement update around `state`.
pub fn update_range_bearing(
    state: &EkfState2D,
    meas: &RangeBearingMeas,
) -> Result<EkfState2D, RangeBearingError> {
    validate_inputs(state, meas)?;
    let dx = meas.landmark_x - state.x;
    let dy = meas.landmark_y - state.y;
    let r2 = dx * dx + dy * dy;
    let r = r2.sqrt();
    if r <= 1e-9 {
        return Err(RangeBearingError::ZeroRange);
    }

    let h = [[-dx / r, -dy / r], [dy / r2, -dx / r2]];
    let y = [meas.range - r, wrap_angle(meas.bearing_rad - dy.atan2(dx))];

    let p = state.cov;
    let hp00 = h[0][0] * p[0][0] + h[0][1] * p[1][0];
    let hp01 = h[0][0] * p[0][1] + h[0][1] * p[1][1];
    let hp10 = h[1][0] * p[0][0] + h[1][1] * p[1][0];
    let hp11 = h[1][0] * p[0][1] + h[1][1] * p[1][1];

    let s00 = hp00 * h[0][0] + hp01 * h[0][1] + meas.var_range;
    let s01 = hp00 * h[1][0] + hp01 * h[1][1];
    let s11 = hp10 * h[1][0] + hp11 * h[1][1] + meas.var_bearing;
    let det = s00 * s11 - s01 * s01;
    if det.abs() <= 1e-15 {
        return Err(RangeBearingError::SingularInnovation);
    }
    let inv = [[s11 / det, -s01 / det], [-s01 / det, s00 / det]];

    let k00 = hp00 * inv[0][0] + hp10 * inv[1][0];
    let k01 = hp00 * inv[0][1] + hp10 * inv[1][1];
    let k10 = hp01 * inv[0][0] + hp11 * inv[1][0];
    let k11 = hp01 * inv[0][1] + hp11 * inv[1][1];

    let cov = [
        [
            p[0][0] - (k00 * hp00 + k01 * hp10),
            p[0][1] - (k00 * hp01 + k01 * hp11),
        ],
        [
            p[1][0] - (k10 * hp00 + k11 * hp10),
            p[1][1] - (k10 * hp01 + k11 * hp11),
        ],
    ];
    Ok(EkfState2D {
        x: state.x + k00 * y[0] + k01 * y[1],
        y: state.y + k10 * y[0] + k11 * y[1],
        cov,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn base_state() -> EkfState2D {
        EkfState2D {
            x: 0.0,
            y: 0.0,
            cov: [[1.0, 0.0], [0.0, 1.0]],
        }
    }

    #[test]
    fn test_update_converges_and_shrinks_cov() {
        let s = base_state();
        let m = RangeBearingMeas {
            landmark_x: 10.0,
            landmark_y: 0.0,
            range: 9.0,
            bearing_rad: 0.0,
            var_range: 0.25,
            var_bearing: 0.01,
        };
        let next = update_range_bearing(&s, &m).unwrap();
        assert!(next.x > 0.5 && next.x < 1.0);
        assert!(next.y.abs() < 1e-12);
        assert!(next.cov[0][0] < s.cov[0][0]);
    }

    #[test]
    fn test_bearing_wrap_across_pi() {
        let s = base_state();
        let m = RangeBearingMeas {
            landmark_x: -5.0,
            landmark_y: 0.0,
            range: 5.0,
            bearing_rad: -PI + 0.05,
            var_range: 0.1,
            var_bearing: 0.01,
        };
        let next = update_range_bearing(&s, &m).unwrap();
        assert!(next.y > 0.0 && next.y < 0.5);
    }

    #[test]
    fn test_guards_reject_invalid_inputs() {
        let s = base_state();
        let mut m = RangeBearingMeas {
            landmark_x: 0.0,
            landmark_y: 0.0,
            range: 1.0,
            bearing_rad: 0.0,
            var_range: 0.1,
            var_bearing: 0.1,
        };
        assert_eq!(
            update_range_bearing(&s, &m),
            Err(RangeBearingError::ZeroRange)
        );
        m.landmark_x = 1.0;
        m.var_range = 0.0;
        assert_eq!(
            update_range_bearing(&s, &m),
            Err(RangeBearingError::NonPositiveVariance)
        );
        m.var_range = f64::NAN;
        assert_eq!(
            update_range_bearing(&s, &m),
            Err(RangeBearingError::NonFiniteInput)
        );
    }
}
