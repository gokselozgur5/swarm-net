//! Circular angle arithmetic for UAV navigation.

use core::fmt;

/// Errors returned by circular angle operations.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum AngleError {
    /// Input angle or interpolation parameter is NaN or infinite.
    NonFiniteInput,
    /// Input slice for circular mean is empty.
    EmptyAngles,
    /// Resultant vector magnitude is too small to define a mean angle.
    DegenerateMean,
}

impl fmt::Display for AngleError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::NonFiniteInput => write!(f, "angle input must be finite"),
            Self::EmptyAngles => write!(f, "angles slice must not be empty"),
            Self::DegenerateMean => write!(f, "resultant vector is near zero"),
        }
    }
}

impl std::error::Error for AngleError {}

#[inline]
pub(crate) fn ensure_finite(value: f64) -> Result<f64, AngleError> {
    if value.is_finite() {
        Ok(value)
    } else {
        Err(AngleError::NonFiniteInput)
    }
}

const TWO_PI: f64 = std::f64::consts::TAU;
const PI: f64 = std::f64::consts::PI;

/// Wraps an angle in radians to the half-open interval `[-PI, PI)`.
pub fn wrap_pi(rad: f64) -> Result<f64, AngleError> {
    let r = ensure_finite(rad)?;
    let mut wrapped = (r + PI).rem_euclid(TWO_PI) - PI;
    if wrapped >= PI {
        wrapped -= TWO_PI;
    }
    Ok(wrapped)
}

/// Wraps an angle in radians to the half-open interval `[0.0, 2*PI)`.
pub fn wrap_2pi(rad: f64) -> Result<f64, AngleError> {
    let r = ensure_finite(rad)?;
    let mut wrapped = r.rem_euclid(TWO_PI);
    if wrapped >= TWO_PI {
        wrapped = 0.0;
    }
    Ok(wrapped)
}

/// Returns the signed shortest angular difference `to - from` in `[-PI, PI)`.
pub fn shortest_diff(from: f64, to: f64) -> Result<f64, AngleError> {
    let f = ensure_finite(from)?;
    let t = ensure_finite(to)?;
    wrap_pi(t - f)
}

/// Interpolates along the shortest arc from `a` to `b` with `t` clamped to `[0.0, 1.0]`.
pub fn lerp_angle(a: f64, b: f64, t: f64) -> Result<f64, AngleError> {
    let a = ensure_finite(a)?;
    let b = ensure_finite(b)?;
    let t = ensure_finite(t)?.clamp(0.0, 1.0);
    let diff = shortest_diff(a, b)?;
    wrap_pi(a + diff * t)
}

/// Computes the circular mean of `angles` in radians.
pub fn circular_mean(angles: &[f64]) -> Result<f64, AngleError> {
    if angles.is_empty() {
        return Err(AngleError::EmptyAngles);
    }
    let (mut sum_sin, mut sum_cos) = (0.0_f64, 0.0_f64);
    for &angle in angles {
        let a = ensure_finite(angle)?;
        let (s, c) = a.sin_cos();
        sum_sin += s;
        sum_cos += c;
    }
    if sum_sin.hypot(sum_cos) < 1e-12 {
        return Err(AngleError::DegenerateMean);
    }
    Ok(sum_sin.atan2(sum_cos))
}
