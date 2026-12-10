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
