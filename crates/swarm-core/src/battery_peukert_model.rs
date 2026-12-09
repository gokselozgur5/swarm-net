//! Peukert effective battery capacity and remaining flight runtime estimator.

/// Configuration parameters for a Peukert battery discharge model.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PeukertBatteryConfig {
    /// Nominal battery capacity in ampere-hours at the rated discharge duration.
    pub nominal_capacity_ah: f64,
    /// Rated discharge duration in hours (commonly 1.0 or 20.0).
    pub rated_hours: f64,
    /// Peukert exponent (k >= 1.0; 1.0 means ideal capacity independent of rate).
    pub peukert_exponent: f64,
}

/// Estimated effective capacity and remaining runtime at a given load current.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PeukertEstimate {
    /// Effective capacity in ampere-hours under the applied discharge current.
    pub effective_capacity_ah: f64,
    /// Remaining runtime in hours for the given state of charge.
    pub remaining_hours: f64,
    /// Remaining runtime in seconds for the given state of charge.
    pub remaining_seconds: f64,
}

/// Validation errors for Peukert battery parameters and load inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PeukertError {
    InvalidNominalCapacity,
    InvalidRatedHours,
    InvalidPeukertExponent,
    InvalidCurrentDraw,
    InvalidStateOfCharge,
}

impl PeukertBatteryConfig {
    /// Creates a validated Peukert battery configuration.
    pub fn new(
        nominal_capacity_ah: f64,
        rated_hours: f64,
        peukert_exponent: f64,
    ) -> Result<Self, PeukertError> {
        if !nominal_capacity_ah.is_finite() || nominal_capacity_ah <= 0.0 {
            return Err(PeukertError::InvalidNominalCapacity);
        }
        if !rated_hours.is_finite() || rated_hours <= 0.0 {
            return Err(PeukertError::InvalidRatedHours);
        }
        if !peukert_exponent.is_finite() || peukert_exponent < 1.0 {
            return Err(PeukertError::InvalidPeukertExponent);
        }
        Ok(Self {
            nominal_capacity_ah,
            rated_hours,
            peukert_exponent,
        })
    }
}
