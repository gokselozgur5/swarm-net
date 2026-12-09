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

impl PeukertBatteryConfig {
    /// Returns effective capacity in ampere-hours under `current_draw_a`.
    pub fn effective_capacity_ah(&self, current_draw_a: f64) -> Result<f64, PeukertError> {
        if !current_draw_a.is_finite() || current_draw_a <= 0.0 {
            return Err(PeukertError::InvalidCurrentDraw);
        }
        let rated_current_a = self.nominal_capacity_ah / self.rated_hours;
        let ratio = rated_current_a / current_draw_a;
        Ok(self.nominal_capacity_ah * ratio.powf(self.peukert_exponent - 1.0))
    }

    /// Estimates effective capacity and remaining runtime for `soc` in `[0.0, 1.0]`.
    pub fn estimate_runtime(
        &self,
        current_draw_a: f64,
        soc: f64,
    ) -> Result<PeukertEstimate, PeukertError> {
        if !soc.is_finite() || !(0.0..=1.0).contains(&soc) {
            return Err(PeukertError::InvalidStateOfCharge);
        }
        let effective_capacity_ah = self.effective_capacity_ah(current_draw_a)?;
        let remaining_hours = (effective_capacity_ah / current_draw_a) * soc;
        Ok(PeukertEstimate {
            effective_capacity_ah,
            remaining_hours,
            remaining_seconds: remaining_hours * 3600.0,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_invalid_config_and_inputs() {
        assert_eq!(
            PeukertBatteryConfig::new(0.0, 1.0, 1.1),
            Err(PeukertError::InvalidNominalCapacity)
        );
        assert_eq!(
            PeukertBatteryConfig::new(10.0, f64::NAN, 1.1),
            Err(PeukertError::InvalidRatedHours)
        );
        assert_eq!(
            PeukertBatteryConfig::new(10.0, 1.0, 0.99),
            Err(PeukertError::InvalidPeukertExponent)
        );
        let cfg = PeukertBatteryConfig::new(10.0, 1.0, 1.2).unwrap();
        assert_eq!(
            cfg.effective_capacity_ah(-1.0),
            Err(PeukertError::InvalidCurrentDraw)
        );
        assert_eq!(
            cfg.estimate_runtime(5.0, 1.1),
            Err(PeukertError::InvalidStateOfCharge)
        );
    }

    #[test]
    fn computes_peukert_derating_and_runtime() {
        let cfg = PeukertBatteryConfig::new(10.0, 1.0, 1.2).unwrap();
        let at_rated = cfg.estimate_runtime(10.0, 1.0).unwrap();
        assert!((at_rated.effective_capacity_ah - 10.0).abs() < 1e-9);
        assert!((at_rated.remaining_hours - 1.0).abs() < 1e-9);

        let high_rate = cfg.estimate_runtime(20.0, 0.5).unwrap();
        let expected_cap = 10.0 * (0.5_f64).powf(0.2);
        assert!((high_rate.effective_capacity_ah - expected_cap).abs() < 1e-9);
        assert!((high_rate.remaining_seconds - (expected_cap / 20.0) * 0.5 * 3600.0).abs() < 1e-6);
    }
}
