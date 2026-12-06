//! Cooperative UAV-UGV rendezvous and handoff coordination primitives.

/// Operational state of a cooperative UAV-UGV pair.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoopState {
    Idle,
    Approaching,
    Aligned,
    Docked,
    Aborted,
}

/// Error returned by cooperative rendezvous validation or evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CoopError {
    InvalidTolerance,
    NonFiniteInput,
    SpeedExceeded,
}

/// Configuration for UAV-UGV cooperative rendezvous tolerances.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoopConfig {
    pub max_horizontal_err_m: f64,
    pub max_altitude_err_m: f64,
    pub max_relative_speed_mps: f64,
}

impl Default for CoopConfig {
    fn default() -> Self {
        Self {
            max_horizontal_err_m: 1.5,
            max_altitude_err_m: 0.8,
            max_relative_speed_mps: 2.0,
        }
    }
}

/// Evaluates UAV-UGV rendezvous alignment and transitions cooperative state.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CoopCoordinator {
    pub config: CoopConfig,
    pub state: CoopState,
}

impl CoopCoordinator {
    /// Creates a new coordinator after validating finite positive tolerances.
    pub fn new(config: CoopConfig) -> Result<Self, CoopError> {
        let vals = [
            config.max_horizontal_err_m,
            config.max_altitude_err_m,
            config.max_relative_speed_mps,
        ];
        if vals.iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err(CoopError::InvalidTolerance);
        }
        Ok(Self {
            config,
            state: CoopState::Idle,
        })
    }

    /// Evaluates relative offsets (m) and relative speed (m/s) to update state.
    pub fn evaluate(
        &mut self,
        dx_m: f64,
        dy_m: f64,
        dz_m: f64,
        rel_speed_mps: f64,
    ) -> Result<CoopState, CoopError> {
        if [dx_m, dy_m, dz_m, rel_speed_mps]
            .iter()
            .any(|v| !v.is_finite())
        {
            return Err(CoopError::NonFiniteInput);
        }
        if rel_speed_mps.abs() > self.config.max_relative_speed_mps {
            self.state = CoopState::Aborted;
            return Err(CoopError::SpeedExceeded);
        }
        let horiz = dx_m.hypot(dy_m);
        let aligned = horiz <= self.config.max_horizontal_err_m
            && dz_m.abs() <= self.config.max_altitude_err_m;
        self.state = if aligned {
            CoopState::Aligned
        } else {
            CoopState::Approaching
        };
        Ok(self.state)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_invalid_config_rejected() {
        let cfg = CoopConfig {
            max_horizontal_err_m: 0.0,
            ..CoopConfig::default()
        };
        assert_eq!(CoopCoordinator::new(cfg), Err(CoopError::InvalidTolerance));
    }

    #[test]
    fn test_evaluate_approaching_and_aligned() {
        let mut coord = CoopCoordinator::new(CoopConfig::default()).unwrap();
        assert_eq!(
            coord.evaluate(3.0, 4.0, 0.2, 1.0),
            Ok(CoopState::Approaching)
        );
        assert_eq!(coord.evaluate(0.5, 0.5, 0.3, 0.5), Ok(CoopState::Aligned));
    }

    #[test]
    fn test_evaluate_speed_exceeded_aborts() {
        let mut coord = CoopCoordinator::new(CoopConfig::default()).unwrap();
        assert_eq!(
            coord.evaluate(0.1, 0.1, 0.1, 3.5),
            Err(CoopError::SpeedExceeded)
        );
        assert_eq!(coord.state, CoopState::Aborted);
    }
}
