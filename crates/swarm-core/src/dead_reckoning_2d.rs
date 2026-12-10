//! GPS-denied 2D dead-reckoning position integrator with uncertainty envelope.

/// Errors returned by [`DeadReckoning2D`] configuration and step updates.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DeadReckoningError {
    InvalidInput,
    InvalidTimeStep,
    NegativeDriftRate,
}

/// Configuration for 2D dead-reckoning uncertainty growth.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeadReckoningConfig {
    pub initial_uncertainty_m: f64,
    pub drift_rate_mps: f64,
}

/// Current 2D dead-reckoned position and uncertainty radius.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DeadReckoningState {
    pub x_m: f64,
    pub y_m: f64,
    pub uncertainty_m: f64,
    pub elapsed_s: f64,
}

/// Integrates airspeed, heading, and wind estimate over time.
#[derive(Debug, Clone)]
pub struct DeadReckoning2D {
    config: DeadReckoningConfig,
    state: DeadReckoningState,
}

impl DeadReckoning2D {
    /// Creates a new integrator at `(x_m, y_m)` with validated config.
    pub fn new(x_m: f64, y_m: f64, config: DeadReckoningConfig) -> Result<Self, DeadReckoningError> {
        if !x_m.is_finite() || !y_m.is_finite() || !config.initial_uncertainty_m.is_finite() {
            return Err(DeadReckoningError::InvalidInput);
        }
        if !config.drift_rate_mps.is_finite() || config.drift_rate_mps < 0.0 || config.initial_uncertainty_m < 0.0 {
            return Err(DeadReckoningError::NegativeDriftRate);
        }
        let state = DeadReckoningState { x_m, y_m, uncertainty_m: config.initial_uncertainty_m, elapsed_s: 0.0 };
        Ok(Self { config, state })
    }

    pub fn state(&self) -> DeadReckoningState {
        self.state
    }

    /// Advances dead-reckoned position and uncertainty over `dt_s`.
    pub fn step(
        &mut self,
        airspeed_mps: f64,
        heading_rad: f64,
        wind_x_mps: f64,
        wind_y_mps: f64,
        dt_s: f64,
    ) -> Result<DeadReckoningState, DeadReckoningError> {
        if !dt_s.is_finite() || dt_s <= 0.0 {
            return Err(DeadReckoningError::InvalidTimeStep);
        }
        if !airspeed_mps.is_finite() || !heading_rad.is_finite() || !wind_x_mps.is_finite() || !wind_y_mps.is_finite() {
            return Err(DeadReckoningError::InvalidInput);
        }
        let vx = airspeed_mps * heading_rad.cos() + wind_x_mps;
        let vy = airspeed_mps * heading_rad.sin() + wind_y_mps;
        self.state.x_m += vx * dt_s;
        self.state.y_m += vy * dt_s;
        self.state.uncertainty_m += self.config.drift_rate_mps * dt_s;
        self.state.elapsed_s += dt_s;
        Ok(self.state)
    }

    /// Resets position and uncertainty on a valid GPS fix.
    pub fn reset_fix(&mut self, x_m: f64, y_m: f64, uncertainty_m: f64) -> Result<DeadReckoningState, DeadReckoningError> {
        if !x_m.is_finite() || !y_m.is_finite() || !uncertainty_m.is_finite() || uncertainty_m < 0.0 {
            return Err(DeadReckoningError::InvalidInput);
        }
        self.state = DeadReckoningState { x_m, y_m, uncertainty_m, elapsed_s: 0.0 };
        Ok(self.state)
    }
}
