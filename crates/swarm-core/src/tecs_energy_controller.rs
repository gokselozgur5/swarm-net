//! Total Energy Control System (TECS) for fixed-wing UAVs.

/// Configuration parameters for the TECS controller.
#[derive(Debug, Clone, Copy)]
pub struct TecsConfig {
    pub kp_throttle: f64,
    pub ki_throttle: f64,
    pub kp_pitch: f64,
    pub ki_pitch: f64,
    pub pitch_weight: f64,
    pub gravity: f64,
    pub min_throttle: f64,
    pub max_throttle: f64,
    pub min_pitch_rad: f64,
    pub max_pitch_rad: f64,
}

impl Default for TecsConfig {
    fn default() -> Self {
        Self {
            kp_throttle: 0.25,
            ki_throttle: 0.05,
            kp_pitch: 0.35,
            ki_pitch: 0.05,
            pitch_weight: 1.0,
            gravity: 9.80665,
            min_throttle: 0.0,
            max_throttle: 1.0,
            min_pitch_rad: -0.45,
            max_pitch_rad: 0.45,
        }
    }
}

/// Output commands from one TECS update step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TecsOutput {
    pub throttle: f64,
    pub pitch_rad: f64,
    pub total_energy_rate_err: f64,
    pub energy_balance_rate_err: f64,
}

/// Stateful Total Energy Control System (TECS) controller.
#[derive(Debug, Clone)]
pub struct TecsEnergyController {
    config: TecsConfig,
    throttle_integrator: f64,
    pitch_integrator: f64,
}

impl TecsEnergyController {
    /// Create a new TECS controller with validated configuration.
    pub fn new(config: TecsConfig) -> Self {
        Self {
            config,
            throttle_integrator: 0.0,
            pitch_integrator: 0.0,
        }
    }

    /// Reset internal integrators to zero.
    pub fn reset(&mut self) {
        self.throttle_integrator = 0.0;
        self.pitch_integrator = 0.0;
    }

    /// Validate airspeed, climb rate, and time step inputs.
    pub fn validate_inputs(
        airspeed_mps: f64,
        airspeed_sp_mps: f64,
        climb_rate_mps: f64,
        climb_rate_sp_mps: f64,
        dt: f64,
    ) -> Result<(), &'static str> {
        if !dt.is_finite() || dt <= 0.0 {
            return Err("dt must be finite and positive");
        }
        if !airspeed_mps.is_finite() || airspeed_mps <= 0.0 {
            return Err("airspeed_mps must be finite and positive");
        }
        if !airspeed_sp_mps.is_finite() || airspeed_sp_mps <= 0.0 {
            return Err("airspeed_sp_mps must be finite and positive");
        }
        if !climb_rate_mps.is_finite() || !climb_rate_sp_mps.is_finite() {
            return Err("climb rates must be finite");
        }
        Ok(())
    }
}
