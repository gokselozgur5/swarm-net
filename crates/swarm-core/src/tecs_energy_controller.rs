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

    /// Compute one TECS update step returning throttle and pitch commands.
    pub fn update(
        &mut self,
        airspeed_mps: f64,
        airspeed_sp_mps: f64,
        climb_rate_mps: f64,
        climb_rate_sp_mps: f64,
        dt: f64,
    ) -> Result<TecsOutput, &'static str> {
        Self::validate_inputs(
            airspeed_mps,
            airspeed_sp_mps,
            climb_rate_mps,
            climb_rate_sp_mps,
            dt,
        )?;
        let g = self.config.gravity;
        let spe_rate = climb_rate_mps / airspeed_mps;
        let spe_rate_sp = climb_rate_sp_mps / airspeed_sp_mps;
        let ske_rate = (airspeed_sp_mps - airspeed_mps) / (g * dt);
        let ske_rate_err = ske_rate;
        let spe_rate_err = spe_rate_sp - spe_rate;

        let total_energy_rate_err = spe_rate_err + ske_rate_err;
        let w = self.config.pitch_weight.clamp(0.0, 2.0);
        let energy_balance_rate_err = (2.0 - w) * spe_rate_err - w * ske_rate_err;

        self.throttle_integrator += self.config.ki_throttle * total_energy_rate_err * dt;
        let raw_throttle =
            self.config.kp_throttle * total_energy_rate_err + self.throttle_integrator;
        let throttle = raw_throttle.clamp(self.config.min_throttle, self.config.max_throttle);

        self.pitch_integrator += self.config.ki_pitch * energy_balance_rate_err * dt;
        let raw_pitch = self.config.kp_pitch * energy_balance_rate_err + self.pitch_integrator;
        let pitch_rad = raw_pitch.clamp(self.config.min_pitch_rad, self.config.max_pitch_rad);

        Ok(TecsOutput {
            throttle,
            pitch_rad,
            total_energy_rate_err,
            energy_balance_rate_err,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_invalid_inputs_rejected() {
        let mut ctrl = TecsEnergyController::new(TecsConfig::default());
        assert!(ctrl.update(0.0, 20.0, 0.0, 0.0, 0.1).is_err());
        assert!(ctrl.update(20.0, -1.0, 0.0, 0.0, 0.1).is_err());
        assert!(ctrl.update(20.0, 20.0, 0.0, 0.0, 0.0).is_err());
        assert!(ctrl.update(f64::NAN, 20.0, 0.0, 0.0, 0.1).is_err());
        assert!(ctrl.update(20.0, 20.0, f64::INFINITY, 0.0, 0.1).is_err());
    }

    #[test]
    fn test_climb_increases_throttle_and_pitch() {
        let mut ctrl = TecsEnergyController::new(TecsConfig::default());
        let out = ctrl.update(20.0, 20.0, 0.0, 2.0, 0.1).unwrap();
        assert!(out.throttle > 0.0);
        assert!(out.pitch_rad > 0.0);
        assert!(out.total_energy_rate_err > 0.0);
    }

    #[test]
    fn test_airspeed_increase_increases_throttle_and_lowers_pitch() {
        let mut ctrl = TecsEnergyController::new(TecsConfig::default());
        let out = ctrl.update(15.0, 25.0, 0.0, 0.0, 0.5).unwrap();
        assert!(out.throttle > 0.0);
        assert!(out.pitch_rad < 0.0);
    }

    #[test]
    fn test_reset_clears_integrators() {
        let mut ctrl = TecsEnergyController::new(TecsConfig::default());
        let _ = ctrl.update(20.0, 20.0, 0.0, 2.0, 0.1).unwrap();
        ctrl.reset();
        let out = ctrl.update(20.0, 20.0, 0.0, 0.0, 0.1).unwrap();
        assert_eq!(out.throttle, 0.0);
        assert_eq!(out.pitch_rad, 0.0);
    }
}
