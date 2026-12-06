//! Slung payload anti-sway damping, cable tension, and swing envelope primitives.

/// Errors returned by slung payload configuration and control checks.
#[derive(Debug, Clone, Copy, PartialEq)]
pub enum PayloadSlingError {
    InvalidConfig(&'static str),
    NonFiniteInput,
    NegativeValue,
    NonPositiveTimestep,
}

/// Safety classification for slung payload swing and cable tension.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SlingEnvelopeStatus {
    Safe,
    SwingWarning,
    SwingExceeded,
    TensionLow,
    TensionExceeded,
}

/// Physical and controller configuration for a slung payload system.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PayloadSlingConfig {
    pub cable_length_m: f64,
    pub payload_mass_kg: f64,
    pub damping_angle_gain: f64,
    pub damping_rate_gain: f64,
    pub max_accel_cmd_mps2: f64,
    pub max_swing_angle_rad: f64,
    pub warning_swing_ratio: f64,
    pub min_tension_n: f64,
    pub max_tension_n: f64,
    pub gravity_mps2: f64,
}

impl Default for PayloadSlingConfig {
    fn default() -> Self {
        Self {
            cable_length_m: 4.0,
            payload_mass_kg: 2.5,
            damping_angle_gain: 1.8,
            damping_rate_gain: 0.9,
            max_accel_cmd_mps2: 6.0,
            max_swing_angle_rad: 0.45,
            warning_swing_ratio: 0.75,
            min_tension_n: 2.0,
            max_tension_n: 120.0,
            gravity_mps2: 9.80665,
        }
    }
}

impl PayloadSlingConfig {
    /// Validates physical bounds and controller gain settings.
    pub fn validate(&self) -> Result<(), PayloadSlingError> {
        let pos = [
            self.cable_length_m,
            self.payload_mass_kg,
            self.max_accel_cmd_mps2,
            self.max_swing_angle_rad,
            self.max_tension_n,
            self.gravity_mps2,
        ];
        if pos.iter().any(|v| !v.is_finite() || *v <= 0.0) {
            return Err(PayloadSlingError::InvalidConfig(
                "non-positive or non-finite bound",
            ));
        }
        if ![
            self.damping_angle_gain,
            self.damping_rate_gain,
            self.min_tension_n,
        ]
        .iter()
        .all(|v| v.is_finite() && *v >= 0.0)
        {
            return Err(PayloadSlingError::InvalidConfig(
                "negative or non-finite gain/tension",
            ));
        }
        if !self.warning_swing_ratio.is_finite() || !(0.0..=1.0).contains(&self.warning_swing_ratio)
        {
            return Err(PayloadSlingError::InvalidConfig(
                "warning_swing_ratio must be in [0, 1]",
            ));
        }
        if self.min_tension_n >= self.max_tension_n {
            return Err(PayloadSlingError::InvalidConfig(
                "min_tension_n must be < max_tension_n",
            ));
        }
        Ok(())
    }
}

/// Two-axis pendulum swing angles (rad) and angular rates (rad/s).
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct SlingState {
    pub angle_x_rad: f64,
    pub angle_y_rad: f64,
    pub rate_x_rps: f64,
    pub rate_y_rps: f64,
}

impl SlingState {
    /// Validates that all state components are finite.
    pub fn validate(&self) -> Result<(), PayloadSlingError> {
        let vals = [
            self.angle_x_rad,
            self.angle_y_rad,
            self.rate_x_rps,
            self.rate_y_rps,
        ];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(PayloadSlingError::NonFiniteInput);
        }
        Ok(())
    }

    /// Returns total swing deflection magnitude in radians.
    pub fn total_angle_rad(&self) -> f64 {
        self.angle_x_rad.hypot(self.angle_y_rad)
    }

    /// Returns total angular rate magnitude in rad/s.
    pub fn total_rate_rps(&self) -> f64 {
        self.rate_x_rps.hypot(self.rate_y_rps)
    }
}

/// Carrier horizontal acceleration command (m/s^2) to damp payload swing.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlingDampingCommand {
    pub accel_x_mps2: f64,
    pub accel_y_mps2: f64,
    pub saturated: bool,
}

/// Result of evaluating slung cable tension and swing envelope safety.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SlingEnvelopeEvaluation {
    pub total_angle_rad: f64,
    pub tension_n: f64,
    pub status: SlingEnvelopeStatus,
    pub is_safe: bool,
}

/// Estimates cable tension (N) from gravity, vertical acceleration, and centrifugal swing load.
pub fn estimate_sling_tension_n(
    config: &PayloadSlingConfig,
    state: &SlingState,
    vertical_accel_mps2: f64,
) -> Result<f64, PayloadSlingError> {
    config.validate()?;
    state.validate()?;
    if !vertical_accel_mps2.is_finite() {
        return Err(PayloadSlingError::NonFiniteInput);
    }
    let theta = state.total_angle_rad();
    let omega = state.total_rate_rps();
    let eff_g = config.gravity_mps2 + vertical_accel_mps2;
    let tension =
        config.payload_mass_kg * (eff_g * theta.cos() + config.cable_length_m * omega * omega);
    Ok(tension.max(0.0))
}

/// Computes bounded carrier horizontal acceleration to damp pendulum angle and angular rate.
pub fn compute_anti_sway_accel(
    config: &PayloadSlingConfig,
    state: &SlingState,
) -> Result<SlingDampingCommand, PayloadSlingError> {
    config.validate()?;
    state.validate()?;
    let raw_ax =
        config.damping_angle_gain * state.angle_x_rad + config.damping_rate_gain * state.rate_x_rps;
    let raw_ay =
        config.damping_angle_gain * state.angle_y_rad + config.damping_rate_gain * state.rate_y_rps;
    let mag = raw_ax.hypot(raw_ay);
    if mag > config.max_accel_cmd_mps2 {
        let scale = config.max_accel_cmd_mps2 / mag;
        return Ok(SlingDampingCommand {
            accel_x_mps2: raw_ax * scale,
            accel_y_mps2: raw_ay * scale,
            saturated: true,
        });
    }
    Ok(SlingDampingCommand {
        accel_x_mps2: raw_ax,
        accel_y_mps2: raw_ay,
        saturated: false,
    })
}

/// Evaluates swing angle and cable tension against configured safety limits.
pub fn evaluate_sling_envelope(
    config: &PayloadSlingConfig,
    state: &SlingState,
    vertical_accel_mps2: f64,
) -> Result<SlingEnvelopeEvaluation, PayloadSlingError> {
    let tension_n = estimate_sling_tension_n(config, state, vertical_accel_mps2)?;
    let total_angle_rad = state.total_angle_rad();
    let warn_limit = config.max_swing_angle_rad * config.warning_swing_ratio;
    let status = if tension_n > config.max_tension_n {
        SlingEnvelopeStatus::TensionExceeded
    } else if tension_n < config.min_tension_n {
        SlingEnvelopeStatus::TensionLow
    } else if total_angle_rad > config.max_swing_angle_rad {
        SlingEnvelopeStatus::SwingExceeded
    } else if total_angle_rad >= warn_limit {
        SlingEnvelopeStatus::SwingWarning
    } else {
        SlingEnvelopeStatus::Safe
    };
    let is_safe = matches!(
        status,
        SlingEnvelopeStatus::Safe | SlingEnvelopeStatus::SwingWarning
    );
    Ok(SlingEnvelopeEvaluation {
        total_angle_rad,
        tension_n,
        status,
        is_safe,
    })
}

/// Stateful anti-sway damping and envelope monitoring controller.
#[derive(Debug, Clone)]
pub struct PayloadSlingController {
    config: PayloadSlingConfig,
    last_eval: Option<SlingEnvelopeEvaluation>,
}

impl PayloadSlingController {
    pub fn new(config: PayloadSlingConfig) -> Result<Self, PayloadSlingError> {
        config.validate()?;
        Ok(Self {
            config,
            last_eval: None,
        })
    }

    pub fn config(&self) -> &PayloadSlingConfig {
        &self.config
    }

    pub fn last_evaluation(&self) -> Option<SlingEnvelopeEvaluation> {
        self.last_eval
    }

    /// Computes damping acceleration and updates the latest envelope evaluation.
    pub fn step(
        &mut self,
        state: &SlingState,
        vertical_accel_mps2: f64,
    ) -> Result<(SlingDampingCommand, SlingEnvelopeEvaluation), PayloadSlingError> {
        let cmd = compute_anti_sway_accel(&self.config, state)?;
        let eval = evaluate_sling_envelope(&self.config, state, vertical_accel_mps2)?;
        self.last_eval = Some(eval);
        Ok((cmd, eval))
    }
}

/// Propagates 2-axis slung pendulum kinematics over `dt_s` under carrier acceleration.
pub fn step_pendulum(
    config: &PayloadSlingConfig,
    state: &SlingState,
    cmd: &SlingDampingCommand,
    vertical_accel_mps2: f64,
    dt_s: f64,
) -> Result<SlingState, PayloadSlingError> {
    config.validate()?;
    state.validate()?;
    if ![cmd.accel_x_mps2, cmd.accel_y_mps2, vertical_accel_mps2]
        .iter()
        .all(|v| v.is_finite())
    {
        return Err(PayloadSlingError::NonFiniteInput);
    }
    if !dt_s.is_finite() || dt_s <= 0.0 {
        return Err(PayloadSlingError::NonPositiveTimestep);
    }
    let eff_g = (config.gravity_mps2 + vertical_accel_mps2).max(0.0);
    let ax_ang = -(eff_g * state.angle_x_rad.sin() + cmd.accel_x_mps2 * state.angle_x_rad.cos())
        / config.cable_length_m;
    let ay_ang = -(eff_g * state.angle_y_rad.sin() + cmd.accel_y_mps2 * state.angle_y_rad.cos())
        / config.cable_length_m;
    let rate_x_rps = state.rate_x_rps + ax_ang * dt_s;
    let rate_y_rps = state.rate_y_rps + ay_ang * dt_s;
    Ok(SlingState {
        angle_x_rad: state.angle_x_rad + rate_x_rps * dt_s,
        angle_y_rad: state.angle_y_rad + rate_y_rps * dt_s,
        rate_x_rps,
        rate_y_rps,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn config_validation_rejects_invalid_bounds() {
        let mut cfg = PayloadSlingConfig::default();
        assert!(cfg.validate().is_ok());
        cfg.cable_length_m = 0.0;
        assert!(matches!(
            cfg.validate(),
            Err(PayloadSlingError::InvalidConfig(_))
        ));
        cfg = PayloadSlingConfig {
            min_tension_n: 150.0,
            ..PayloadSlingConfig::default()
        };
        assert!(matches!(
            cfg.validate(),
            Err(PayloadSlingError::InvalidConfig(_))
        ));
        cfg = PayloadSlingConfig {
            warning_swing_ratio: 1.2,
            ..PayloadSlingConfig::default()
        };
        assert!(matches!(
            cfg.validate(),
            Err(PayloadSlingError::InvalidConfig(_))
        ));
    }

    #[test]
    fn damping_command_tracks_angle_rate_and_saturates() {
        let cfg = PayloadSlingConfig::default();
        let small = SlingState {
            angle_x_rad: 0.2,
            angle_y_rad: 0.0,
            rate_x_rps: 0.1,
            rate_y_rps: 0.0,
        };
        let cmd = compute_anti_sway_accel(&cfg, &small).unwrap();
        assert!(!cmd.saturated);
        assert!((cmd.accel_x_mps2 - 0.45).abs() < 1e-9);

        let large = SlingState {
            angle_x_rad: 3.0,
            angle_y_rad: 4.0,
            rate_x_rps: 0.0,
            rate_y_rps: 0.0,
        };
        let sat = compute_anti_sway_accel(&cfg, &large).unwrap();
        assert!(sat.saturated);
        assert!((sat.accel_x_mps2.hypot(sat.accel_y_mps2) - cfg.max_accel_cmd_mps2).abs() < 1e-9);
    }

    #[test]
    fn non_finite_inputs_are_rejected() {
        let cfg = PayloadSlingConfig::default();
        let bad = SlingState {
            angle_x_rad: f64::NAN,
            ..SlingState::default()
        };
        assert_eq!(
            compute_anti_sway_accel(&cfg, &bad),
            Err(PayloadSlingError::NonFiniteInput)
        );
        let ok_cmd = SlingDampingCommand {
            accel_x_mps2: 0.0,
            accel_y_mps2: 0.0,
            saturated: false,
        };
        assert_eq!(
            step_pendulum(&cfg, &SlingState::default(), &ok_cmd, 0.0, 0.0),
            Err(PayloadSlingError::NonPositiveTimestep)
        );
    }

    #[test]
    fn envelope_classifies_safe_warning_and_limits() {
        let cfg = PayloadSlingConfig::default();
        let safe = evaluate_sling_envelope(&cfg, &SlingState::default(), 0.0).unwrap();
        assert_eq!(safe.status, SlingEnvelopeStatus::Safe);
        assert!(safe.is_safe);

        let warn_st = SlingState {
            angle_x_rad: 0.36,
            ..SlingState::default()
        };
        let warn = evaluate_sling_envelope(&cfg, &warn_st, 0.0).unwrap();
        assert_eq!(warn.status, SlingEnvelopeStatus::SwingWarning);
        assert!(warn.is_safe);

        let over_st = SlingState {
            angle_x_rad: 0.5,
            ..SlingState::default()
        };
        assert_eq!(
            evaluate_sling_envelope(&cfg, &over_st, 0.0).unwrap().status,
            SlingEnvelopeStatus::SwingExceeded
        );

        let low = evaluate_sling_envelope(&cfg, &SlingState::default(), -9.80665).unwrap();
        assert_eq!(low.status, SlingEnvelopeStatus::TensionLow);
        let high = evaluate_sling_envelope(&cfg, &SlingState::default(), 45.0).unwrap();
        assert_eq!(high.status, SlingEnvelopeStatus::TensionExceeded);
    }

    #[test]
    fn controller_closed_loop_damps_initial_swing() {
        let cfg = PayloadSlingConfig::default();
        let mut ctrl = PayloadSlingController::new(cfg).unwrap();
        let mut state = SlingState {
            angle_x_rad: 0.28,
            angle_y_rad: -0.15,
            rate_x_rps: 0.0,
            rate_y_rps: 0.0,
        };
        let initial_angle = state.total_angle_rad();
        for _ in 0..800 {
            let (cmd, _) = ctrl.step(&state, 0.0).unwrap();
            state = step_pendulum(&cfg, &state, &cmd, 0.0, 0.02).unwrap();
        }
        assert!(state.total_angle_rad() < initial_angle * 0.25);
        assert!(ctrl.last_evaluation().unwrap().is_safe);
    }
}
