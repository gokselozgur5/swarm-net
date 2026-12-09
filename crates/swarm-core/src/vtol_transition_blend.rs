//! Hybrid VTOL multirotor-to-fixed-wing airspeed transition blender.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VtolMode {
    Multirotor,
    Transitioning,
    FixedWing,
    Aborted,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VtolTransitionConfig {
    pub v_blend_start_mps: f64,
    pub v_blend_end_mps: f64,
    pub hysteresis_mps: f64,
    pub timeout_s: f64,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum VtolTransitionError {
    InvalidConfig(&'static str),
    NonFiniteInput(&'static str),
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VtolBlendOutput {
    pub mode: VtolMode,
    pub mc_weight: f64,
    pub fw_weight: f64,
}

#[derive(Debug, Clone, PartialEq)]
pub struct VtolTransitionBlender {
    config: VtolTransitionConfig,
    mode: VtolMode,
    elapsed_s: f64,
}

impl VtolTransitionBlender {
    /// Creates a new blender after validating airspeed and timeout bounds.
    pub fn new(config: VtolTransitionConfig) -> Result<Self, VtolTransitionError> {
        if !config.v_blend_start_mps.is_finite()
            || !config.v_blend_end_mps.is_finite()
            || !config.hysteresis_mps.is_finite()
            || !config.timeout_s.is_finite()
        {
            return Err(VtolTransitionError::NonFiniteInput("config"));
        }
        if config.v_blend_start_mps < 0.0 || config.v_blend_end_mps <= config.v_blend_start_mps {
            return Err(VtolTransitionError::InvalidConfig("invalid airspeed bounds"));
        }
        if config.hysteresis_mps < 0.0
            || config.hysteresis_mps >= (config.v_blend_end_mps - config.v_blend_start_mps) * 0.5
        {
            return Err(VtolTransitionError::InvalidConfig("invalid hysteresis"));
        }
        if config.timeout_s <= 0.0 {
            return Err(VtolTransitionError::InvalidConfig("timeout_s must be positive"));
        }
        Ok(Self { config, mode: VtolMode::Multirotor, elapsed_s: 0.0 })
    }

    pub fn mode(&self) -> VtolMode {
        self.mode
    }

    pub fn reset(&mut self) {
        self.mode = VtolMode::Multirotor;
        self.elapsed_s = 0.0;
    }

    /// Advances the transition state machine and computes MC/FW control weights.
    pub fn step(&mut self, airspeed_mps: f64, dt_s: f64) -> Result<VtolBlendOutput, VtolTransitionError> {
        if !airspeed_mps.is_finite() || !dt_s.is_finite() {
            return Err(VtolTransitionError::NonFiniteInput("step"));
        }
        if dt_s < 0.0 {
            return Err(VtolTransitionError::InvalidConfig("dt_s must be non-negative"));
        }
        let c = self.config;
        match self.mode {
            VtolMode::Multirotor if airspeed_mps >= c.v_blend_start_mps + c.hysteresis_mps => {
                self.mode = VtolMode::Transitioning;
                self.elapsed_s = dt_s;
            }
            VtolMode::Transitioning => {
                self.elapsed_s += dt_s;
                if airspeed_mps >= c.v_blend_end_mps {
                    self.mode = VtolMode::FixedWing;
                } else if self.elapsed_s >= c.timeout_s {
                    self.mode = VtolMode::Aborted;
                } else if airspeed_mps <= c.v_blend_start_mps - c.hysteresis_mps {
                    self.mode = VtolMode::Multirotor;
                    self.elapsed_s = 0.0;
                }
            }
            VtolMode::FixedWing if airspeed_mps <= c.v_blend_end_mps - c.hysteresis_mps => {
                self.mode = VtolMode::Transitioning;
                self.elapsed_s = 0.0;
            }
            _ => {}
        }
        let fw_weight = match self.mode {
            VtolMode::Multirotor | VtolMode::Aborted => 0.0,
            VtolMode::FixedWing => 1.0,
            VtolMode::Transitioning => {
                ((airspeed_mps - c.v_blend_start_mps) / (c.v_blend_end_mps - c.v_blend_start_mps))
                    .clamp(0.0, 1.0)
            }
        };
        Ok(VtolBlendOutput { mode: self.mode, mc_weight: 1.0 - fw_weight, fw_weight })
    }
}
