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
}
