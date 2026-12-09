/// Configuration for the X-quadrotor motor mixer.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct MixerConfig {
    pub pwm_min: u16,
    pub pwm_max: u16,
}

impl Default for MixerConfig {
    fn default() -> Self {
        Self {
            pwm_min: 1000,
            pwm_max: 2000,
        }
    }
}

/// Normalized control commands for thrust, roll, pitch, and yaw.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct MixerCommand {
    pub thrust: f64,
    pub roll: f64,
    pub pitch: f64,
    pub yaw: f64,
}

/// Errors returned by motor mixer validation or allocation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MixerError {
    NonFiniteInput,
    InvalidPwmBounds,
}

/// Validate that PWM bounds are ordered and within [1000, 2000].
pub fn validate_config(cfg: &MixerConfig) -> Result<(), MixerError> {
    if cfg.pwm_min < 1000 || cfg.pwm_max > 2000 || cfg.pwm_min >= cfg.pwm_max {
        return Err(MixerError::InvalidPwmBounds);
    }
    Ok(())
}

/// Validate that all command axes are finite numbers.
pub fn validate_command(cmd: &MixerCommand) -> Result<(), MixerError> {
    if ![cmd.thrust, cmd.roll, cmd.pitch, cmd.yaw]
        .iter()
        .all(|v| v.is_finite())
    {
        return Err(MixerError::NonFiniteInput);
    }
    Ok(())
}
