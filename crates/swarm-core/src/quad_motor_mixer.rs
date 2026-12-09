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

/// Mix X-quadrotor commands into four motor PWM values with airmode desaturation.
pub fn mix_quad_motors(cmd: MixerCommand, cfg: MixerConfig) -> Result<[u16; 4], MixerError> {
    validate_config(&cfg)?;
    validate_command(&cmd)?;

    let mut m = [
        cmd.thrust - cmd.roll + cmd.pitch + cmd.yaw,
        cmd.thrust - cmd.roll - cmd.pitch - cmd.yaw,
        cmd.thrust + cmd.roll - cmd.pitch + cmd.yaw,
        cmd.thrust + cmd.roll + cmd.pitch - cmd.yaw,
    ];

    let min_v = m.iter().copied().fold(f64::INFINITY, f64::min);
    let max_v = m.iter().copied().fold(f64::NEG_INFINITY, f64::max);
    let span = max_v - min_v;

    if span > 1.0 {
        for v in &mut m {
            *v = (*v - min_v) / span;
        }
    } else if max_v > 1.0 {
        let shift = max_v - 1.0;
        for v in &mut m {
            *v -= shift;
        }
    } else if min_v < 0.0 {
        for v in &mut m {
            *v -= min_v;
        }
    }

    let pwm_span = (cfg.pwm_max - cfg.pwm_min) as f64;
    let mut out = [cfg.pwm_min; 4];
    for (i, v) in m.iter().enumerate() {
        let clamped = v.clamp(0.0, 1.0);
        let pwm = (cfg.pwm_min as f64 + clamped * pwm_span).round() as u16;
        out[i] = pwm.clamp(cfg.pwm_min, cfg.pwm_max);
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn hover_and_axis_signs() {
        let cfg = MixerConfig::default();
        let hover = MixerCommand {
            thrust: 0.5,
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        };
        assert_eq!(
            mix_quad_motors(hover, cfg).unwrap(),
            [1500, 1500, 1500, 1500]
        );

        let roll_right = MixerCommand {
            thrust: 0.5,
            roll: 0.1,
            pitch: 0.0,
            yaw: 0.0,
        };
        assert_eq!(
            mix_quad_motors(roll_right, cfg).unwrap(),
            [1400, 1400, 1600, 1600]
        );
    }

    #[test]
    fn desaturation_preserves_authority() {
        let cfg = MixerConfig::default();
        let high = MixerCommand {
            thrust: 0.95,
            roll: 0.2,
            pitch: 0.0,
            yaw: 0.0,
        };
        assert_eq!(
            mix_quad_motors(high, cfg).unwrap(),
            [1600, 1600, 2000, 2000]
        );

        let low = MixerCommand {
            thrust: 0.05,
            roll: 0.2,
            pitch: 0.0,
            yaw: 0.0,
        };
        assert_eq!(mix_quad_motors(low, cfg).unwrap(), [1000, 1000, 1400, 1400]);

        let wide = MixerCommand {
            thrust: 0.5,
            roll: 1.0,
            pitch: 0.0,
            yaw: 0.0,
        };
        assert_eq!(
            mix_quad_motors(wide, cfg).unwrap(),
            [1000, 1000, 2000, 2000]
        );
    }

    #[test]
    fn guards_reject_invalid_inputs() {
        let cfg = MixerConfig::default();
        let nan_cmd = MixerCommand {
            thrust: f64::NAN,
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        };
        assert_eq!(
            mix_quad_motors(nan_cmd, cfg),
            Err(MixerError::NonFiniteInput)
        );

        let bad_cfg = MixerConfig {
            pwm_min: 1800,
            pwm_max: 1200,
        };
        let ok_cmd = MixerCommand {
            thrust: 0.5,
            roll: 0.0,
            pitch: 0.0,
            yaw: 0.0,
        };
        assert_eq!(
            mix_quad_motors(ok_cmd, bad_cfg),
            Err(MixerError::InvalidPwmBounds)
        );
    }
}
