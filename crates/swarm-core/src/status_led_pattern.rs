//! Priority-ordered UAV RGB status-LED blink and breathe pattern synthesizer.

/// UAV status flags driving LED pattern priority selection.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct LedStatusFlags {
    pub failsafe: bool,
    pub low_battery: bool,
    pub gps_lock: bool,
    pub armed: bool,
}

/// Waveform mode for a status-LED pattern.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum LedWaveform {
    Solid,
    Blink,
    Breathe,
}

/// Synthesized RGB duty-cycle frame in `[0.0, 1.0]`.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LedFrame {
    pub r: f64,
    pub g: f64,
    pub b: f64,
    pub waveform: LedWaveform,
}

/// Timing configuration for blink and breathe waveforms.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LedPatternConfig {
    pub blink_hz: f64,
    pub breathe_hz: f64,
    pub duty_cycle: f64,
}

impl Default for LedPatternConfig {
    fn default() -> Self {
        Self { blink_hz: 2.0, breathe_hz: 0.5, duty_cycle: 0.5 }
    }
}

/// Validate that `t_sec` is finite and non-negative, and `cfg` parameters are valid.
pub fn validate_inputs(t_sec: f64, cfg: &LedPatternConfig) -> Result<(), &'static str> {
    if !t_sec.is_finite() || t_sec < 0.0 {
        return Err("t_sec must be finite and non-negative");
    }
    if !cfg.blink_hz.is_finite() || cfg.blink_hz <= 0.0 {
        return Err("blink_hz must be finite and positive");
    }
    if !cfg.breathe_hz.is_finite() || cfg.breathe_hz <= 0.0 {
        return Err("breathe_hz must be finite and positive");
    }
    if !cfg.duty_cycle.is_finite() || !(0.0..=1.0).contains(&cfg.duty_cycle) {
        return Err("duty_cycle must be finite and in [0.0, 1.0]");
    }
    Ok(())
}

fn select_pattern(flags: LedStatusFlags) -> ([f64; 3], LedWaveform, f64) {
    if flags.failsafe {
        ([1.0, 0.0, 0.0], LedWaveform::Blink, 2.0)
    } else if flags.low_battery {
        ([1.0, 0.5, 0.0], LedWaveform::Blink, 1.0)
    } else if flags.armed && flags.gps_lock {
        ([0.0, 1.0, 0.0], LedWaveform::Solid, 1.0)
    } else if flags.armed {
        ([1.0, 1.0, 0.0], LedWaveform::Breathe, 1.0)
    } else if flags.gps_lock {
        ([0.0, 0.4, 1.0], LedWaveform::Breathe, 1.0)
    } else {
        ([0.0, 0.5, 0.5], LedWaveform::Breathe, 1.0)
    }
}

/// Synthesize a deterministic RGB duty-cycle frame for the given UAV flags and time.
pub fn synthesize_led_frame(
    flags: LedStatusFlags,
    t_sec: f64,
    cfg: &LedPatternConfig,
) -> Result<LedFrame, &'static str> {
    validate_inputs(t_sec, cfg)?;
    let (rgb, waveform, rate_mult) = select_pattern(flags);
    let gain = match waveform {
        LedWaveform::Solid => 1.0,
        LedWaveform::Blink => {
            let phase = (t_sec * cfg.blink_hz * rate_mult).fract();
            if phase < cfg.duty_cycle { 1.0 } else { 0.0 }
        }
        LedWaveform::Breathe => {
            0.5 * (1.0 - (2.0 * std::f64::consts::PI * cfg.breathe_hz * t_sec).cos())
        }
    };
    Ok(LedFrame { r: rgb[0] * gain, g: rgb[1] * gain, b: rgb[2] * gain, waveform })
}
