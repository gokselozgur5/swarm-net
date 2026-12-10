//! Speed that covers the remaining distance in one step, capped.

/// Remaining distance, the time available, and the speed cap.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PaceInput {
    pub remaining_m: f64,
    pub dt_s: f64,
    pub max_speed_mps: f64,
}

/// Rejects a bad remaining distance, time step, or speed cap.
pub fn validate_pace(inp: &PaceInput) -> Result<(), &'static str> {
    if !inp.remaining_m.is_finite() || inp.remaining_m < 0.0 {
        return Err("remaining_m must be finite and >= 0");
    }
    if !inp.dt_s.is_finite() || inp.dt_s <= 0.0 {
        return Err("dt_s must be finite and > 0");
    }
    if !inp.max_speed_mps.is_finite() || inp.max_speed_mps <= 0.0 {
        return Err("max_speed_mps must be finite and > 0");
    }
    Ok(())
}

/// Returns zero when nothing remains. Otherwise the capped speed for this step.
pub fn patrol_pace(inp: &PaceInput) -> Result<f64, &'static str> {
    validate_pace(inp)?;
    if inp.remaining_m == 0.0 {
        return Ok(0.0);
    }
    Ok((inp.remaining_m / inp.dt_s).min(inp.max_speed_mps))
}
