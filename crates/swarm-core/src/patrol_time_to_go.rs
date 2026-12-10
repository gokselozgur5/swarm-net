//! Seconds required to cover the remaining patrol distance at the current ground speed.

/// Remaining path length and the ground speed available to cover it.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TimeToGoInput {
    pub remaining_m: f64,
    pub speed_mps: f64,
}

/// Rejects non-finite values and a negative distance or speed.
pub fn validate_time_to_go(inp: &TimeToGoInput) -> Result<(), &'static str> {
    if !inp.remaining_m.is_finite() || inp.remaining_m < 0.0 {
        return Err("remaining_m must be finite and >= 0");
    }
    if !inp.speed_mps.is_finite() || inp.speed_mps < 0.0 {
        return Err("speed_mps must be finite and >= 0");
    }
    Ok(())
}

/// Returns seconds to cover `remaining_m` at `speed_mps`.
///
/// Already being at the target returns 0. A positive remainder needs a positive speed.
pub fn patrol_time_to_go(inp: &TimeToGoInput) -> Result<f64, &'static str> {
    validate_time_to_go(inp)?;
    if inp.remaining_m == 0.0 {
        return Ok(0.0);
    }
    if inp.speed_mps == 0.0 {
        return Err("speed_mps must be > 0 when remaining_m > 0");
    }
    Ok(inp.remaining_m / inp.speed_mps)
}
