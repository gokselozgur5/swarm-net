//! Rate-limited turn from the current heading toward a signed heading error.

use crate::angle_wrap_math::wrap_pi;

/// Current heading, the signed error, the rate cap, and the time step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct YawStepInput {
    pub heading_rad: f64,
    pub error_rad: f64,
    pub max_rate_rad_s: f64,
    pub dt_s: f64,
}

/// Heading after the limited turn, and the turn that was actually applied.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct YawStepOutput {
    pub heading_rad: f64,
    pub applied_rad: f64,
}

/// Rejects a non-finite angle or a rate and time step that are not strictly positive.
pub fn validate_yaw_step(inp: &YawStepInput) -> Result<(), &'static str> {
    if !inp.heading_rad.is_finite() {
        return Err("heading_rad must be finite");
    }
    if !inp.error_rad.is_finite() {
        return Err("error_rad must be finite");
    }
    if !inp.max_rate_rad_s.is_finite() || inp.max_rate_rad_s <= 0.0 {
        return Err("max_rate_rad_s must be finite and > 0");
    }
    if !inp.dt_s.is_finite() || inp.dt_s <= 0.0 {
        return Err("dt_s must be finite and > 0");
    }
    Ok(())
}

/// Turns from the current heading by at most `max_rate_rad_s * dt_s`.
pub fn step_patrol_yaw(inp: &YawStepInput) -> Result<YawStepOutput, String> {
    validate_yaw_step(inp).map_err(str::to_string)?;
    let limit = inp.max_rate_rad_s * inp.dt_s;
    let applied_rad = inp.error_rad.clamp(-limit, limit);
    let heading_rad = wrap_pi(inp.heading_rad + applied_rad).map_err(|err| err.to_string())?;
    Ok(YawStepOutput {
        heading_rad,
        applied_rad,
    })
}
