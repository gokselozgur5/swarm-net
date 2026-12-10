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

#[cfg(test)]
mod tests {
    use super::*;

    fn pace(remaining: f64, dt: f64, max_speed: f64) -> PaceInput {
        PaceInput {
            remaining_m: remaining,
            dt_s: dt,
            max_speed_mps: max_speed,
        }
    }

    #[test]
    fn the_cap_binds_when_the_step_is_short() {
        let speed = patrol_pace(&pace(10.0, 2.0, 4.0)).unwrap();
        assert!((speed - 4.0).abs() < 1e-12);
    }

    #[test]
    fn an_open_cap_uses_remaining_over_dt() {
        let speed = patrol_pace(&pace(10.0, 4.0, 5.0)).unwrap();
        assert!((speed - 2.5).abs() < 1e-12);
    }

    #[test]
    fn nothing_remaining_is_zero_speed() {
        let speed = patrol_pace(&pace(0.0, 1.0, 5.0)).unwrap();
        assert!((speed - 0.0).abs() < 1e-12);
    }

    #[test]
    fn a_zero_cap_is_rejected() {
        let err = patrol_pace(&pace(10.0, 1.0, 0.0)).unwrap_err();
        assert_eq!(err, "max_speed_mps must be finite and > 0");
    }
}
