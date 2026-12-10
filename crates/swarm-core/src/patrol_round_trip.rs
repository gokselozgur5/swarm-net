//! Battery gate on the remaining patrol leg plus the return home.

/// Remaining leg, return home, state of charge, and headwind for one round trip.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RoundTripInput {
    pub leg_m: f64,
    pub home_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// Rejects a non-finite or negative leg or return distance.
pub fn validate_round_trip(inp: &RoundTripInput) -> Result<(), &'static str> {
    if !inp.leg_m.is_finite() || inp.leg_m < 0.0 {
        return Err("leg_m must be finite and >= 0");
    }
    if !inp.home_m.is_finite() || inp.home_m < 0.0 {
        return Err("home_m must be finite and >= 0");
    }
    Ok(())
}
