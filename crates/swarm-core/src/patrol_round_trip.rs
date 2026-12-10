//! Battery gate on the remaining patrol leg plus the return home.

use crate::patrol_battery_gate::{
    evaluate_patrol_battery, BatteryGateConfig, BatteryGateInput, BatteryGateOutput,
};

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

/// Evaluates the battery gate on `leg_m + home_m`. The pose is not moved.
pub fn evaluate_round_trip(
    cfg: &BatteryGateConfig,
    inp: &RoundTripInput,
) -> Result<BatteryGateOutput, &'static str> {
    validate_round_trip(inp)?;
    evaluate_patrol_battery(
        cfg,
        &BatteryGateInput {
            current_soc: inp.current_soc,
            distance_home_m: inp.leg_m + inp.home_m,
            headwind_factor: inp.headwind_factor,
        },
    )
}
