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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::patrol_battery_gate::PatrolBatteryDecision;

    fn cfg() -> BatteryGateConfig {
        BatteryGateConfig {
            min_reserve_soc: 0.20,
            emergency_soc: 0.10,
            soc_per_meter: 0.001,
        }
    }

    fn trip(leg: f64, home: f64, soc: f64) -> RoundTripInput {
        RoundTripInput {
            leg_m: leg,
            home_m: home,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn continue_when_leg_plus_home_fits_the_reserve() {
        let out = evaluate_round_trip(&cfg(), &trip(100.0, 100.0, 0.80)).unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ContinuePatrol);
        assert!((out.required_rth_soc - 0.20).abs() < 1e-12);
        assert!((out.margin_soc - 0.40).abs() < 1e-12);
    }

    #[test]
    fn return_when_the_reserve_is_eaten() {
        let out = evaluate_round_trip(&cfg(), &trip(100.0, 50.0, 0.30)).unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ReturnToCharge);
        assert!((out.margin_soc + 0.05).abs() < 1e-12);
    }

    #[test]
    fn rejects_a_negative_leg() {
        let err = evaluate_round_trip(&cfg(), &trip(-1.0, 10.0, 0.80));
        assert_eq!(err, Err("leg_m must be finite and >= 0"));
    }
}
