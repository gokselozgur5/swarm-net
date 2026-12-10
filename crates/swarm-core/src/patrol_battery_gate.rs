//! Energy-aware patrol versus return-to-home (RTH) decision atom.

/// Configuration thresholds and burn rate for patrol battery gating.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryGateConfig {
    pub min_reserve_soc: f64,
    pub emergency_soc: f64,
    pub soc_per_meter: f64,
}

/// Instantaneous telemetry input for battery gate evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryGateInput {
    pub current_soc: f64,
    pub distance_home_m: f64,
    pub headwind_factor: f64,
}

/// Resulting patrol decision from battery gate evaluation.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum PatrolBatteryDecision {
    ContinuePatrol,
    ReturnToCharge,
    EmergencyLand,
}

/// Computed RTH energy requirement, reserve margin, and decision.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BatteryGateOutput {
    pub decision: PatrolBatteryDecision,
    pub required_rth_soc: f64,
    pub margin_soc: f64,
}

fn validate_config(cfg: &BatteryGateConfig) -> Result<(), &'static str> {
    if !cfg.min_reserve_soc.is_finite() || !(0.0..1.0).contains(&cfg.min_reserve_soc) {
        return Err("min_reserve_soc must be finite and in [0.0, 1.0)");
    }
    if cfg.min_reserve_soc <= 0.0 {
        return Err("min_reserve_soc must be > 0.0");
    }
    if !cfg.emergency_soc.is_finite()
        || cfg.emergency_soc <= 0.0
        || cfg.emergency_soc >= cfg.min_reserve_soc
    {
        return Err("emergency_soc must be finite and in (0.0, min_reserve_soc)");
    }
    if !cfg.soc_per_meter.is_finite() || cfg.soc_per_meter <= 0.0 {
        return Err("soc_per_meter must be finite and > 0.0");
    }
    Ok(())
}

fn validate_input(inp: &BatteryGateInput) -> Result<(), &'static str> {
    if !inp.current_soc.is_finite() || !(0.0..=1.0).contains(&inp.current_soc) {
        return Err("current_soc must be finite and in [0.0, 1.0]");
    }
    if !inp.distance_home_m.is_finite() || inp.distance_home_m < 0.0 {
        return Err("distance_home_m must be finite and >= 0.0");
    }
    if !inp.headwind_factor.is_finite() || inp.headwind_factor < 0.5 {
        return Err("headwind_factor must be finite and >= 0.5");
    }
    Ok(())
}

/// Evaluates whether the vehicle can continue patrol, must return to charge, or must emergency land.
pub fn evaluate_patrol_battery(
    cfg: &BatteryGateConfig,
    inp: &BatteryGateInput,
) -> Result<BatteryGateOutput, &'static str> {
    validate_config(cfg)?;
    validate_input(inp)?;

    let required_rth_soc = inp.distance_home_m * cfg.soc_per_meter * inp.headwind_factor;
    let margin_soc = inp.current_soc - (required_rth_soc + cfg.min_reserve_soc);

    let decision = if inp.current_soc <= cfg.emergency_soc || inp.current_soc < required_rth_soc {
        PatrolBatteryDecision::EmergencyLand
    } else if margin_soc <= 0.0 {
        PatrolBatteryDecision::ReturnToCharge
    } else {
        PatrolBatteryDecision::ContinuePatrol
    };

    Ok(BatteryGateOutput {
        decision,
        required_rth_soc,
        margin_soc,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_cfg() -> BatteryGateConfig {
        BatteryGateConfig {
            min_reserve_soc: 0.20,
            emergency_soc: 0.10,
            soc_per_meter: 0.001,
        }
    }

    #[test]
    fn test_invalid_inputs_rejected() {
        let cfg = default_cfg();
        let bad_cfg = BatteryGateConfig {
            emergency_soc: 0.25,
            ..cfg
        };
        let inp = BatteryGateInput {
            current_soc: 0.8,
            distance_home_m: 100.0,
            headwind_factor: 1.0,
        };
        assert!(evaluate_patrol_battery(&bad_cfg, &inp).is_err());

        let nan_inp = BatteryGateInput {
            current_soc: f64::NAN,
            ..inp
        };
        assert!(evaluate_patrol_battery(&cfg, &nan_inp).is_err());

        let neg_dist = BatteryGateInput {
            distance_home_m: -1.0,
            ..inp
        };
        assert!(evaluate_patrol_battery(&cfg, &neg_dist).is_err());
    }

    #[test]
    fn test_plenty_of_battery_continues_patrol() {
        let out = evaluate_patrol_battery(
            &default_cfg(),
            &BatteryGateInput {
                current_soc: 0.8,
                distance_home_m: 100.0,
                headwind_factor: 1.0,
            },
        )
        .unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ContinuePatrol);
        assert!((out.margin_soc - 0.5).abs() < 1e-12);
    }

    #[test]
    fn test_tight_reserve_returns_to_charge() {
        let out = evaluate_patrol_battery(
            &default_cfg(),
            &BatteryGateInput {
                current_soc: 0.35,
                distance_home_m: 200.0,
                headwind_factor: 1.0,
            },
        )
        .unwrap();
        assert_eq!(out.decision, PatrolBatteryDecision::ReturnToCharge);
        assert!((out.margin_soc - (-0.05)).abs() < 1e-12);
    }

    #[test]
    fn test_critical_battery_emergency_lands() {
        let out_low = evaluate_patrol_battery(
            &default_cfg(),
            &BatteryGateInput {
                current_soc: 0.09,
                distance_home_m: 10.0,
                headwind_factor: 1.0,
            },
        )
        .unwrap();
        assert_eq!(out_low.decision, PatrolBatteryDecision::EmergencyLand);

        let out_short = evaluate_patrol_battery(
            &default_cfg(),
            &BatteryGateInput {
                current_soc: 0.15,
                distance_home_m: 200.0,
                headwind_factor: 1.0,
            },
        )
        .unwrap();
        assert_eq!(out_short.decision, PatrolBatteryDecision::EmergencyLand);
    }
}
