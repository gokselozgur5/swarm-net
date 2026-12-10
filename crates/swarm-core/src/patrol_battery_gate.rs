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
