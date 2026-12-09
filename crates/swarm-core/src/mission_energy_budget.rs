//! Pre-flight and in-flight remaining-range and RTL energy-reserve calculator.

/// Configuration for mission energy budget and RTL reserve calculations.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnergyBudgetConfig {
    /// Total usable battery energy in watt-hours.
    pub battery_capacity_wh: f64,
    /// Minimum reserve energy fraction required at landing (0.0 to 1.0).
    pub reserve_fraction: f64,
    /// Nominal cruise airspeed in meters per second.
    pub cruise_speed_mps: f64,
    /// Nominal cruise power draw in watts.
    pub cruise_power_w: f64,
}

/// Result of a mission energy budget and RTL feasibility evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnergyBudgetReport {
    pub remaining_energy_wh: f64,
    pub rtl_energy_required_wh: f64,
    pub max_range_m: f64,
    pub feasible: bool,
}

/// Validates that all inputs are finite and physically positive where required.
pub fn validate_inputs(
    cfg: &EnergyBudgetConfig,
    soc_fraction: f64,
    rtl_distance_m: f64,
    headwind_mps: f64,
) -> Result<f64, &'static str> {
    let vals = [
        cfg.battery_capacity_wh,
        cfg.reserve_fraction,
        cfg.cruise_speed_mps,
        cfg.cruise_power_w,
        soc_fraction,
        rtl_distance_m,
        headwind_mps,
    ];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err("non-finite input");
    }
    if cfg.battery_capacity_wh <= 0.0 || cfg.cruise_power_w <= 0.0 {
        return Err("capacity and power must be positive");
    }
    if !(0.0..=1.0).contains(&cfg.reserve_fraction) || !(0.0..=1.0).contains(&soc_fraction) {
        return Err("fractions must be within [0.0, 1.0]");
    }
    if rtl_distance_m < 0.0 {
        return Err("rtl_distance_m must be non-negative");
    }
    let ground_speed = cfg.cruise_speed_mps - headwind_mps;
    if ground_speed <= 0.0 {
        return Err("ground speed must be positive under headwind");
    }
    Ok(ground_speed)
}

/// Evaluates remaining usable energy, RTL energy requirement, max range, and feasibility.
pub fn evaluate_energy_budget(
    cfg: &EnergyBudgetConfig,
    soc_fraction: f64,
    rtl_distance_m: f64,
    headwind_mps: f64,
) -> Result<EnergyBudgetReport, &'static str> {
    let ground_speed_mps = validate_inputs(cfg, soc_fraction, rtl_distance_m, headwind_mps)?;
    let usable_fraction = (soc_fraction - cfg.reserve_fraction).max(0.0);
    let remaining_energy_wh = cfg.battery_capacity_wh * usable_fraction;
    let rtl_time_h = (rtl_distance_m / ground_speed_mps) / 3600.0;
    let rtl_energy_required_wh = cfg.cruise_power_w * rtl_time_h;
    let max_time_h = remaining_energy_wh / cfg.cruise_power_w;
    let max_range_m = ground_speed_mps * max_time_h * 3600.0;
    let feasible = remaining_energy_wh >= rtl_energy_required_wh;
    Ok(EnergyBudgetReport {
        remaining_energy_wh,
        rtl_energy_required_wh,
        max_range_m,
        feasible,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_cfg() -> EnergyBudgetConfig {
        EnergyBudgetConfig {
            battery_capacity_wh: 100.0,
            reserve_fraction: 0.2,
            cruise_speed_mps: 20.0,
            cruise_power_w: 200.0,
        }
    }

    #[test]
    fn feasible_with_headwind_margin() {
        let rep = evaluate_energy_budget(&sample_cfg(), 0.7, 3600.0, 5.0).unwrap();
        assert!(rep.feasible);
        assert!((rep.remaining_energy_wh - 50.0).abs() < 1e-9);
        assert!((rep.rtl_energy_required_wh - (200.0 * (3600.0 / 15.0) / 3600.0)).abs() < 1e-9);
    }

    #[test]
    fn infeasible_when_below_reserve() {
        let rep = evaluate_energy_budget(&sample_cfg(), 0.15, 100.0, 0.0).unwrap();
        assert!(!rep.feasible);
        assert_eq!(rep.remaining_energy_wh, 0.0);
    }

    #[test]
    fn rejects_non_finite_and_excess_headwind() {
        assert!(evaluate_energy_budget(&sample_cfg(), f64::NAN, 100.0, 0.0).is_err());
        assert!(evaluate_energy_budget(&sample_cfg(), 0.8, 100.0, 20.0).is_err());
    }
}
