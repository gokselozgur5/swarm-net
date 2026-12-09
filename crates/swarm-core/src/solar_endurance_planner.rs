//! Diurnal solar UAV irradiance harvest and overnight endurance planner.

/// Configuration parameters for diurnal solar-UAV energy balance planning.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolarEnduranceConfig {
    pub wing_area_m2: f64,
    pub panel_efficiency: f64,
    pub mppt_efficiency: f64,
    pub cruise_power_w: f64,
    pub avionics_power_w: f64,
    pub battery_capacity_wh: f64,
    pub reserve_fraction: f64,
    pub daylight_hours: f64,
}

/// Diurnal energy balance and overnight survival margin report.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SolarEnduranceReport {
    pub harvested_wh: f64,
    pub day_load_wh: f64,
    pub night_load_wh: f64,
    pub end_of_day_wh: f64,
    pub dawn_margin_wh: f64,
    pub overnight_sustainable: bool,
}

/// Validation errors for solar endurance planning inputs.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SolarPlannerError {
    NonFiniteInput,
    OutOfRange(&'static str),
}

/// Validates configuration values for finiteness and physical bounds.
pub fn validate_config(cfg: &SolarEnduranceConfig) -> Result<(), SolarPlannerError> {
    let vals = [
        cfg.wing_area_m2,
        cfg.panel_efficiency,
        cfg.mppt_efficiency,
        cfg.cruise_power_w,
        cfg.avionics_power_w,
        cfg.battery_capacity_wh,
        cfg.reserve_fraction,
        cfg.daylight_hours,
    ];
    if vals.iter().any(|v| !v.is_finite()) {
        return Err(SolarPlannerError::NonFiniteInput);
    }
    if cfg.wing_area_m2 <= 0.0 || cfg.battery_capacity_wh <= 0.0 {
        return Err(SolarPlannerError::OutOfRange(
            "positive area and capacity required",
        ));
    }
    if !(0.0..=1.0).contains(&cfg.panel_efficiency) || !(0.0..=1.0).contains(&cfg.mppt_efficiency) {
        return Err(SolarPlannerError::OutOfRange(
            "efficiency must be in [0, 1]",
        ));
    }
    if !(0.0..=1.0).contains(&cfg.reserve_fraction) || !(0.0..=24.0).contains(&cfg.daylight_hours) {
        return Err(SolarPlannerError::OutOfRange(
            "reserve or daylight out of range",
        ));
    }
    if cfg.cruise_power_w < 0.0 || cfg.avionics_power_w < 0.0 {
        return Err(SolarPlannerError::OutOfRange("power cannot be negative"));
    }
    Ok(())
}

/// Evaluates diurnal solar harvest, daytime balance, and overnight battery margin.
pub fn evaluate_diurnal_balance(
    cfg: &SolarEnduranceConfig,
    mean_irradiance_w_m2: f64,
    initial_soc_fraction: f64,
) -> Result<SolarEnduranceReport, SolarPlannerError> {
    validate_config(cfg)?;
    if !mean_irradiance_w_m2.is_finite() || !initial_soc_fraction.is_finite() {
        return Err(SolarPlannerError::NonFiniteInput);
    }
    if mean_irradiance_w_m2 < 0.0 || !(0.0..=1.0).contains(&initial_soc_fraction) {
        return Err(SolarPlannerError::OutOfRange(
            "invalid irradiance or initial SOC",
        ));
    }
    let harvest_w =
        mean_irradiance_w_m2 * cfg.wing_area_m2 * cfg.panel_efficiency * cfg.mppt_efficiency;
    let harvested_wh = harvest_w * cfg.daylight_hours;
    let total_power_w = cfg.cruise_power_w + cfg.avionics_power_w;
    let day_load_wh = total_power_w * cfg.daylight_hours;
    let night_load_wh = total_power_w * (24.0 - cfg.daylight_hours);
    let initial_wh = initial_soc_fraction * cfg.battery_capacity_wh;
    let end_of_day_wh =
        (initial_wh + harvested_wh - day_load_wh).clamp(0.0, cfg.battery_capacity_wh);
    let dawn_margin_wh =
        end_of_day_wh - night_load_wh - cfg.reserve_fraction * cfg.battery_capacity_wh;
    Ok(SolarEnduranceReport {
        harvested_wh,
        day_load_wh,
        night_load_wh,
        end_of_day_wh,
        dawn_margin_wh,
        overnight_sustainable: dawn_margin_wh >= 0.0,
    })
}

/// Computes maximum 24-hour energy-neutral cruise power in watts.
pub fn max_sustainable_cruise_power_w(
    cfg: &SolarEnduranceConfig,
    mean_irradiance_w_m2: f64,
) -> Result<f64, SolarPlannerError> {
    validate_config(cfg)?;
    if !mean_irradiance_w_m2.is_finite() {
        return Err(SolarPlannerError::NonFiniteInput);
    }
    if mean_irradiance_w_m2 < 0.0 {
        return Err(SolarPlannerError::OutOfRange(
            "irradiance cannot be negative",
        ));
    }
    let harvested_wh = mean_irradiance_w_m2
        * cfg.wing_area_m2
        * cfg.panel_efficiency
        * cfg.mppt_efficiency
        * cfg.daylight_hours;
    Ok((harvested_wh / 24.0 - cfg.avionics_power_w).max(0.0))
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sample_cfg() -> SolarEnduranceConfig {
        SolarEnduranceConfig {
            wing_area_m2: 2.5,
            panel_efficiency: 0.22,
            mppt_efficiency: 0.95,
            cruise_power_w: 110.0,
            avionics_power_w: 15.0,
            battery_capacity_wh: 2000.0,
            reserve_fraction: 0.15,
            daylight_hours: 12.0,
        }
    }

    #[test]
    fn test_sustainable_diurnal_balance() {
        let report = evaluate_diurnal_balance(&sample_cfg(), 650.0, 0.5).unwrap();
        assert!(report.harvested_wh > report.day_load_wh);
        assert!(report.overnight_sustainable);
        assert!(report.dawn_margin_wh > 0.0);
    }

    #[test]
    fn test_unsustainable_low_irradiance() {
        let report = evaluate_diurnal_balance(&sample_cfg(), 100.0, 0.2).unwrap();
        assert!(!report.overnight_sustainable);
        assert!(report.dawn_margin_wh < 0.0);
    }

    #[test]
    fn test_rejects_non_finite_and_negative_inputs() {
        let mut cfg = sample_cfg();
        cfg.wing_area_m2 = f64::NAN;
        assert_eq!(
            validate_config(&cfg),
            Err(SolarPlannerError::NonFiniteInput)
        );
        let ok_cfg = sample_cfg();
        assert_eq!(
            evaluate_diurnal_balance(&ok_cfg, -10.0, 0.5),
            Err(SolarPlannerError::OutOfRange(
                "invalid irradiance or initial SOC"
            ))
        );
    }

    #[test]
    fn test_max_sustainable_cruise_power() {
        let max_p = max_sustainable_cruise_power_w(&sample_cfg(), 600.0).unwrap();
        assert!((max_p - 141.75).abs() < 1e-6);
    }
}
