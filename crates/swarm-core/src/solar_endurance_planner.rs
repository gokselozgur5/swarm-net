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
        return Err(SolarPlannerError::OutOfRange("positive area and capacity required"));
    }
    if !(0.0..=1.0).contains(&cfg.panel_efficiency) || !(0.0..=1.0).contains(&cfg.mppt_efficiency) {
        return Err(SolarPlannerError::OutOfRange("efficiency must be in [0, 1]"));
    }
    if !(0.0..=1.0).contains(&cfg.reserve_fraction) || !(0.0..=24.0).contains(&cfg.daylight_hours) {
        return Err(SolarPlannerError::OutOfRange("reserve or daylight out of range"));
    }
    if cfg.cruise_power_w < 0.0 || cfg.avionics_power_w < 0.0 {
        return Err(SolarPlannerError::OutOfRange("power cannot be negative"));
    }
    Ok(())
}
