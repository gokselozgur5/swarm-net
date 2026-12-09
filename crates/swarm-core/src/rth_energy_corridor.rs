//! Wind-adjusted return-to-home (RTH) energy reserve and point-of-no-return guard.

/// Configuration for the RTH energy corridor calculator.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RthCorridorConfig {
    pub cruise_airspeed_mps: f64,
    pub power_draw_watts: f64,
    pub reserve_fraction: f64,
}

/// Errors returned when RTH corridor inputs are invalid or unflyable.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RthCorridorError {
    InvalidInput,
    HeadwindExceedsAirspeed,
}

/// Computed RTH energy corridor metrics and mandatory RTH decision.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RthCorridorEstimate {
    pub rth_groundspeed_mps: f64,
    pub rth_energy_wh: f64,
    pub reserve_wh: f64,
    pub required_wh: f64,
    pub energy_margin_wh: f64,
    pub point_of_no_return_m: f64,
    pub must_rth: bool,
}

fn validate_inputs(
    cfg: RthCorridorConfig,
    distance_to_home_m: f64,
    headwind_mps: f64,
    available_energy_wh: f64,
) -> Result<(), RthCorridorError> {
    let vals = [
        cfg.cruise_airspeed_mps,
        cfg.power_draw_watts,
        cfg.reserve_fraction,
        distance_to_home_m,
        headwind_mps,
        available_energy_wh,
    ];
    if vals.iter().any(|v| !v.is_finite())
        || cfg.cruise_airspeed_mps <= 0.0
        || cfg.power_draw_watts <= 0.0
        || !(0.0..1.0).contains(&cfg.reserve_fraction)
        || distance_to_home_m < 0.0
        || available_energy_wh < 0.0
    {
        return Err(RthCorridorError::InvalidInput);
    }
    if headwind_mps >= cfg.cruise_airspeed_mps {
        return Err(RthCorridorError::HeadwindExceedsAirspeed);
    }
    Ok(())
}
