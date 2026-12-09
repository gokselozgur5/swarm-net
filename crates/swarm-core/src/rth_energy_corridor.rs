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

/// Evaluates wind-adjusted RTH energy requirements, PNR distance, and RTH trigger.
pub fn evaluate_rth_corridor(
    cfg: RthCorridorConfig,
    distance_to_home_m: f64,
    headwind_mps: f64,
    available_energy_wh: f64,
) -> Result<RthCorridorEstimate, RthCorridorError> {
    validate_inputs(cfg, distance_to_home_m, headwind_mps, available_energy_wh)?;
    let rth_groundspeed_mps = cfg.cruise_airspeed_mps - headwind_mps;
    let rth_time_h = (distance_to_home_m / rth_groundspeed_mps) / 3600.0;
    let rth_energy_wh = cfg.power_draw_watts * rth_time_h;
    let reserve_wh = available_energy_wh * cfg.reserve_fraction;
    let required_wh = rth_energy_wh + reserve_wh;
    let energy_margin_wh = available_energy_wh - required_wh;
    let usable_wh = available_energy_wh * (1.0 - cfg.reserve_fraction);
    let point_of_no_return_m = (usable_wh / cfg.power_draw_watts) * 3600.0 * rth_groundspeed_mps;

    Ok(RthCorridorEstimate {
        rth_groundspeed_mps,
        rth_energy_wh,
        reserve_wh,
        required_wh,
        energy_margin_wh,
        point_of_no_return_m,
        must_rth: energy_margin_wh <= 0.0,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn default_cfg() -> RthCorridorConfig {
        RthCorridorConfig {
            cruise_airspeed_mps: 15.0,
            power_draw_watts: 180.0,
            reserve_fraction: 0.2,
        }
    }

    #[test]
    fn nominal_safe_corridor() {
        let est = evaluate_rth_corridor(default_cfg(), 1500.0, 0.0, 100.0).unwrap();
        assert!(!est.must_rth);
        assert!((est.rth_groundspeed_mps - 15.0).abs() < 1e-9);
        assert!((est.rth_energy_wh - 5.0).abs() < 1e-9);
        assert!((est.reserve_wh - 20.0).abs() < 1e-9);
        assert!((est.energy_margin_wh - 75.0).abs() < 1e-9);
        assert!(est.point_of_no_return_m > 1500.0);
    }

    #[test]
    fn headwind_triggers_mandatory_rth() {
        let est = evaluate_rth_corridor(default_cfg(), 3600.0, 10.0, 40.0).unwrap();
        assert!(est.must_rth);
        assert!((est.rth_groundspeed_mps - 5.0).abs() < 1e-9);
        assert!(est.energy_margin_wh <= 0.0);
    }

    #[test]
    fn rejects_unflyable_headwind() {
        let err = evaluate_rth_corridor(default_cfg(), 500.0, 15.0, 50.0).unwrap_err();
        assert_eq!(err, RthCorridorError::HeadwindExceedsAirspeed);
    }

    #[test]
    fn rejects_invalid_inputs() {
        assert_eq!(
            evaluate_rth_corridor(default_cfg(), f64::NAN, 0.0, 50.0),
            Err(RthCorridorError::InvalidInput)
        );
        assert_eq!(
            evaluate_rth_corridor(default_cfg(), -1.0, 0.0, 50.0),
            Err(RthCorridorError::InvalidInput)
        );
    }
}
