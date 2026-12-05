//! Energy-aware task and relay re-routing under wind and RTH constraints.

use crate::vec3::Vec3;

/// Errors returned by energy-aware routing and handoff checks.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum EnergyRouterError {
    InvalidConfig,
    InvalidState,
    HeadwindExceedsAirspeed,
    NoViableCandidate,
}

/// Configuration for wind-adjusted energy budgeting and RTH reserves.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnergyRouterConfig {
    pub cruise_airspeed_mps: f64,
    pub cruise_power_w: f64,
    pub reserve_wh: f64,
    pub min_ground_speed_mps: f64,
}

impl Default for EnergyRouterConfig {
    fn default() -> Self {
        Self {
            cruise_airspeed_mps: 15.0,
            cruise_power_w: 240.0,
            reserve_wh: 15.0,
            min_ground_speed_mps: 2.0,
        }
    }
}

/// Agent energy and position state for task or relay handoff evaluation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnergyAgent {
    pub id: u32,
    pub position: Vec3,
    pub home: Vec3,
    pub remaining_wh: f64,
}

fn validate_config(cfg: &EnergyRouterConfig) -> Result<(), EnergyRouterError> {
    let pos_ok = [cfg.cruise_airspeed_mps, cfg.cruise_power_w, cfg.min_ground_speed_mps]
        .iter()
        .all(|v| v.is_finite() && *v > 0.0);
    if pos_ok && cfg.reserve_wh.is_finite() && cfg.reserve_wh >= 0.0 {
        Ok(())
    } else {
        Err(EnergyRouterError::InvalidConfig)
    }
}

/// Computes wind-adjusted ground speed (m/s) along the 3D leg vector `delta`.
pub fn wind_adjusted_ground_speed(delta: Vec3, wind: Vec3, cfg: &EnergyRouterConfig) -> Result<f64, EnergyRouterError> {
    validate_config(cfg)?;
    let dist = delta.norm();
    if dist <= 1e-9 {
        return Ok(cfg.cruise_airspeed_mps);
    }
    let dir = delta.scale(1.0 / dist);
    let wind_along = wind.dot(dir);
    let wind_perp_sq = (wind.dot(wind) - wind_along * wind_along).max(0.0);
    let air_along_sq = cfg.cruise_airspeed_mps * cfg.cruise_airspeed_mps - wind_perp_sq;
    if air_along_sq <= 0.0 {
        return Err(EnergyRouterError::HeadwindExceedsAirspeed);
    }
    let gs = air_along_sq.sqrt() + wind_along;
    if gs < cfg.min_ground_speed_mps { Err(EnergyRouterError::HeadwindExceedsAirspeed) } else { Ok(gs) }
}

/// Estimates wind-adjusted energy cost (Wh) for flying from `from` to `to`.
pub fn estimate_leg_energy_wh(from: Vec3, to: Vec3, wind: Vec3, cfg: &EnergyRouterConfig) -> Result<f64, EnergyRouterError> {
    let delta = to.sub(from);
    let dist = delta.norm();
    let gs = wind_adjusted_ground_speed(delta, wind, cfg)?;
    Ok(if dist <= 1e-9 { 0.0 } else { (dist / gs / 3600.0) * cfg.cruise_power_w })
}
