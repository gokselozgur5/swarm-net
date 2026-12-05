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

/// Selected agent and energy breakdown for a routed task or relay hop.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct EnergyDecision {
    pub selected_id: u32,
    pub task_cost_wh: f64,
    pub rth_cost_wh: f64,
    pub post_margin_wh: f64,
}

/// Evaluates task cost, RTH cost, and post-mission Wh margin for `agent`.
pub fn evaluate_agent_energy(agent: &EnergyAgent, target: Vec3, wind: Vec3, cfg: &EnergyRouterConfig) -> Result<EnergyDecision, EnergyRouterError> {
    if !agent.remaining_wh.is_finite() || agent.remaining_wh < 0.0 {
        return Err(EnergyRouterError::InvalidState);
    }
    let task_cost_wh = estimate_leg_energy_wh(agent.position, target, wind, cfg)?;
    let rth_cost_wh = estimate_leg_energy_wh(target, agent.home, wind, cfg)?;
    let post_margin_wh = agent.remaining_wh - task_cost_wh - rth_cost_wh - cfg.reserve_wh;
    Ok(EnergyDecision { selected_id: agent.id, task_cost_wh, rth_cost_wh, post_margin_wh })
}

/// Returns remaining Wh margin after task execution, RTH transit, and reserve.
pub fn remaining_wh_margin(agent: &EnergyAgent, target: Vec3, wind: Vec3, cfg: &EnergyRouterConfig) -> Result<f64, EnergyRouterError> {
    Ok(evaluate_agent_energy(agent, target, wind, cfg)?.post_margin_wh)
}

/// Returns true when `agent` lacks sufficient Wh margin and must trigger RTH.
pub fn requires_rth(agent: &EnergyAgent, target: Vec3, wind: Vec3, cfg: &EnergyRouterConfig) -> Result<bool, EnergyRouterError> {
    Ok(remaining_wh_margin(agent, target, wind, cfg)? < 0.0)
}

/// Selects the feasible handoff candidate with the highest post-mission Wh margin.
pub fn select_handoff_candidate(target: Vec3, wind: Vec3, candidates: &[EnergyAgent], cfg: &EnergyRouterConfig) -> Result<EnergyDecision, EnergyRouterError> {
    validate_config(cfg)?;
    let mut best: Option<EnergyDecision> = None;
    for candidate in candidates {
        if let Ok(d) = evaluate_agent_energy(candidate, target, wind, cfg) {
            if d.post_margin_wh >= 0.0 {
                let better = best.map_or(true, |b| {
                    d.post_margin_wh > b.post_margin_wh + 1e-9
                        || ((d.post_margin_wh - b.post_margin_wh).abs() <= 1e-9
                            && (d.task_cost_wh < b.task_cost_wh - 1e-9
                                || ((d.task_cost_wh - b.task_cost_wh).abs() <= 1e-9 && d.selected_id < b.selected_id)))
                });
                if better {
                    best = Some(d);
                }
            }
        }
    }
    best.ok_or(EnergyRouterError::NoViableCandidate)
}

/// Keeps `incumbent` when margin is non-negative, otherwise selects a handoff candidate.
pub fn reroute_or_handoff(incumbent: &EnergyAgent, target: Vec3, wind: Vec3, candidates: &[EnergyAgent], cfg: &EnergyRouterConfig) -> Result<EnergyDecision, EnergyRouterError> {
    validate_config(cfg)?;
    if let Ok(d) = evaluate_agent_energy(incumbent, target, wind, cfg) {
        if d.post_margin_wh >= 0.0 {
            return Ok(d);
        }
    }
    select_handoff_candidate(target, wind, candidates, cfg)
}
