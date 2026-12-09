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
    let pos_ok = [
        cfg.cruise_airspeed_mps,
        cfg.cruise_power_w,
        cfg.min_ground_speed_mps,
    ]
    .iter()
    .all(|v| v.is_finite() && *v > 0.0);
    if pos_ok && cfg.reserve_wh.is_finite() && cfg.reserve_wh >= 0.0 {
        Ok(())
    } else {
        Err(EnergyRouterError::InvalidConfig)
    }
}

fn is_finite_vec3(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

/// Computes wind-adjusted ground speed (m/s) along the 3D leg vector `delta`.
pub fn wind_adjusted_ground_speed(
    delta: Vec3,
    wind: Vec3,
    cfg: &EnergyRouterConfig,
) -> Result<f64, EnergyRouterError> {
    validate_config(cfg)?;
    if !is_finite_vec3(delta) || !is_finite_vec3(wind) {
        return Err(EnergyRouterError::InvalidState);
    }
    let dist = delta.norm();
    if !dist.is_finite() {
        return Err(EnergyRouterError::InvalidState);
    }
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
    if !gs.is_finite() {
        return Err(EnergyRouterError::InvalidState);
    }
    if gs < cfg.min_ground_speed_mps {
        Err(EnergyRouterError::HeadwindExceedsAirspeed)
    } else {
        Ok(gs)
    }
}

/// Estimates wind-adjusted energy cost (Wh) for flying from `from` to `to`.
pub fn estimate_leg_energy_wh(
    from: Vec3,
    to: Vec3,
    wind: Vec3,
    cfg: &EnergyRouterConfig,
) -> Result<f64, EnergyRouterError> {
    if !is_finite_vec3(from) || !is_finite_vec3(to) || !is_finite_vec3(wind) {
        return Err(EnergyRouterError::InvalidState);
    }
    let delta = to.sub(from);
    let dist = delta.norm();
    let gs = wind_adjusted_ground_speed(delta, wind, cfg)?;
    Ok(if dist <= 1e-9 {
        0.0
    } else {
        (dist / gs / 3600.0) * cfg.cruise_power_w
    })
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
pub fn evaluate_agent_energy(
    agent: &EnergyAgent,
    target: Vec3,
    wind: Vec3,
    cfg: &EnergyRouterConfig,
) -> Result<EnergyDecision, EnergyRouterError> {
    if !agent.remaining_wh.is_finite()
        || agent.remaining_wh < 0.0
        || !is_finite_vec3(agent.position)
        || !is_finite_vec3(agent.home)
        || !is_finite_vec3(target)
        || !is_finite_vec3(wind)
    {
        return Err(EnergyRouterError::InvalidState);
    }
    let task_cost_wh = estimate_leg_energy_wh(agent.position, target, wind, cfg)?;
    let rth_cost_wh = estimate_leg_energy_wh(target, agent.home, wind, cfg)?;
    let post_margin_wh = agent.remaining_wh - task_cost_wh - rth_cost_wh - cfg.reserve_wh;
    Ok(EnergyDecision {
        selected_id: agent.id,
        task_cost_wh,
        rth_cost_wh,
        post_margin_wh,
    })
}

/// Returns remaining Wh margin after task execution, RTH transit, and reserve.
pub fn remaining_wh_margin(
    agent: &EnergyAgent,
    target: Vec3,
    wind: Vec3,
    cfg: &EnergyRouterConfig,
) -> Result<f64, EnergyRouterError> {
    Ok(evaluate_agent_energy(agent, target, wind, cfg)?.post_margin_wh)
}

/// Returns true when `agent` lacks sufficient Wh margin and must trigger RTH.
pub fn requires_rth(
    agent: &EnergyAgent,
    target: Vec3,
    wind: Vec3,
    cfg: &EnergyRouterConfig,
) -> Result<bool, EnergyRouterError> {
    Ok(remaining_wh_margin(agent, target, wind, cfg)? < 0.0)
}

/// Selects the feasible handoff candidate with the highest post-mission Wh margin.
pub fn select_handoff_candidate(
    target: Vec3,
    wind: Vec3,
    candidates: &[EnergyAgent],
    cfg: &EnergyRouterConfig,
) -> Result<EnergyDecision, EnergyRouterError> {
    validate_config(cfg)?;
    let mut best: Option<EnergyDecision> = None;
    for candidate in candidates {
        if let Ok(d) = evaluate_agent_energy(candidate, target, wind, cfg) {
            if d.post_margin_wh >= 0.0 {
                let better = best.map_or(true, |b| {
                    d.post_margin_wh > b.post_margin_wh + 1e-9
                        || ((d.post_margin_wh - b.post_margin_wh).abs() <= 1e-9
                            && (d.task_cost_wh < b.task_cost_wh - 1e-9
                                || ((d.task_cost_wh - b.task_cost_wh).abs() <= 1e-9
                                    && d.selected_id < b.selected_id)))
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
pub fn reroute_or_handoff(
    incumbent: &EnergyAgent,
    target: Vec3,
    wind: Vec3,
    candidates: &[EnergyAgent],
    cfg: &EnergyRouterConfig,
) -> Result<EnergyDecision, EnergyRouterError> {
    validate_config(cfg)?;
    if let Ok(d) = evaluate_agent_energy(incumbent, target, wind, cfg) {
        if d.post_margin_wh >= 0.0 {
            return Ok(d);
        }
    }
    select_handoff_candidate(target, wind, candidates, cfg)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn test_cfg() -> EnergyRouterConfig {
        EnergyRouterConfig {
            cruise_airspeed_mps: 15.0,
            cruise_power_w: 360.0,
            reserve_wh: 10.0,
            min_ground_speed_mps: 2.0,
        }
    }

    #[test]
    fn wind_adjusts_energy_cost() {
        let cfg = test_cfg();
        let (a, b) = (Vec3::new(0.0, 0.0, 0.0), Vec3::new(3000.0, 0.0, 0.0));
        let calm = estimate_leg_energy_wh(a, b, Vec3::default(), &cfg).unwrap();
        let tail = estimate_leg_energy_wh(a, b, Vec3::new(5.0, 0.0, 0.0), &cfg).unwrap();
        let head = estimate_leg_energy_wh(a, b, Vec3::new(-5.0, 0.0, 0.0), &cfg).unwrap();
        assert!(
            (calm - 20.0).abs() < 1e-6 && (tail - 15.0).abs() < 1e-6 && (head - 30.0).abs() < 1e-6
        );
        assert_eq!(
            estimate_leg_energy_wh(a, b, Vec3::new(-14.0, 0.0, 0.0), &cfg),
            Err(EnergyRouterError::HeadwindExceedsAirspeed)
        );
    }

    #[test]
    fn rth_threshold_checks_margin() {
        let cfg = test_cfg();
        let target = Vec3::new(3000.0, 0.0, 0.0);
        let healthy = EnergyAgent {
            id: 1,
            position: Vec3::default(),
            home: Vec3::default(),
            remaining_wh: 55.0,
        };
        let low = EnergyAgent {
            remaining_wh: 45.0,
            ..healthy
        };
        assert!(
            (remaining_wh_margin(&healthy, target, Vec3::default(), &cfg).unwrap() - 5.0).abs()
                < 1e-6
        );
        assert!(!requires_rth(&healthy, target, Vec3::default(), &cfg).unwrap());
        assert!(requires_rth(&low, target, Vec3::default(), &cfg).unwrap());
    }

    #[test]
    fn handoff_selects_highest_margin_and_reroutes() {
        let cfg = test_cfg();
        let target = Vec3::new(3000.0, 0.0, 0.0);
        let incumbent = EnergyAgent {
            id: 1,
            position: Vec3::default(),
            home: Vec3::default(),
            remaining_wh: 45.0,
        };
        let c1 = EnergyAgent {
            id: 2,
            remaining_wh: 65.0,
            ..incumbent
        };
        let c2 = EnergyAgent {
            id: 3,
            remaining_wh: 90.0,
            ..incumbent
        };
        let picked =
            reroute_or_handoff(&incumbent, target, Vec3::default(), &[c1, c2], &cfg).unwrap();
        assert_eq!(picked.selected_id, 3);
        assert!((picked.post_margin_wh - 40.0).abs() < 1e-6);
        assert_eq!(
            select_handoff_candidate(target, Vec3::default(), &[incumbent], &cfg),
            Err(EnergyRouterError::NoViableCandidate)
        );
    }

    #[test]
    fn non_finite_inputs_return_invalid_state() {
        let cfg = EnergyRouterConfig::default();
        let target = Vec3::new(5000.0, 0.0, 50.0);
        let base = EnergyAgent {
            id: 1,
            position: Vec3::new(0.0, 0.0, 50.0),
            home: Vec3::default(),
            remaining_wh: 0.0,
        };
        assert_eq!(requires_rth(&base, target, Vec3::default(), &cfg), Ok(true));
        let err = EnergyRouterError::InvalidState;
        for wind in [
            Vec3::new(f64::NAN, 0.0, 0.0),
            Vec3::new(0.0, f64::NAN, 0.0),
            Vec3::new(0.0, 0.0, f64::NAN),
            Vec3::new(f64::INFINITY, 0.0, 0.0),
        ] {
            let delta = target.sub(base.position);
            assert_eq!(wind_adjusted_ground_speed(delta, wind, &cfg), Err(err));
            assert_eq!(requires_rth(&base, target, wind, &cfg), Err(err));
            assert_eq!(remaining_wh_margin(&base, target, wind, &cfg), Err(err));
        }
        let mut bad_home = base;
        bad_home.home.x = f64::NAN;
        let mut bad_pos = base;
        bad_pos.position.x = f64::INFINITY;
        for (a, t) in [
            (bad_home, target),
            (bad_pos, target),
            (base, Vec3::new(f64::NAN, 0.0, 50.0)),
        ] {
            assert_eq!(requires_rth(&a, t, Vec3::default(), &cfg), Err(err));
        }
    }
}
