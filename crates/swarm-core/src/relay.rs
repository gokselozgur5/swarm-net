//! Communication relay node placement and hop-chain evaluation.

use crate::vec3::Vec3;

/// Errors returned by relay planning and selection operations.
#[derive(Debug, Clone, PartialEq)]
pub enum RelayError {
    InvalidRange,
    EmptyCandidates,
    UnreachableTarget,
}

/// Configuration for relay placement and link-budget thresholds.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelayConfig {
    pub max_hop_range_m: f64,
    pub min_margin_db: f64,
    pub path_loss_exp: f64,
}

impl Default for RelayConfig {
    fn default() -> Self {
        Self {
            max_hop_range_m: 500.0,
            min_margin_db: 10.0,
            path_loss_exp: 2.2,
        }
    }
}

/// A candidate or placed relay node in 3D space.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RelayNode {
    pub id: u32,
    pub position: Vec3,
    pub battery_pct: f64,
}

const MAX_RELAY_HOPS: usize = 10_000;

fn is_finite_vec3(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

fn distance_m(a: Vec3, b: Vec3) -> f64 {
    let dx = b.x - a.x;
    let dy = b.y - a.y;
    let dz = b.z - a.z;
    (dx * dx + dy * dy + dz * dz).sqrt()
}

/// Computes evenly spaced relay positions between `origin` and `target`.
pub fn plan_relay_positions(
    origin: Vec3,
    target: Vec3,
    config: &RelayConfig,
) -> Result<Vec<Vec3>, RelayError> {
    if !config.max_hop_range_m.is_finite()
        || config.max_hop_range_m <= 0.0
        || !is_finite_vec3(origin)
        || !is_finite_vec3(target)
    {
        return Err(RelayError::InvalidRange);
    }
    let dist = distance_m(origin, target);
    if !dist.is_finite() {
        return Err(RelayError::InvalidRange);
    }
    if dist <= config.max_hop_range_m {
        return Ok(Vec::new());
    }
    let hops_f = (dist / config.max_hop_range_m).ceil();
    if !hops_f.is_finite() || hops_f > MAX_RELAY_HOPS as f64 {
        return Err(RelayError::InvalidRange);
    }
    let hops = hops_f as usize;
    let mut positions = Vec::with_capacity(hops.saturating_sub(1));
    for i in 1..hops {
        let t = (i as f64) / (hops as f64);
        positions.push(Vec3::new(
            origin.x + (target.x - origin.x) * t,
            origin.y + (target.y - origin.y) * t,
            origin.z + (target.z - origin.z) * t,
        ));
    }
    Ok(positions)
}

/// Selects the best candidate relay that bridges `origin` and `target` within range.
pub fn select_best_relay(
    origin: Vec3,
    target: Vec3,
    candidates: &[RelayNode],
    config: &RelayConfig,
) -> Result<RelayNode, RelayError> {
    if config.max_hop_range_m <= 0.0 {
        return Err(RelayError::InvalidRange);
    }
    if candidates.is_empty() {
        return Err(RelayError::EmptyCandidates);
    }
    let mut best: Option<(f64, RelayNode)> = None;
    for &node in candidates {
        let d1 = distance_m(origin, node.position);
        let d2 = distance_m(node.position, target);
        let worst_hop = d1.max(d2);
        if worst_hop <= config.max_hop_range_m {
            let score = node.battery_pct - 0.05 * worst_hop;
            if best.map_or(true, |(b_score, _)| score > b_score) {
                best = Some((score, node));
            }
        }
    }
    best.map(|(_, node)| node)
        .ok_or(RelayError::UnreachableTarget)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn plan_positions_direct_and_multi_hop() {
        let cfg = RelayConfig {
            max_hop_range_m: 100.0,
            ..Default::default()
        };
        let origin = Vec3::new(0.0, 0.0, 0.0);
        assert!(
            plan_relay_positions(origin, Vec3::new(80.0, 0.0, 0.0), &cfg)
                .unwrap()
                .is_empty()
        );

        let hops = plan_relay_positions(origin, Vec3::new(250.0, 0.0, 0.0), &cfg).unwrap();
        assert_eq!(hops.len(), 2);
        assert!((hops[0].x - 250.0 / 3.0).abs() < 1e-6);
    }

    #[test]
    fn select_best_relay_prefers_battery_and_checks_bounds() {
        let cfg = RelayConfig {
            max_hop_range_m: 100.0,
            ..Default::default()
        };
        let origin = Vec3::new(0.0, 0.0, 0.0);
        let target = Vec3::new(150.0, 0.0, 0.0);
        assert_eq!(
            select_best_relay(origin, target, &[], &cfg),
            Err(RelayError::EmptyCandidates)
        );

        let candidates = [
            RelayNode {
                id: 1,
                position: Vec3::new(75.0, 0.0, 0.0),
                battery_pct: 60.0,
            },
            RelayNode {
                id: 2,
                position: Vec3::new(75.0, 0.0, 0.0),
                battery_pct: 90.0,
            },
            RelayNode {
                id: 3,
                position: Vec3::new(200.0, 0.0, 0.0),
                battery_pct: 100.0,
            },
        ];
        let chosen = select_best_relay(origin, target, &candidates, &cfg).unwrap();
        assert_eq!(chosen.id, 2);
    }

    #[test]
    fn plan_positions_rejects_non_finite_and_excessive_hops() {
        let cfg = RelayConfig::default();
        let ok = Vec3::new(1000.0, 0.0, 0.0);
        let origin = Vec3::new(0.0, 0.0, 0.0);

        assert_eq!(
            plan_relay_positions(Vec3::new(f64::NAN, 0.0, 0.0), ok, &cfg),
            Err(RelayError::InvalidRange)
        );
        assert_eq!(
            plan_relay_positions(origin, Vec3::new(f64::INFINITY, 0.0, 0.0), &cfg),
            Err(RelayError::InvalidRange)
        );

        let nan_cfg = RelayConfig {
            max_hop_range_m: f64::NAN,
            ..Default::default()
        };
        assert_eq!(
            plan_relay_positions(origin, ok, &nan_cfg),
            Err(RelayError::InvalidRange)
        );

        let tiny_cfg = RelayConfig {
            max_hop_range_m: 1e-300,
            ..Default::default()
        };
        assert_eq!(
            plan_relay_positions(origin, ok, &tiny_cfg),
            Err(RelayError::InvalidRange)
        );
    }

    #[test]
    fn relay_planning_and_selection_enforce_link_budget_thresholds() {
        let (o, t, far) = (
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(150.0, 0.0, 0.0),
            Vec3::new(1000.0, 0.0, 0.0),
        );
        let mk = |id, x, battery_pct| RelayNode {
            id,
            position: Vec3::new(x, 0.0, 0.0),
            battery_pct,
        };
        let cs = [mk(1, 75.0, 60.0), mk(2, 75.0, 90.0), mk(3, 100.0, 100.0)];
        let base = RelayConfig {
            max_hop_range_m: 100.0,
            ..Default::default()
        };
        let hi = RelayConfig {
            min_margin_db: 1000.0,
            ..base
        };
        let steep = RelayConfig {
            path_loss_exp: 6.0,
            ..base
        };
        let bad = RelayConfig {
            min_margin_db: f64::NAN,
            path_loss_exp: -42.0,
            ..base
        };

        for (cfg, exp) in [
            (hi, RelayError::UnreachableTarget),
            (steep, RelayError::UnreachableTarget),
            (bad, RelayError::InvalidRange),
        ] {
            assert_eq!(select_best_relay(o, t, &cs, &cfg), Err(exp));
        }
        assert!(
            plan_relay_positions(o, far, &steep).unwrap().len()
                > plan_relay_positions(o, far, &base).unwrap().len()
        );
        assert_eq!(
            plan_relay_positions(o, far, &hi),
            Err(RelayError::UnreachableTarget)
        );
        assert_eq!(
            plan_relay_positions(o, far, &bad),
            Err(RelayError::InvalidRange)
        );
    }
}
