//! Priority-weighted low-battery drone-to-dock dispatch optimizer.

/// Low-battery drone requesting a charging dock slot.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DroneChargeDemand {
    pub drone_id: u32,
    pub pos: [f64; 2],
    pub soc: f64,
    pub priority: f64,
}

/// Charging dock with planar position and free slot count.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ChargingDock {
    pub dock_id: u32,
    pub pos: [f64; 2],
    pub available_slots: usize,
}

/// Weights and thresholds for dispatch cost calculation.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DispatchConfig {
    pub travel_weight: f64,
    pub urgency_weight: f64,
    pub max_soc: f64,
}

impl Default for DispatchConfig {
    fn default() -> Self {
        Self {
            travel_weight: 1.0,
            urgency_weight: 10.0,
            max_soc: 0.35,
        }
    }
}

/// Single drone-to-dock assignment with its weighted cost.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DispatchAssignment {
    pub drone_id: u32,
    pub dock_id: u32,
    pub cost: f64,
}

/// Non-finite dispatch weights or threshold.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DispatchError {
    NonFiniteConfig,
}

/// Complete dispatch plan with assignments and unassigned drones.
#[derive(Debug, Clone, PartialEq, Default)]
pub struct DispatchPlan {
    pub assignments: Vec<DispatchAssignment>,
    pub unassigned_drones: Vec<u32>,
    pub total_cost: f64,
}

fn is_valid_demand(d: &DroneChargeDemand, max_soc: f64) -> bool {
    d.pos[0].is_finite()
        && d.pos[1].is_finite()
        && d.soc.is_finite()
        && d.priority.is_finite()
        && d.soc <= max_soc
}

/// Compute weighted travel + urgency cost for assigning a drone to a dock.
pub fn pair_cost(d: &DroneChargeDemand, dock: &ChargingDock, cfg: &DispatchConfig) -> f64 {
    let dx = d.pos[0] - dock.pos[0];
    let dy = d.pos[1] - dock.pos[1];
    let dist = (dx * dx + dy * dy).sqrt();
    let urgency = (1.0 - d.soc.clamp(0.0, 1.0)) * d.priority.max(0.0);
    cfg.travel_weight * dist + cfg.urgency_weight * urgency
}

/// Assign low-battery drones to charging docks minimizing weighted travel + urgency cost.
pub fn optimize_charging_dispatch(
    demands: &[DroneChargeDemand],
    docks: &[ChargingDock],
    cfg: DispatchConfig,
) -> Result<DispatchPlan, DispatchError> {
    if !cfg.travel_weight.is_finite() || !cfg.urgency_weight.is_finite() || !cfg.max_soc.is_finite()
    {
        return Err(DispatchError::NonFiniteConfig);
    }
    let mut slots: Vec<(u32, [f64; 2], usize)> = docks
        .iter()
        .filter(|k| k.available_slots > 0 && k.pos[0].is_finite() && k.pos[1].is_finite())
        .map(|k| (k.dock_id, k.pos, k.available_slots))
        .collect();
    let mut ordered: Vec<&DroneChargeDemand> = demands
        .iter()
        .filter(|d| is_valid_demand(d, cfg.max_soc))
        .collect();
    ordered.sort_by(|a, b| {
        let ua = (1.0 - a.soc.clamp(0.0, 1.0)) * a.priority.max(0.0);
        let ub = (1.0 - b.soc.clamp(0.0, 1.0)) * b.priority.max(0.0);
        ub.total_cmp(&ua).then_with(|| a.drone_id.cmp(&b.drone_id))
    });
    let mut plan = DispatchPlan::default();
    for d in ordered {
        let best = slots
            .iter()
            .enumerate()
            .filter(|(_, (_, _, s))| *s > 0)
            .map(|(i, (id, pos, _))| {
                let dock = ChargingDock {
                    dock_id: *id,
                    pos: *pos,
                    available_slots: 1,
                };
                (i, *id, pair_cost(d, &dock, &cfg))
            })
            .min_by(|a, b| a.2.total_cmp(&b.2).then_with(|| a.1.cmp(&b.1)));
        if let Some((idx, dock_id, cost)) = best {
            slots[idx].2 -= 1;
            plan.total_cost += cost;
            plan.assignments.push(DispatchAssignment {
                drone_id: d.drone_id,
                dock_id,
                cost,
            });
        } else {
            plan.unassigned_drones.push(d.drone_id);
        }
    }
    Ok(plan)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn empty_inputs_return_empty_plan() {
        let plan = optimize_charging_dispatch(&[], &[], DispatchConfig::default()).unwrap();
        assert!(plan.assignments.is_empty());
        assert!(plan.unassigned_drones.is_empty());
        assert_eq!(plan.total_cost, 0.0);
    }

    #[test]
    fn nan_and_high_soc_are_filtered() {
        let demands = [
            DroneChargeDemand {
                drone_id: 1,
                pos: [f64::NAN, 0.0],
                soc: 0.2,
                priority: 1.0,
            },
            DroneChargeDemand {
                drone_id: 2,
                pos: [0.0, 0.0],
                soc: 0.8,
                priority: 1.0,
            },
        ];
        let docks = [ChargingDock {
            dock_id: 10,
            pos: [1.0, 0.0],
            available_slots: 1,
        }];
        let plan = optimize_charging_dispatch(&demands, &docks, DispatchConfig::default()).unwrap();
        assert!(plan.assignments.is_empty());
    }

    #[test]
    fn priority_weighted_assignment_respects_slots() {
        let demands = [
            DroneChargeDemand {
                drone_id: 1,
                pos: [0.0, 0.0],
                soc: 0.3,
                priority: 1.0,
            },
            DroneChargeDemand {
                drone_id: 2,
                pos: [0.0, 0.0],
                soc: 0.1,
                priority: 5.0,
            },
        ];
        let docks = [ChargingDock {
            dock_id: 7,
            pos: [3.0, 4.0],
            available_slots: 1,
        }];
        let plan = optimize_charging_dispatch(&demands, &docks, DispatchConfig::default()).unwrap();
        assert_eq!(plan.assignments.len(), 1);
        assert_eq!(plan.assignments[0].drone_id, 2);
        assert_eq!(plan.unassigned_drones, vec![1]);
    }

    #[test]
    fn non_finite_config_is_rejected() {
        let demands = [DroneChargeDemand {
            drone_id: 1,
            pos: [0.0, 0.0],
            soc: 0.2,
            priority: 1.0,
        }];
        let docks = [ChargingDock {
            dock_id: 7,
            pos: [10.0, 0.0],
            available_slots: 1,
        }];
        for cfg in [
            DispatchConfig {
                max_soc: f64::NAN,
                ..DispatchConfig::default()
            },
            DispatchConfig {
                travel_weight: f64::NAN,
                ..DispatchConfig::default()
            },
            DispatchConfig {
                urgency_weight: f64::INFINITY,
                ..DispatchConfig::default()
            },
        ] {
            let err = optimize_charging_dispatch(&demands, &docks, cfg).unwrap_err();
            assert_eq!(err, DispatchError::NonFiniteConfig);
        }
    }
}
