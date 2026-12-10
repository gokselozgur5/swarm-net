//! Assigns battery-legal UAVs to unclaimed patrol sectors.

use std::collections::{HashMap, HashSet};

use crate::patrol_battery_gate::{
    evaluate_patrol_battery, BatteryGateConfig, BatteryGateInput, PatrolBatteryDecision,
};
use crate::patrol_sector_scorer::{select_best, SectorCandidate, SectorScorerConfig};

/// One UAV's battery telemetry for fleet dispatch.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FleetUav {
    pub uav_id: u32,
    pub current_soc: f64,
    pub distance_home_m: f64,
    pub headwind_factor: f64,
}

/// A patrol sector waiting for a battery-legal UAV.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct PatrolSector {
    pub sector_id: u32,
    pub age_s: f64,
    pub priority: f64,
}

/// Travel distance from one UAV to one sector.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct UavSectorLeg {
    pub uav_id: u32,
    pub sector_id: u32,
    pub distance_m: f64,
}

/// Battery decision plus the sector claimed for a continuing UAV.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FleetAssignment {
    pub uav_id: u32,
    pub decision: PatrolBatteryDecision,
    pub required_rth_soc: f64,
    pub margin_soc: f64,
    pub sector_id: Option<u32>,
    pub score: Option<f64>,
}

pub(crate) fn finite_non_neg(value: f64, name: &str) -> Result<(), String> {
    if !value.is_finite() || value < 0.0 {
        return Err(format!("{name} must be finite and >= 0.0"));
    }
    Ok(())
}

/// Gates each UAV, then gives continuing UAVs the best unclaimed sector.
pub fn dispatch_patrol_fleet(
    battery: &BatteryGateConfig,
    scorer: &SectorScorerConfig,
    uavs: &[FleetUav],
    sectors: &[PatrolSector],
    legs: &[UavSectorLeg],
) -> Result<Vec<FleetAssignment>, String> {
    select_best(scorer, &[])?;
    evaluate_patrol_battery(
        battery,
        &BatteryGateInput {
            current_soc: 1.0,
            distance_home_m: 0.0,
            headwind_factor: 1.0,
        },
    )
    .map_err(|err| err.to_string())?;

    let mut uav_ids = HashSet::new();
    for uav in uavs {
        if !uav_ids.insert(uav.uav_id) {
            return Err(format!("duplicate uav_id {}", uav.uav_id));
        }
    }

    let mut sector_by_id = HashMap::new();
    for sector in sectors {
        finite_non_neg(sector.age_s, "age_s")?;
        finite_non_neg(sector.priority, "priority")?;
        if sector_by_id.insert(sector.sector_id, *sector).is_some() {
            return Err(format!("duplicate sector_id {}", sector.sector_id));
        }
    }

    let mut leg_m = HashMap::new();
    for leg in legs {
        if !uav_ids.contains(&leg.uav_id) {
            return Err(format!("unknown uav_id {}", leg.uav_id));
        }
        if !sector_by_id.contains_key(&leg.sector_id) {
            return Err(format!("unknown sector_id {}", leg.sector_id));
        }
        finite_non_neg(leg.distance_m, "distance_m")?;
        if leg_m
            .insert((leg.uav_id, leg.sector_id), leg.distance_m)
            .is_some()
        {
            return Err(format!("duplicate leg {} {}", leg.uav_id, leg.sector_id));
        }
    }

    let mut order: Vec<&FleetUav> = uavs.iter().collect();
    order.sort_by_key(|uav| uav.uav_id);
    let mut claimed = HashSet::new();
    let mut out = Vec::with_capacity(order.len());
    for uav in order {
        let gate = evaluate_patrol_battery(
            battery,
            &BatteryGateInput {
                current_soc: uav.current_soc,
                distance_home_m: uav.distance_home_m,
                headwind_factor: uav.headwind_factor,
            },
        )
        .map_err(|err| err.to_string())?;
        let (sector_id, score) = if gate.decision == PatrolBatteryDecision::ContinuePatrol {
            let mut candidates = Vec::new();
            for sector in sector_by_id.values() {
                if claimed.contains(&sector.sector_id) {
                    continue;
                }
                let Some(distance_m) = leg_m.get(&(uav.uav_id, sector.sector_id)) else {
                    continue;
                };
                candidates.push(SectorCandidate {
                    sector_id: sector.sector_id,
                    age_s: sector.age_s,
                    priority: sector.priority,
                    distance_m: *distance_m,
                });
            }
            match select_best(scorer, &candidates)? {
                Some(best) => {
                    claimed.insert(best.sector_id);
                    (Some(best.sector_id), Some(best.score))
                }
                None => (None, None),
            }
        } else {
            (None, None)
        };
        out.push(FleetAssignment {
            uav_id: uav.uav_id,
            decision: gate.decision,
            required_rth_soc: gate.required_rth_soc,
            margin_soc: gate.margin_soc,
            sector_id,
            score,
        });
    }
    Ok(out)
}
