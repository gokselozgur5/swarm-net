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

#[cfg(test)]
mod tests {
    use super::*;
    use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
    use crate::patrol_sector_scorer::SectorScorerConfig;

    fn battery() -> BatteryGateConfig {
        BatteryGateConfig {
            min_reserve_soc: 0.20,
            emergency_soc: 0.10,
            soc_per_meter: 0.001,
        }
    }

    fn scorer() -> SectorScorerConfig {
        SectorScorerConfig {
            staleness_weight: 2.0,
            priority_weight: 10.0,
            distance_penalty: 0.5,
        }
    }

    fn uav(id: u32, soc: f64, home: f64) -> FleetUav {
        FleetUav {
            uav_id: id,
            current_soc: soc,
            distance_home_m: home,
            headwind_factor: 1.0,
        }
    }

    fn sector(sector_id: u32, age_s: f64, priority: f64) -> PatrolSector {
        PatrolSector {
            sector_id,
            age_s,
            priority,
        }
    }

    fn leg(uav_id: u32, sector_id: u32, distance_m: f64) -> UavSectorLeg {
        UavSectorLeg {
            uav_id,
            sector_id,
            distance_m,
        }
    }

    fn near(value: f64, expected: f64) {
        assert!((value - expected).abs() < 1e-12);
    }

    #[test]
    fn test_rejects_bad_config_duplicates_and_unknown_leg() {
        let bad = SectorScorerConfig {
            staleness_weight: -1.0,
            priority_weight: 1.0,
            distance_penalty: 0.0,
        };
        let (b, s) = (battery(), scorer());
        assert!(dispatch_patrol_fleet(&b, &bad, &[], &[], &[]).is_err());
        let dup_uav = [uav(1, 0.8, 100.0), uav(1, 0.8, 100.0)];
        assert!(dispatch_patrol_fleet(&b, &s, &dup_uav, &[], &[]).is_err());
        let dup_sector = [sector(10, 1.0, 1.0), sector(10, 1.0, 1.0)];
        let one = [uav(1, 0.8, 100.0)];
        assert!(dispatch_patrol_fleet(&b, &s, &one, &dup_sector, &[]).is_err());
        let known = [sector(10, 1.0, 1.0)];
        let unknown = [leg(1, 99, 1.0)];
        assert!(dispatch_patrol_fleet(&b, &s, &one, &known, &unknown).is_err());
        assert!(dispatch_patrol_fleet(&b, &s, &[], &[], &[])
            .unwrap()
            .is_empty());
    }

    #[test]
    fn test_mixed_fleet_assigns_in_uav_id_order() {
        let uavs = [
            uav(4, 0.90, 50.0),
            uav(1, 0.80, 100.0),
            uav(2, 0.35, 200.0),
            uav(3, 0.09, 10.0),
        ];
        let sectors = [sector(10, 30.0, 5.0), sector(20, 5.0, 1.0)];
        let legs = [
            leg(1, 10, 50.0),
            leg(1, 20, 10.0),
            leg(4, 10, 10.0),
            leg(4, 20, 10.0),
        ];
        let out = dispatch_patrol_fleet(&battery(), &scorer(), &uavs, &sectors, &legs).unwrap();
        assert_eq!(out.len(), 4);
        assert_eq!(out[0].uav_id, 1);
        assert_eq!(out[0].decision, PatrolBatteryDecision::ContinuePatrol);
        near(out[0].required_rth_soc, 0.1);
        near(out[0].margin_soc, 0.5);
        assert_eq!(out[0].sector_id, Some(10));
        assert_eq!(out[0].score, Some(85.0));
        assert_eq!(out[1].uav_id, 2);
        assert_eq!(out[1].decision, PatrolBatteryDecision::ReturnToCharge);
        near(out[1].required_rth_soc, 0.2);
        near(out[1].margin_soc, -0.05);
        assert_eq!(out[1].sector_id, None);
        assert_eq!(out[1].score, None);
        assert_eq!(out[2].uav_id, 3);
        assert_eq!(out[2].decision, PatrolBatteryDecision::EmergencyLand);
        near(out[2].required_rth_soc, 0.01);
        near(out[2].margin_soc, -0.12);
        assert_eq!(out[2].sector_id, None);
        assert_eq!(out[2].score, None);
        assert_eq!(out[3].uav_id, 4);
        assert_eq!(out[3].decision, PatrolBatteryDecision::ContinuePatrol);
        near(out[3].required_rth_soc, 0.05);
        near(out[3].margin_soc, 0.65);
        assert_eq!(out[3].sector_id, Some(20));
        assert_eq!(out[3].score, Some(15.0));
    }

    #[test]
    fn test_score_tie_picks_smaller_sector_id() {
        let sectors = [sector(7, 10.0, 2.0), sector(3, 10.0, 2.0)];
        let legs = [leg(1, 7, 4.0), leg(1, 3, 4.0)];
        let one = [uav(1, 0.80, 100.0)];
        let out = dispatch_patrol_fleet(&battery(), &scorer(), &one, &sectors, &legs).unwrap();
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].decision, PatrolBatteryDecision::ContinuePatrol);
        assert_eq!(out[0].sector_id, Some(3));
        assert_eq!(out[0].score, Some(38.0));
    }

    #[test]
    fn test_continue_with_no_sectors_stays_unassigned() {
        let one = [uav(1, 0.80, 100.0)];
        let out = dispatch_patrol_fleet(&battery(), &scorer(), &one, &[], &[]).unwrap();
        assert_eq!(out.len(), 1);
        assert_eq!(out[0].decision, PatrolBatteryDecision::ContinuePatrol);
        assert_eq!(out[0].sector_id, None);
        assert_eq!(out[0].score, None);
        near(out[0].margin_soc, 0.5);
    }
}
