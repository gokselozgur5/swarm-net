//! Assigns battery-legal UAVs to unclaimed patrol sectors.

use crate::patrol_battery_gate::PatrolBatteryDecision;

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
