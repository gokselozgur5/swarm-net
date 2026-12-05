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
