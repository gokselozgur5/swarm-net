//! Swarm mission orchestrator for coordinating drone lifecycles and tasks.

use crate::battery::BatteryStatus;
use crate::vec3::Vec3;

/// High-level mission phase for a drone or swarm.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MissionPhase {
    Idle,
    Takeoff,
    EnRoute,
    Executing,
    Returning,
    Landed,
    Emergency,
}

/// Configuration for the swarm orchestrator.
#[derive(Debug, Clone, Copy)]
pub struct OrchestratorConfig {
    pub max_drones: usize,
    pub low_battery_rtl: f64,
}

impl Default for OrchestratorConfig {
    fn default() -> Self {
        Self {
            max_drones: 32,
            low_battery_rtl: 0.20,
        }
    }
}

/// Errors returned by orchestrator operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum OrchestratorError {
    CapacityReached,
    DuplicateDrone(u32),
    DroneNotFound(u32),
    InvalidPhaseTransition,
}

/// Tracked state of a single drone in the orchestrator.
#[derive(Debug, Clone)]
pub struct DroneNode {
    pub id: u32,
    pub position: Vec3,
    pub battery_soc: f64,
    pub phase: MissionPhase,
    pub assigned_task: Option<u32>,
}

impl DroneNode {
    /// Returns true if the drone is available for a new task.
    pub fn is_available(&self) -> bool {
        matches!(self.phase, MissionPhase::Idle | MissionPhase::Landed)
            && self.assigned_task.is_none()
    }

    /// Evaluates whether the drone should trigger return-to-launch.
    pub fn needs_rtl(&self, threshold: f64, battery_status: BatteryStatus) -> bool {
        self.battery_soc <= threshold || matches!(battery_status, BatteryStatus::Critical)
    }
}
