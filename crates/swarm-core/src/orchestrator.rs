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

/// Central coordinator for swarm drone states and mission lifecycle.
#[derive(Debug, Clone)]
pub struct SwarmOrchestrator {
    config: OrchestratorConfig,
    drones: Vec<DroneNode>,
    tick_count: u64,
}

impl SwarmOrchestrator {
    /// Creates a new orchestrator with the given configuration.
    pub fn new(config: OrchestratorConfig) -> Self {
        Self { config, drones: Vec::new(), tick_count: 0 }
    }

    /// Registers a new drone at the given initial position.
    pub fn register_drone(&mut self, id: u32, position: Vec3) -> Result<(), OrchestratorError> {
        if self.drones.len() >= self.config.max_drones {
            return Err(OrchestratorError::CapacityReached);
        }
        if self.drones.iter().any(|d| d.id == id) {
            return Err(OrchestratorError::DuplicateDrone(id));
        }
        self.drones.push(DroneNode {
            id,
            position,
            battery_soc: 1.0,
            phase: MissionPhase::Idle,
            assigned_task: None,
        });
        Ok(())
    }

    /// Assigns a task to an available drone and transitions it to Takeoff.
    pub fn assign_task(&mut self, drone_id: u32, task_id: u32) -> Result<(), OrchestratorError> {
        let drone = self
            .drones
            .iter_mut()
            .find(|d| d.id == drone_id)
            .ok_or(OrchestratorError::DroneNotFound(drone_id))?;
        if !drone.is_available() {
            return Err(OrchestratorError::InvalidPhaseTransition);
        }
        drone.assigned_task = Some(task_id);
        drone.phase = MissionPhase::Takeoff;
        Ok(())
    }

    /// Advances the orchestrator tick and enforces low-battery RTL transitions.
    pub fn step(&mut self) -> u64 {
        self.tick_count += 1;
        let threshold = self.config.low_battery_rtl;
        for drone in &mut self.drones {
            let status = if drone.battery_soc <= threshold {
                BatteryStatus::Critical
            } else {
                BatteryStatus::Nominal
            };
            if drone.needs_rtl(threshold, status)
                && !matches!(drone.phase, MissionPhase::Landed | MissionPhase::Emergency)
            {
                drone.phase = MissionPhase::Returning;
            }
        }
        self.tick_count
    }

    /// Returns a slice of all registered drones.
    pub fn drones(&self) -> &[DroneNode] {
        &self.drones
    }
}
