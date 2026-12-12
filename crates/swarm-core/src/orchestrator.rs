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
    DuplicateTask(u32),
    DroneNotFound(u32),
    InvalidPhaseTransition,
    InvalidTelemetry,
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
        Self {
            config,
            drones: Vec::new(),
            tick_count: 0,
        }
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
        if self
            .drones
            .iter()
            .any(|d| d.id != drone_id && d.assigned_task == Some(task_id))
        {
            return Err(OrchestratorError::DuplicateTask(task_id));
        }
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
                && !matches!(
                    drone.phase,
                    MissionPhase::Idle | MissionPhase::Landed | MissionPhase::Emergency
                )
            {
                drone.phase = MissionPhase::Returning;
                drone.assigned_task = None;
            }
        }
        self.tick_count
    }

    /// Returns a slice of all registered drones.
    pub fn drones(&self) -> &[DroneNode] {
        &self.drones
    }

    fn drone_mut(&mut self, drone_id: u32) -> Result<&mut DroneNode, OrchestratorError> {
        self.drones
            .iter_mut()
            .find(|d| d.id == drone_id)
            .ok_or(OrchestratorError::DroneNotFound(drone_id))
    }

    /// Updates a registered drone's position and battery state of charge.
    pub fn update_telemetry(
        &mut self,
        drone_id: u32,
        position: Vec3,
        battery_soc: f64,
    ) -> Result<(), OrchestratorError> {
        if !position.x.is_finite()
            || !position.y.is_finite()
            || !position.z.is_finite()
            || !battery_soc.is_finite()
        {
            return Err(OrchestratorError::InvalidTelemetry);
        }
        let drone = self.drone_mut(drone_id)?;
        drone.position = position;
        drone.battery_soc = battery_soc.clamp(0.0, 1.0);
        Ok(())
    }

    /// Advances a drone to the next mission phase if the transition is valid.
    pub fn advance_phase(
        &mut self,
        drone_id: u32,
        next: MissionPhase,
    ) -> Result<(), OrchestratorError> {
        let drone = self.drone_mut(drone_id)?;
        if !Self::is_valid_transition(drone.phase, next) {
            return Err(OrchestratorError::InvalidPhaseTransition);
        }
        drone.phase = next;
        if matches!(
            next,
            MissionPhase::Landed | MissionPhase::Returning | MissionPhase::Emergency
        ) {
            drone.assigned_task = None;
        }
        Ok(())
    }

    /// Completes the active task on a flying drone and transitions it to Returning.
    pub fn complete_task(&mut self, drone_id: u32) -> Result<(), OrchestratorError> {
        let drone = self.drone_mut(drone_id)?;
        if drone.assigned_task.is_none()
            || matches!(drone.phase, MissionPhase::Idle | MissionPhase::Landed)
        {
            return Err(OrchestratorError::InvalidPhaseTransition);
        }
        drone.assigned_task = None;
        drone.phase = MissionPhase::Returning;
        Ok(())
    }

    /// Lands a flying or returning drone, clearing any active task so it becomes available.
    pub fn land(&mut self, drone_id: u32) -> Result<(), OrchestratorError> {
        let drone = self.drone_mut(drone_id)?;
        if matches!(drone.phase, MissionPhase::Idle | MissionPhase::Landed) {
            return Err(OrchestratorError::InvalidPhaseTransition);
        }
        drone.phase = MissionPhase::Landed;
        drone.assigned_task = None;
        Ok(())
    }

    fn is_valid_transition(from: MissionPhase, to: MissionPhase) -> bool {
        use MissionPhase::*;
        matches!(
            (from, to),
            (Idle, Takeoff | Emergency)
                | (Takeoff, EnRoute | Returning | Landed | Emergency)
                | (EnRoute, Executing | Returning | Emergency)
                | (Executing, Returning | Emergency)
                | (Returning, Landed | Emergency)
                | (Landed, Idle | Takeoff | Emergency)
                | (Emergency, Landed)
        )
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn register_and_assign_task_transitions_to_takeoff() {
        let mut orch = SwarmOrchestrator::new(OrchestratorConfig::default());
        orch.register_drone(1, Vec3::new(0.0, 0.0, 0.0)).unwrap();
        assert_eq!(
            orch.register_drone(1, Vec3::new(1.0, 0.0, 0.0)),
            Err(OrchestratorError::DuplicateDrone(1))
        );

        orch.assign_task(1, 42).unwrap();
        assert_eq!(orch.drones()[0].phase, MissionPhase::Takeoff);
        assert_eq!(orch.drones()[0].assigned_task, Some(42));
        assert_eq!(
            orch.assign_task(1, 99),
            Err(OrchestratorError::InvalidPhaseTransition)
        );
    }

    #[test]
    fn step_triggers_rtl_on_low_battery() {
        let mut orch = SwarmOrchestrator::new(OrchestratorConfig::default());
        orch.register_drone(7, Vec3::new(10.0, 20.0, 30.0)).unwrap();
        orch.assign_task(7, 100).unwrap();
        orch.drones[0].battery_soc = 0.15;

        let tick = orch.step();
        assert_eq!(tick, 1);
        assert_eq!(orch.drones()[0].phase, MissionPhase::Returning);
    }

    #[test]
    fn capacity_limit_is_enforced() {
        let cfg = OrchestratorConfig {
            max_drones: 1,
            low_battery_rtl: 0.2,
        };
        let mut orch = SwarmOrchestrator::new(cfg);
        orch.register_drone(1, Vec3::new(0.0, 0.0, 0.0)).unwrap();
        assert_eq!(
            orch.register_drone(2, Vec3::new(0.0, 0.0, 0.0)),
            Err(OrchestratorError::CapacityReached)
        );
    }

    #[test]
    fn step_does_not_trigger_rtl_for_idle_drones() {
        let cfg = OrchestratorConfig {
            max_drones: 4,
            low_battery_rtl: 1.0,
        };
        let mut orch = SwarmOrchestrator::new(cfg);
        orch.register_drone(1, Vec3::new(0.0, 0.0, 0.0)).unwrap();
        orch.register_drone(2, Vec3::new(1.0, 0.0, 0.0)).unwrap();
        orch.assign_task(2, 10).unwrap();

        orch.step();

        assert_eq!(orch.drones()[0].phase, MissionPhase::Idle);
        assert_eq!(orch.drones()[1].phase, MissionPhase::Returning);
        assert!(orch.assign_task(1, 99).is_ok());
    }

    #[test]
    fn telemetry_and_lifecycle_allow_rtl_and_reassignment() {
        let mut orch = SwarmOrchestrator::new(OrchestratorConfig::default());
        orch.register_drone(1, Vec3::new(0.0, 0.0, 0.0)).unwrap();
        orch.assign_task(1, 10).unwrap();
        orch.advance_phase(1, MissionPhase::EnRoute).unwrap();
        orch.advance_phase(1, MissionPhase::Executing).unwrap();
        orch.complete_task(1).unwrap();
        assert_eq!(orch.drones()[0].phase, MissionPhase::Returning);
        assert_eq!(orch.drones()[0].assigned_task, None);

        orch.land(1).unwrap();
        assert_eq!(orch.drones()[0].phase, MissionPhase::Landed);
        orch.assign_task(1, 11).unwrap();
        assert_eq!(orch.drones()[0].assigned_task, Some(11));

        let pos = Vec3::new(5.0, 6.0, 7.0);
        orch.update_telemetry(1, pos, 0.15).unwrap();
        assert_eq!(orch.drones()[0].position, pos);
        orch.step();
        assert_eq!(orch.drones()[0].phase, MissionPhase::Returning);
    }

    #[test]
    fn invalid_phase_transitions_are_rejected() {
        let mut orch = SwarmOrchestrator::new(OrchestratorConfig::default());
        orch.register_drone(1, Vec3::new(0.0, 0.0, 0.0)).unwrap();
        assert_eq!(
            orch.advance_phase(1, MissionPhase::Executing),
            Err(OrchestratorError::InvalidPhaseTransition)
        );
        assert_eq!(
            orch.complete_task(1),
            Err(OrchestratorError::InvalidPhaseTransition)
        );
        assert_eq!(orch.land(1), Err(OrchestratorError::InvalidPhaseTransition));
    }

    #[test]
    fn advance_phase_to_landed_clears_assigned_task() {
        let mut orch = SwarmOrchestrator::new(OrchestratorConfig::default());
        orch.register_drone(1, Vec3::new(0.0, 0.0, 0.0)).unwrap();
        orch.assign_task(1, 10).unwrap();
        orch.advance_phase(1, MissionPhase::Landed).unwrap();
        assert_eq!(orch.drones()[0].assigned_task, None);
        assert!(orch.assign_task(1, 11).is_ok());
    }

    #[test]
    fn non_finite_telemetry_is_rejected() {
        let mut orch = SwarmOrchestrator::new(OrchestratorConfig::default());
        orch.register_drone(1, Vec3::new(0.0, 0.0, 0.0)).unwrap();
        let cases = [
            (Vec3::new(f64::NAN, 0.0, 0.0), 0.5),
            (Vec3::new(0.0, f64::INFINITY, 0.0), 0.5),
            (Vec3::new(0.0, 0.0, f64::NEG_INFINITY), 0.5),
            (Vec3::new(1.0, 2.0, 3.0), f64::NAN),
            (Vec3::new(1.0, 2.0, 3.0), f64::INFINITY),
        ];
        for (pos, soc) in cases {
            assert!(orch.update_telemetry(1, pos, soc).is_err());
            assert_eq!(orch.drones()[0].position, Vec3::new(0.0, 0.0, 0.0));
            assert_eq!(orch.drones()[0].battery_soc, 1.0);
        }
    }

    #[test]
    fn duplicate_task_id_is_rejected() {
        let mut orch = SwarmOrchestrator::new(OrchestratorConfig::default());
        orch.register_drone(1, Vec3::new(0.0, 0.0, 0.0)).unwrap();
        orch.register_drone(2, Vec3::new(1.0, 0.0, 0.0)).unwrap();
        orch.assign_task(1, 42).unwrap();
        assert!(orch.assign_task(2, 42).is_err());
        assert_eq!(orch.drones()[1].assigned_task, None);
        assert_eq!(orch.drones()[1].phase, MissionPhase::Idle);
    }

    #[test]
    fn rtl_and_emergency_release_assigned_task() {
        let mut orch = SwarmOrchestrator::new(OrchestratorConfig::default());
        orch.register_drone(1, Vec3::new(0.0, 0.0, 0.0)).unwrap();
        orch.assign_task(1, 7).unwrap();
        orch.update_telemetry(1, Vec3::new(1.0, 0.0, 0.0), 0.1)
            .unwrap();
        orch.step();
        assert_eq!(orch.drones()[0].phase, MissionPhase::Returning);
        assert_eq!(orch.drones()[0].assigned_task, None);

        orch.land(1).unwrap();
        orch.assign_task(1, 8).unwrap();
        orch.advance_phase(1, MissionPhase::Emergency).unwrap();
        assert_eq!(orch.drones()[0].phase, MissionPhase::Emergency);
        assert_eq!(orch.drones()[0].assigned_task, None);
    }
}
