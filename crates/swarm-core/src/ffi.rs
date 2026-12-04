//! C ABI (`extern "C"`) FFI bindings for `swarm-core`.

use crate::auction::{assign_tasks, Bid};
use crate::orca::{orca_step, AgentState};
use crate::sim::{SimAgent, SimConfig, SimTask, SwarmSimulator};
use crate::vec3::Vec3;

/// C-compatible 3D vector.
#[repr(C)]
#[derive(Debug, Clone, Copy, Default)]
pub struct FfiVec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl From<FfiVec3> for Vec3 {
    fn from(v: FfiVec3) -> Self {
        Self::new(v.x, v.y, v.z)
    }
}

impl From<Vec3> for FfiVec3 {
    fn from(v: Vec3) -> Self {
        Self { x: v.x, y: v.y, z: v.z }
    }
}

/// C-compatible auction bid.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct FfiBid {
    pub agent_id: u32,
    pub task_id: u32,
    pub score: f64,
}

/// C-compatible task assignment output.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FfiTaskAssignment {
    pub agent_id: u32,
    pub task_id: u32,
}

/// C-compatible agent kinematic state for ORCA.
#[repr(C)]
#[derive(Debug, Clone, Copy)]
pub struct FfiAgentState {
    pub pos: FfiVec3,
    pub vel: FfiVec3,
    pub pref_vel: FfiVec3,
    pub radius: f64,
    pub max_speed: f64,
}

impl From<FfiAgentState> for AgentState {
    fn from(a: FfiAgentState) -> Self {
        Self {
            pos: a.pos.into(),
            vel: a.vel.into(),
            pref_vel: a.pref_vel.into(),
            radius: a.radius,
            max_speed: a.max_speed,
        }
    }
}

/// C-compatible per-step simulation metrics.
#[repr(C)]
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct FfiSimMetrics {
    pub step_index: usize,
    pub assignments: usize,
    pub dropped_packets: usize,
}

/// Opaque handle wrapping `SwarmSimulator`.
pub struct SwarmSimHandle(SwarmSimulator);
