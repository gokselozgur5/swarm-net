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

/// Solve 1-to-1 task auction from C-allocated bid array into `out_ptr`.
///
/// # Safety
/// `bids_ptr` must be valid for `bids_len` reads and `out_ptr` for `out_cap` writes.
#[no_mangle]
pub unsafe extern "C" fn swarm_assign_tasks(
    bids_ptr: *const FfiBid,
    bids_len: usize,
    out_ptr: *mut FfiTaskAssignment,
    out_cap: usize,
) -> usize {
    if bids_ptr.is_null() || out_ptr.is_null() || bids_len == 0 || out_cap == 0 {
        return 0;
    }
    let raw_bids = std::slice::from_raw_parts(bids_ptr, bids_len);
    let bids: Vec<Bid> = raw_bids
        .iter()
        .map(|b| Bid { agent_id: b.agent_id, task_id: b.task_id, score: b.score })
        .collect();
    let solved = assign_tasks(&bids);
    let count = solved.len().min(out_cap);
    let out = std::slice::from_raw_parts_mut(out_ptr, count);
    for (dst, src) in out.iter_mut().zip(solved.into_iter().take(count)) {
        *dst = FfiTaskAssignment { agent_id: src.agent_id, task_id: src.task_id };
    }
    count
}

/// Compute ORCA collision-avoiding velocity for one agent.
///
/// # Safety
/// `agent` must be non-null; `neighbors_ptr` must be valid for `neighbors_len` reads if non-null.
#[no_mangle]
pub unsafe extern "C" fn swarm_orca_step(
    agent: *const FfiAgentState,
    neighbors_ptr: *const FfiAgentState,
    neighbors_len: usize,
    horizon: f64,
) -> FfiVec3 {
    if agent.is_null() {
        return FfiVec3::default();
    }
    let a: AgentState = (*agent).into();
    let neighbors: Vec<AgentState> = if neighbors_ptr.is_null() || neighbors_len == 0 {
        Vec::new()
    } else {
        std::slice::from_raw_parts(neighbors_ptr, neighbors_len)
            .iter()
            .map(|&n| n.into())
            .collect()
    };
    orca_step(&a, &neighbors, horizon).into()
}

/// Create a new heap-allocated `SwarmSimHandle` with default config.
#[no_mangle]
pub extern "C" fn swarm_sim_new(dt: f64, orca_horizon: f64) -> *mut SwarmSimHandle {
    let mut cfg = SimConfig::default();
    if dt > 0.0 {
        cfg.dt = dt;
    }
    if orca_horizon > 0.0 {
        cfg.orca_horizon = orca_horizon;
    }
    let sim = SwarmSimulator::new(cfg, Vec::new(), Vec::new());
    Box::into_raw(Box::new(SwarmSimHandle(sim)))
}

/// Free a `SwarmSimHandle` previously created by `swarm_sim_new`.
///
/// # Safety
/// `handle` must be null or a valid pointer returned by `swarm_sim_new`.
#[no_mangle]
pub unsafe extern "C" fn swarm_sim_free(handle: *mut SwarmSimHandle) {
    if !handle.is_null() {
        drop(Box::from_raw(handle));
    }
}

/// Advance the simulator by one step and return metrics.
///
/// # Safety
/// `handle` must be a valid pointer returned by `swarm_sim_new`.
#[no_mangle]
pub unsafe extern "C" fn swarm_sim_step(handle: *mut SwarmSimHandle) -> FfiSimMetrics {
    if handle.is_null() {
        return FfiSimMetrics { step_index: 0, assignments: 0, dropped_packets: 0 };
    }
    let m = (*handle).0.step();
    FfiSimMetrics {
        step_index: m.step_index,
        assignments: m.assignments,
        dropped_packets: m.dropped_packets,
    }
}
