//! C ABI (`extern "C"`) FFI bindings for `swarm-core`.

#![deny(unsafe_op_in_unsafe_fn)]

use crate::auction::{assign_tasks, Bid};
use crate::jamming::JammingFilter;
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
        Self {
            x: v.x,
            y: v.y,
            z: v.z,
        }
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
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct FfiSimMetrics {
    pub step_index: usize,
    pub assignments: usize,
    pub dropped_packets: usize,
}

/// Opaque handle wrapping `SwarmSimulator`.
pub struct SwarmSimHandle(SwarmSimulator);

fn ffi_vec3_finite(v: FfiVec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

fn ffi_agent_finite(a: &FfiAgentState) -> bool {
    ffi_vec3_finite(a.pos)
        && ffi_vec3_finite(a.vel)
        && ffi_vec3_finite(a.pref_vel)
        && a.radius.is_finite()
        && a.max_speed.is_finite()
}

#[no_mangle]
pub unsafe extern "C" fn swarm_assign_tasks(
    bids_ptr: *const FfiBid,
    bids_len: usize,
    out_ptr: *mut FfiTaskAssignment,
    out_cap: usize,
) -> usize {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe {
        swarm_assign_tasks_body(bids_ptr, bids_len, out_ptr, out_cap)
    }))
    .unwrap_or(0)
}

/// Solve 1-to-1 task auction from C-allocated bid array into `out_ptr`.
///
/// # Safety
/// `bids_ptr` must be valid for `bids_len` reads and `out_ptr` for `out_cap` writes.
unsafe fn swarm_assign_tasks_body(
    bids_ptr: *const FfiBid,
    bids_len: usize,
    out_ptr: *mut FfiTaskAssignment,
    out_cap: usize,
) -> usize {
    if bids_ptr.is_null() || out_ptr.is_null() || bids_len == 0 || out_cap == 0 {
        return 0;
    }
    // SAFETY: Caller guarantees `bids_ptr` is valid for `bids_len` reads.
    let raw_bids = unsafe { std::slice::from_raw_parts(bids_ptr, bids_len) };
    if raw_bids.iter().any(|b| !b.score.is_finite()) {
        return 0;
    }
    let bids: Vec<Bid> = raw_bids
        .iter()
        .map(|b| Bid {
            agent_id: b.agent_id,
            task_id: b.task_id,
            score: b.score,
        })
        .collect();
    let solved = assign_tasks(&bids);
    let count = solved.len().min(out_cap);
    // SAFETY: Caller guarantees `out_ptr` is valid for `out_cap` writes, and `count <= out_cap`.
    let out = unsafe { std::slice::from_raw_parts_mut(out_ptr, count) };
    for (dst, src) in out.iter_mut().zip(solved.into_iter().take(count)) {
        *dst = FfiTaskAssignment {
            agent_id: src.agent_id,
            task_id: src.task_id,
        };
    }
    count
}

#[no_mangle]
pub unsafe extern "C" fn swarm_orca_step(
    agent: *const FfiAgentState,
    neighbors_ptr: *const FfiAgentState,
    neighbors_len: usize,
    horizon: f64,
) -> FfiVec3 {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe {
        swarm_orca_step_body(agent, neighbors_ptr, neighbors_len, horizon)
    }))
    .unwrap_or_default()
}

/// Compute ORCA collision-avoiding velocity for one agent.
///
/// # Safety
/// `agent` must be non-null; `neighbors_ptr` must be valid for `neighbors_len` reads if non-null.
unsafe fn swarm_orca_step_body(
    agent: *const FfiAgentState,
    neighbors_ptr: *const FfiAgentState,
    neighbors_len: usize,
    horizon: f64,
) -> FfiVec3 {
    if agent.is_null() {
        return FfiVec3::default();
    }
    // SAFETY: Caller guarantees `agent` is non-null.
    let raw_agent = unsafe { *agent };
    if !horizon.is_finite() || !ffi_agent_finite(&raw_agent) {
        return FfiVec3::default();
    }
    let a: AgentState = raw_agent.into();
    let neighbors: Vec<AgentState> = if neighbors_ptr.is_null() || neighbors_len == 0 {
        Vec::new()
    } else {
        // SAFETY: Caller guarantees a non-null `neighbors_ptr` is valid for `neighbors_len` reads.
        let raw = unsafe { std::slice::from_raw_parts(neighbors_ptr, neighbors_len) };
        if raw.iter().any(|n| !ffi_agent_finite(n)) {
            return FfiVec3::default();
        }
        raw.iter().map(|&n| n.into()).collect()
    };
    orca_step(&a, &neighbors, horizon).into()
}

#[no_mangle]
pub extern "C" fn swarm_sim_new(dt: f64, orca_horizon: f64) -> *mut SwarmSimHandle {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        swarm_sim_new_body(dt, orca_horizon)
    }))
    .unwrap_or(std::ptr::null_mut())
}

/// Create a new heap-allocated `SwarmSimHandle` with default config.
fn swarm_sim_new_body(dt: f64, orca_horizon: f64) -> *mut SwarmSimHandle {
    if !dt.is_finite() || !orca_horizon.is_finite() {
        return std::ptr::null_mut();
    }
    let mut cfg = SimConfig::default();
    if dt > 0.0 {
        cfg.dt = dt;
    }
    if orca_horizon > 0.0 {
        cfg.orca_horizon = orca_horizon;
    }
    let sim = SwarmSimulator::new(Vec::new(), Vec::new(), JammingFilter::default(), cfg);
    Box::into_raw(Box::new(SwarmSimHandle(sim)))
}

#[no_mangle]
pub unsafe extern "C" fn swarm_sim_free(handle: *mut SwarmSimHandle) {
    let _ = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe {
        swarm_sim_free_body(handle);
    }));
}

/// Free a `SwarmSimHandle` previously created by `swarm_sim_new`.
///
/// # Safety
/// `handle` must be null or a valid pointer returned by `swarm_sim_new`.
unsafe fn swarm_sim_free_body(handle: *mut SwarmSimHandle) {
    if !handle.is_null() {
        // SAFETY: Caller guarantees a non-null `handle` was returned by `swarm_sim_new`.
        drop(unsafe { Box::from_raw(handle) });
    }
}

#[no_mangle]
pub unsafe extern "C" fn swarm_sim_add_agent(
    handle: *mut SwarmSimHandle,
    id: u32,
    state: *const FfiAgentState,
) -> bool {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe {
        swarm_sim_add_agent_body(handle, id, state)
    }))
    .unwrap_or(false)
}

/// Add an agent to the simulator handle.
///
/// # Safety
/// `handle` must be a valid pointer returned by `swarm_sim_new` and `state` must be non-null.
unsafe fn swarm_sim_add_agent_body(
    handle: *mut SwarmSimHandle,
    id: u32,
    state: *const FfiAgentState,
) -> bool {
    if handle.is_null() || state.is_null() {
        return false;
    }
    // SAFETY: Caller guarantees `state` is valid for reads.
    let raw_state = unsafe { *state };
    if !ffi_agent_finite(&raw_state) {
        return false;
    }
    // SAFETY: Caller guarantees `handle` is valid for mutable access.
    let sim = unsafe { &mut (*handle).0 };
    if sim.agents.iter().any(|agent| agent.id == id) {
        return false;
    }
    let agent_state: AgentState = raw_state.into();
    sim.agents.push(SimAgent {
        id,
        state: agent_state,
    });
    true
}

#[no_mangle]
pub unsafe extern "C" fn swarm_sim_add_task(
    handle: *mut SwarmSimHandle,
    id: u32,
    pos: FfiVec3,
) -> bool {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe {
        swarm_sim_add_task_body(handle, id, pos)
    }))
    .unwrap_or(false)
}

/// Add a target task to the simulator handle.
///
/// # Safety
/// `handle` must be a valid pointer returned by `swarm_sim_new`.
unsafe fn swarm_sim_add_task_body(handle: *mut SwarmSimHandle, id: u32, pos: FfiVec3) -> bool {
    if handle.is_null() || !ffi_vec3_finite(pos) {
        return false;
    }
    // SAFETY: Caller guarantees `handle` is valid for mutable access.
    let sim = unsafe { &mut (*handle).0 };
    if sim.tasks.iter().any(|task| task.id == id) {
        return false;
    }
    sim.tasks.push(SimTask {
        id,
        pos: pos.into(),
    });
    true
}

#[no_mangle]
pub unsafe extern "C" fn swarm_sim_agent_positions(
    handle: *const SwarmSimHandle,
    out_ptr: *mut FfiVec3,
    out_cap: usize,
) -> usize {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe {
        swarm_sim_agent_positions_body(handle, out_ptr, out_cap)
    }))
    .unwrap_or(0)
}

/// Copy current agent positions into `out_ptr` (up to `out_cap`) and return the count written.
///
/// # Safety
/// `handle` must be a valid pointer returned by `swarm_sim_new` and `out_ptr` valid for `out_cap` writes.
unsafe fn swarm_sim_agent_positions_body(
    handle: *const SwarmSimHandle,
    out_ptr: *mut FfiVec3,
    out_cap: usize,
) -> usize {
    if handle.is_null() || out_ptr.is_null() || out_cap == 0 {
        return 0;
    }
    // SAFETY: Caller guarantees `handle` is valid for shared access.
    let sim = unsafe { &(*handle).0 };
    let count = sim.agents.len().min(out_cap);
    // SAFETY: Caller guarantees `out_ptr` is valid for `out_cap` writes and `count <= out_cap`.
    let out = unsafe { std::slice::from_raw_parts_mut(out_ptr, count) };
    for (dst, agent) in out.iter_mut().zip(sim.agents.iter().take(count)) {
        *dst = agent.state.pos.into();
    }
    count
}

#[no_mangle]
pub unsafe extern "C" fn swarm_sim_step(handle: *mut SwarmSimHandle) -> FfiSimMetrics {
    std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| unsafe {
        swarm_sim_step_body(handle)
    }))
    .unwrap_or_default()
}

/// Advance the simulator by one step and return metrics.
///
/// # Safety
/// `handle` must be a valid pointer returned by `swarm_sim_new`.
unsafe fn swarm_sim_step_body(handle: *mut SwarmSimHandle) -> FfiSimMetrics {
    if handle.is_null() {
        return FfiSimMetrics {
            step_index: 0,
            assignments: 0,
            dropped_packets: 0,
        };
    }
    // SAFETY: Caller guarantees `handle` is a valid pointer returned by `swarm_sim_new`.
    let m = unsafe { &mut (*handle).0 }.step();
    FfiSimMetrics {
        step_index: m.step_index,
        assignments: m.assignments,
        dropped_packets: m.dropped_packets,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn ffi_assign_tasks_solves_highest_bids() {
        let bids = [
            FfiBid {
                agent_id: 1,
                task_id: 10,
                score: 5.0,
            },
            FfiBid {
                agent_id: 1,
                task_id: 20,
                score: 9.0,
            },
            FfiBid {
                agent_id: 2,
                task_id: 20,
                score: 8.0,
            },
        ];
        let mut out = [FfiTaskAssignment {
            agent_id: 0,
            task_id: 0,
        }; 2];
        let count =
            unsafe { swarm_assign_tasks(bids.as_ptr(), bids.len(), out.as_mut_ptr(), out.len()) };
        assert_eq!(count, 1);
        assert_eq!(
            out[0],
            FfiTaskAssignment {
                agent_id: 1,
                task_id: 20
            }
        );
    }

    #[test]
    fn ffi_orca_step_deflects_head_on_neighbor() {
        let agent = FfiAgentState {
            pos: FfiVec3 {
                x: 0.0,
                y: 0.0,
                z: 0.0,
            },
            vel: FfiVec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            pref_vel: FfiVec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            radius: 0.5,
            max_speed: 2.0,
        };
        let neighbor = FfiAgentState {
            pos: FfiVec3 {
                x: 0.8,
                y: 0.0,
                z: 0.0,
            },
            vel: FfiVec3 {
                x: -1.0,
                y: 0.0,
                z: 0.0,
            },
            pref_vel: FfiVec3 {
                x: -1.0,
                y: 0.0,
                z: 0.0,
            },
            radius: 0.5,
            max_speed: 2.0,
        };
        let v = unsafe { swarm_orca_step(&agent, &neighbor, 1, 1.5) };
        assert!(v.x < 1.0);
    }

    #[test]
    fn ffi_sim_lifecycle_advances_steps() {
        let handle = swarm_sim_new(0.1, 1.5);
        assert!(!handle.is_null());
        let m1 = unsafe { swarm_sim_step(handle) };
        let m2 = unsafe { swarm_sim_step(handle) };
        assert_eq!(m1.step_index, 1);
        assert_eq!(m2.step_index, 2);
        unsafe { swarm_sim_free(handle) };
    }

    #[test]
    fn ffi_sim_populates_steps_and_reads_positions() {
        let handle = swarm_sim_new(0.1, 1.5);
        let agent = FfiAgentState {
            pos: FfiVec3::default(),
            vel: FfiVec3::default(),
            pref_vel: FfiVec3::default(),
            radius: 0.5,
            max_speed: 2.0,
        };
        let task = FfiVec3 {
            x: 10.0,
            y: 0.0,
            z: 0.0,
        };
        assert!(unsafe { swarm_sim_add_agent(handle, 1, &agent) });
        assert!(unsafe { swarm_sim_add_task(handle, 100, task) });
        let mut last = FfiSimMetrics {
            step_index: 0,
            assignments: 0,
            dropped_packets: 0,
        };
        for _ in 0..3 {
            last = unsafe { swarm_sim_step(handle) };
            assert_eq!(last.assignments, 1);
        }
        assert_eq!(last.step_index, 3);
        let mut out = [FfiVec3::default(); 2];
        let count = unsafe { swarm_sim_agent_positions(handle, out.as_mut_ptr(), out.len()) };
        assert_eq!(count, 1);
        assert!(out[0].x > 0.0);
        unsafe { swarm_sim_free(handle) };
    }

    #[test]
    fn ffi_rejects_non_finite_inputs() {
        assert!(swarm_sim_new(f64::INFINITY, 1.5).is_null());
        assert!(swarm_sim_new(0.1, f64::NAN).is_null());
        let handle = swarm_sim_new(0.1, 1.5);
        let nan_agent = FfiAgentState {
            pos: FfiVec3 {
                x: f64::NAN,
                y: 0.0,
                z: 0.0,
            },
            vel: FfiVec3::default(),
            pref_vel: FfiVec3::default(),
            radius: 0.5,
            max_speed: 2.0,
        };
        assert!(!unsafe { swarm_sim_add_agent(handle, 1, &nan_agent) });
        assert!(!unsafe {
            swarm_sim_add_task(
                handle,
                1,
                FfiVec3 {
                    x: f64::INFINITY,
                    y: 0.0,
                    z: 0.0,
                },
            )
        });
        unsafe { swarm_sim_free(handle) };
    }

    #[test]
    fn ffi_rejects_non_finite_solver_inputs() {
        let bids = [
            FfiBid {
                agent_id: 1,
                task_id: 10,
                score: 5.0,
            },
            FfiBid {
                agent_id: 2,
                task_id: 20,
                score: f64::NAN,
            },
        ];
        let mut out = [FfiTaskAssignment {
            agent_id: 0,
            task_id: 0,
        }; 2];
        let count =
            unsafe { swarm_assign_tasks(bids.as_ptr(), bids.len(), out.as_mut_ptr(), out.len()) };
        assert_eq!(count, 0);
        let agent = FfiAgentState {
            pos: FfiVec3::default(),
            vel: FfiVec3::default(),
            pref_vel: FfiVec3 {
                x: 1.0,
                y: 0.0,
                z: 0.0,
            },
            radius: 0.5,
            max_speed: 2.0,
        };
        let v = unsafe { swarm_orca_step(&agent, std::ptr::null(), 0, f64::INFINITY) };
        assert_eq!((v.x, v.y, v.z), (0.0, 0.0, 0.0));
    }
}
