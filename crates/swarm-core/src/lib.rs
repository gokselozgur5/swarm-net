//! High-performance core primitives for swarm-net.

pub mod auction;
pub mod orca;
pub mod vec3;

pub use auction::{assign_tasks, Bid, TaskAssignment};
pub use orca::{orca_step, AgentState};
pub use vec3::Vec3;
