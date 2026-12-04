//! High-performance core primitives for swarm-net.

pub mod auction;
pub mod orca;
pub mod telemetry;
pub mod vec3;

pub use auction::{assign_tasks, Bid, TaskAssignment};
pub use orca::{orca_step, AgentState};
pub use telemetry::{FailoverEvent, FailoverReason, TelemetryRecorder, TelemetrySnapshot};
pub use vec3::Vec3;
