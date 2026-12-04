//! High-performance core primitives for swarm-net.

pub mod auction;
pub mod avoidance;
pub mod cot;
pub mod formation;
pub mod jamming;
pub mod orca;
pub mod telemetry;
pub mod vec3;

pub use auction::{assign_tasks, Bid, TaskAssignment};
pub use avoidance::{pairwise_repulsion, separation_vector, AvoidanceConfig};
pub use cot::{CotEvent, CotPoint};
pub use formation::{generate_formation, FormationKind};
pub use jamming::{deterministic_roll, is_packet_dropped, JamZone, JammingFilter};
pub use orca::{orca_step, AgentState};
pub use telemetry::{FailoverEvent, FailoverReason, TelemetryRecorder, TelemetrySnapshot};
pub use vec3::Vec3;
