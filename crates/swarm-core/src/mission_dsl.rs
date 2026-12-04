//! Declarative mission DSL parser and validator for swarm-net.

use std::fmt;

/// A single parsed mission command.
#[derive(Debug, Clone, PartialEq)]
pub enum MissionStep {
    /// Ascend to target altitude in meters.
    Takeoff { altitude_m: f64 },
    /// Fly to local NED/ENU coordinates at a given speed.
    Waypoint { x: f64, y: f64, z: f64, speed_mps: f64 },
    /// Hold position for a duration in seconds.
    Hover { duration_s: f64 },
    /// Descend and land at current position.
    Land,
    /// Return to launch coordinates.
    Rtl,
}

/// Errors produced during DSL parsing or validation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DslError {
    /// Line number (1-based) and reason for parse failure.
    ParseError { line: usize, message: String },
    /// Semantic validation failure across mission steps.
    ValidationError(String),
}

impl fmt::Display for DslError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::ParseError { line, message } => write!(f, "line {line}: {message}"),
            Self::ValidationError(msg) => write!(f, "validation error: {msg}"),
        }
    }
}

impl std::error::Error for DslError {}
