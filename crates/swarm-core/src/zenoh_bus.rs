//! Zenoh keyexpr validation and QoS topic router abstraction.

use std::collections::HashMap;
use std::fmt;

/// Congestion control policy for Zenoh publications.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CongestionControl {
    Block,
    Drop,
}

/// Message priority level for Zenoh QoS routing.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
pub enum Priority {
    Background = 0,
    Normal = 1,
    High = 2,
    RealTime = 3,
}

/// Quality-of-service profile attached to a Zenoh topic.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ZenohQos {
    pub congestion: CongestionControl,
    pub priority: Priority,
    pub express: bool,
}

impl Default for ZenohQos {
    fn default() -> Self {
        Self {
            congestion: CongestionControl::Drop,
            priority: Priority::Normal,
            express: false,
        }
    }
}

/// Errors produced by Zenoh keyexpr validation and topic routing.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum ZenohError {
    EmptyKeyExpr,
    InvalidWildcard(String),
    RouteNotFound(String),
}

impl fmt::Display for ZenohError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::EmptyKeyExpr => write!(f, "keyexpr must not be empty"),
            Self::InvalidWildcard(k) => write!(f, "invalid keyexpr wildcard: {k}"),
            Self::RouteNotFound(k) => write!(f, "no route registered for: {k}"),
        }
    }
}

impl std::error::Error for ZenohError {}

/// Validates a Zenoh key expression against empty segments and malformed wildcards.
pub fn validate_keyexpr(keyexpr: &str) -> Result<(), ZenohError> {
    if keyexpr.is_empty() {
        return Err(ZenohError::EmptyKeyExpr);
    }
    for seg in keyexpr.split('/') {
        if seg.is_empty() {
            return Err(ZenohError::InvalidWildcard(keyexpr.to_string()));
        }
        if seg.contains('*') && seg != "*" && seg != "**" {
            return Err(ZenohError::InvalidWildcard(keyexpr.to_string()));
        }
    }
    Ok(())
}

/// Builds a canonical `swarm/<domain>/<agent_id>/<topic>` key expression.
pub fn build_topic_key(domain: &str, agent_id: &str, topic: &str) -> Result<String, ZenohError> {
    let key = format!("swarm/{domain}/{agent_id}/{topic}");
    validate_keyexpr(&key)?;
    Ok(key)
}
