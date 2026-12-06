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

/// In-memory Zenoh QoS topic router for deterministic simulation and bus dispatch.
#[derive(Debug, Default)]
pub struct ZenohTopicRouter {
    routes: HashMap<String, ZenohQos>,
    queues: HashMap<String, Vec<Vec<u8>>>,
}

impl ZenohTopicRouter {
    /// Creates an empty topic router.
    pub fn new() -> Self {
        Self::default()
    }

    /// Registers a key expression with a QoS profile.
    pub fn register(&mut self, keyexpr: &str, qos: ZenohQos) -> Result<(), ZenohError> {
        validate_keyexpr(keyexpr)?;
        self.routes.insert(keyexpr.to_string(), qos);
        self.queues.entry(keyexpr.to_string()).or_default();
        Ok(())
    }

    /// Returns the QoS profile registered for a key expression.
    pub fn qos_for(&self, keyexpr: &str) -> Option<ZenohQos> {
        self.routes.get(keyexpr).copied()
    }

    /// Publishes a payload to a registered topic.
    pub fn publish(&mut self, keyexpr: &str, payload: Vec<u8>) -> Result<(), ZenohError> {
        validate_keyexpr(keyexpr)?;
        let queue = self
            .queues
            .get_mut(keyexpr)
            .ok_or_else(|| ZenohError::RouteNotFound(keyexpr.to_string()))?;
        queue.push(payload);
        Ok(())
    }

    /// Drains all queued payloads for a registered topic.
    pub fn drain_topic(&mut self, keyexpr: &str) -> Result<Vec<Vec<u8>>, ZenohError> {
        let queue = self
            .queues
            .get_mut(keyexpr)
            .ok_or_else(|| ZenohError::RouteNotFound(keyexpr.to_string()))?;
        Ok(std::mem::take(queue))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn keyexpr_validation_rejects_empty_and_bad_wildcards() {
        assert_eq!(validate_keyexpr(""), Err(ZenohError::EmptyKeyExpr));
        assert!(matches!(
            validate_keyexpr("swarm//telemetry"),
            Err(ZenohError::InvalidWildcard(_))
        ));
        assert!(matches!(
            validate_keyexpr("swarm/a*b/pos"),
            Err(ZenohError::InvalidWildcard(_))
        ));
        assert!(validate_keyexpr("swarm/*/pos").is_ok());
        assert!(validate_keyexpr("swarm/**").is_ok());
    }

    #[test]
    fn build_topic_key_formats_canonical_path() {
        let key = build_topic_key("alpha", "uav-01", "pose").unwrap();
        assert_eq!(key, "swarm/alpha/uav-01/pose");
    }

    #[test]
    fn router_registers_publishes_and_drains_with_qos() {
        let mut router = ZenohTopicRouter::new();
        let qos = ZenohQos {
            congestion: CongestionControl::Block,
            priority: Priority::RealTime,
            express: true,
        };
        router.register("swarm/alpha/uav-01/cmd", qos).unwrap();
        assert_eq!(router.qos_for("swarm/alpha/uav-01/cmd"), Some(qos));
        router
            .publish("swarm/alpha/uav-01/cmd", vec![1, 2, 3])
            .unwrap();
        let drained = router.drain_topic("swarm/alpha/uav-01/cmd").unwrap();
        assert_eq!(drained, vec![vec![1, 2, 3]]);
        assert!(router
            .drain_topic("swarm/alpha/uav-01/cmd")
            .unwrap()
            .is_empty());
    }

    #[test]
    fn publish_unregistered_topic_returns_route_not_found() {
        let mut router = ZenohTopicRouter::new();
        let err = router.publish("swarm/alpha/missing", vec![9]).unwrap_err();
        assert_eq!(
            err,
            ZenohError::RouteNotFound("swarm/alpha/missing".to_string())
        );
    }
}
