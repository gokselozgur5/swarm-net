//! Zero-dependency ROS2 bridge primitives for topic validation, QoS, and message mapping.

use crate::vec3::Vec3;

/// ROS2 DDS reliability policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Reliability {
    Reliable,
    BestEffort,
}

/// ROS2 DDS durability policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Durability {
    Volatile,
    TransientLocal,
}

/// ROS2 DDS history policy.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum HistoryPolicy {
    KeepLast(usize),
    KeepAll,
}

/// QoS profile for a ROS2 publisher or subscriber.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Ros2Qos {
    pub reliability: Reliability,
    pub durability: Durability,
    pub history: HistoryPolicy,
}

impl Default for Ros2Qos {
    fn default() -> Self {
        Self {
            reliability: Reliability::Reliable,
            durability: Durability::Volatile,
            history: HistoryPolicy::KeepLast(10),
        }
    }
}

/// Errors returned by ROS2 bridge operations.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum Ros2Error {
    EmptyTopic,
    InvalidTopicPrefix,
    InvalidTopicSegment,
}

/// Validates a ROS2 topic name (must start with `/` and contain non-empty segments).
pub fn validate_topic_name(topic: &str) -> Result<(), Ros2Error> {
    if topic.is_empty() {
        return Err(Ros2Error::EmptyTopic);
    }
    if !topic.starts_with('/') {
        return Err(Ros2Error::InvalidTopicPrefix);
    }
    let segments: Vec<&str> = topic[1..].split('/').collect();
    if segments.iter().any(|s| s.is_empty() || !s.chars().all(|c| c.is_ascii_alphanumeric() || c == '_')) {
        return Err(Ros2Error::InvalidTopicSegment);
    }
    Ok(())
}

/// Builds a namespaced ROS2 topic path for a drone node.
pub fn build_namespaced_topic(namespace: &str, topic: &str) -> Result<String, Ros2Error> {
    let clean_ns = namespace.trim_matches('/');
    let clean_topic = topic.trim_start_matches('/');
    let full = if clean_ns.is_empty() {
        format!("/{clean_topic}")
    } else {
        format!("/{clean_ns}/{clean_topic}")
    };
    validate_topic_name(&full)?;
    Ok(full)
}
