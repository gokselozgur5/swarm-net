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
    if topic[1..].split('/').any(|segment| {
        let mut bytes = segment.bytes();
        !matches!(bytes.next(), Some(b'a'..=b'z' | b'A'..=b'Z' | b'_'))
            || !bytes.all(|b| b.is_ascii_alphanumeric() || b == b'_')
    }) {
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

/// Standard ROS2 `std_msgs/msg/Header` representation.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Ros2Header {
    pub stamp_sec: i64,
    pub stamp_nanosec: u32,
    pub frame_id: String,
}

/// Mapped ROS2 message payload for swarm-net telemetry and control.
#[derive(Debug, Clone, PartialEq)]
pub enum Ros2Message {
    PoseStamped {
        header: Ros2Header,
        position: Vec3,
    },
    TwistStamped {
        header: Ros2Header,
        linear: Vec3,
        angular: Vec3,
    },
}

/// Stateful ROS2 topic bridge for a single namespaced drone node.
#[derive(Debug, Clone)]
pub struct Ros2Bridge {
    namespace: String,
    qos: Ros2Qos,
}

impl Ros2Bridge {
    /// Creates a new ROS2 bridge for the given namespace and QoS profile.
    pub fn new(namespace: impl Into<String>, qos: Ros2Qos) -> Self {
        Self {
            namespace: namespace.into(),
            qos,
        }
    }

    /// Returns the configured QoS profile.
    pub fn qos(&self) -> Ros2Qos {
        self.qos
    }

    /// Resolves a topic name under this bridge's namespace.
    pub fn resolve_topic(&self, topic: &str) -> Result<String, Ros2Error> {
        build_namespaced_topic(&self.namespace, topic)
    }

    /// Maps a swarm-net position into a ROS2 `PoseStamped` message.
    pub fn map_pose(&self, stamp_ns: u64, frame_id: &str, position: Vec3) -> Ros2Message {
        Ros2Message::PoseStamped {
            header: Ros2Header {
                stamp_sec: (stamp_ns / 1_000_000_000) as i64,
                stamp_nanosec: (stamp_ns % 1_000_000_000) as u32,
                frame_id: frame_id.to_string(),
            },
            position,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_validate_topic_name() {
        assert_eq!(validate_topic_name("/drone_1/pose"), Ok(()));
        assert_eq!(validate_topic_name(""), Err(Ros2Error::EmptyTopic));
        assert_eq!(
            validate_topic_name("drone_1/pose"),
            Err(Ros2Error::InvalidTopicPrefix)
        );
        assert_eq!(
            validate_topic_name("/drone_1//pose"),
            Err(Ros2Error::InvalidTopicSegment)
        );
    }

    #[test]
    fn digit_prefix_is_invalid_in_every_topic_segment() {
        let invalid = Err(Ros2Error::InvalidTopicSegment);
        for name in ["/7/log", "/sensor/2log", "/sensor/group/3"] {
            assert_eq!(validate_topic_name(name), invalid);
        }
        assert_eq!(validate_topic_name("/_7/sensor2/log_3"), Ok(()));
        assert_eq!(
            build_namespaced_topic("7", "log"),
            Err(Ros2Error::InvalidTopicSegment)
        );
        let bridge = Ros2Bridge::new("12", Ros2Qos::default());
        assert_eq!(
            bridge.resolve_topic("log"),
            Err(Ros2Error::InvalidTopicSegment)
        );
    }

    #[test]
    fn test_build_namespaced_topic() {
        assert_eq!(
            build_namespaced_topic("/uav_01/", "cmd_vel"),
            Ok("/uav_01/cmd_vel".to_string())
        );
        assert_eq!(
            build_namespaced_topic("", "global_pose"),
            Ok("/global_pose".to_string())
        );
    }

    #[test]
    fn test_ros2_bridge_map_pose() {
        let bridge = Ros2Bridge::new("drone_2", Ros2Qos::default());
        assert_eq!(
            bridge.resolve_topic("odom"),
            Ok("/drone_2/odom".to_string())
        );
        let msg = bridge.map_pose(2_500_000_000, "map", Vec3::new(1.0, 2.0, 3.0));
        assert_eq!(
            msg,
            Ros2Message::PoseStamped {
                header: Ros2Header {
                    stamp_sec: 2,
                    stamp_nanosec: 500_000_000,
                    frame_id: "map".to_string(),
                },
                position: Vec3::new(1.0, 2.0, 3.0),
            }
        );
    }
}
