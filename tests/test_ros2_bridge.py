"""Unit tests for ROS 2 Jazzy QoS profile and Twist/PoseStamped adapters."""

import math
import pytest

from swarm_net.ros2_bridge import (
    DEFAULT_TELEMETRY_QOS,
    JazzyQoSProfile,
    QoSDurability,
    QoSReliability,
    pose_stamped_to_dict,
    twist_to_dict,
)


def test_jazzy_qos_profile_defaults_and_telemetry() -> None:
    default_profile = JazzyQoSProfile().to_dict()
    assert default_profile["distro"] == "jazzy"
    assert default_profile["reliability"] == "RELIABLE"
    assert default_profile["durability"] == "VOLATILE"
    assert default_profile["depth"] == 10

    telemetry = DEFAULT_TELEMETRY_QOS.to_dict()
    assert telemetry["reliability"] == QoSReliability.BEST_EFFORT.value
    assert telemetry["durability"] == QoSDurability.VOLATILE.value
    assert telemetry["depth"] == 5


def test_twist_to_dict() -> None:
    msg = twist_to_dict((1.0, -2.5, 0.0), (0.1, 0.2, -0.3))
    assert msg["linear"] == {"x": 1.0, "y": -2.5, "z": 0.0}
    assert msg["angular"] == {"x": 0.1, "y": 0.2, "z": -0.3}


def test_pose_stamped_to_dict() -> None:
    msg = pose_stamped_to_dict(
        frame_id="map",
        stamp_ns=2_500_000_000,
        position=(10.0, 20.0, 3.5),
        orientation=(0.0, 0.0, 0.707, 0.707),
    )
    assert msg["header"]["frame_id"] == "map"
    assert msg["header"]["stamp"] == {"sec": 2, "nanosec": 500_000_000}
    assert msg["pose"]["position"] == {"x": 10.0, "y": 20.0, "z": 3.5}
    assert msg["pose"]["orientation"]["w"] == 0.707


def test_ros2_bridge_rejects_invalid_inputs() -> None:
    with pytest.raises(ValueError, match="depth"):
        JazzyQoSProfile(depth=0)
    with pytest.raises(ValueError, match="finite"):
        twist_to_dict((math.nan, 0.0, 0.0), (0.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="stamp_ns"):
        pose_stamped_to_dict("map", -1, (0.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="frame_id"):
        pose_stamped_to_dict(" ", 0, (0.0, 0.0, 0.0))
    with pytest.raises(ValueError, match="finite"):
        pose_stamped_to_dict("map", 0, (math.inf, 0.0, 0.0))
