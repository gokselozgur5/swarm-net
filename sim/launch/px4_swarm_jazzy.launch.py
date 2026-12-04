"""ROS 2 Jazzy launch scaffold for Gazebo, PX4 multi-vehicle, Micro-XRCE-DDS, and Zenoh."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _build_core_processes(world_path: str, dds_port: str, zenoh_port: str) -> list:
    """Create Gazebo Harmonic, Micro-XRCE-DDS Agent, and Zenoh bridge processes."""
    gazebo = ExecuteProcess(
        cmd=["gz", "sim", "-r", world_path],
        output="screen",
    )
    uxrce_agent = ExecuteProcess(
        cmd=["MicroXRCEAgent", "udp4", "-p", dds_port],
        output="screen",
    )
    zenoh_bridge = ExecuteProcess(
        cmd=["zenoh-bridge-ros2dds", "-l", f"tcp/0.0.0.0:{zenoh_port}"],
        output="screen",
    )
    return [gazebo, uxrce_agent, zenoh_bridge]
