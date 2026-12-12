"""ROS 2 Jazzy launch scaffold for Gazebo, PX4 multi-vehicle, Micro-XRCE-DDS, and Zenoh."""

from pathlib import Path

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessStart
from launch.substitutions import LaunchConfiguration


def _build_core_processes(world_path: str, dds_port: str, zenoh_port: str, zenoh_host: str) -> list:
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
        cmd=["zenoh-bridge-ros2dds", "-l", f"tcp/{zenoh_host}:{zenoh_port}"],
        output="screen",
    )
    return [gazebo, uxrce_agent, zenoh_bridge]


def _px4_process(idx: int, dds_port: str, world_name: str) -> ExecuteProcess:
    """One PX4 SITL instance that joins an already named Gazebo world."""
    return ExecuteProcess(
        cmd=["px4", "-i", str(idx), "-d"],
        additional_env={
            "PX4_SYS_AUTOSTART": "4001",
            "PX4_GZ_MODEL_POSE": f"{idx * 2.0},0,0.2,0,0,0",
            "PX4_UXRCE_DDS_NS": f"px4_{idx}",
            "PX4_UXRCE_DDS_PORT": dds_port,
            "PX4_GZ_STANDALONE": "1",
            "PX4_GZ_WORLD": world_name,
        },
        output="screen",
    )


def _spawn_px4_swarm(context) -> list:
    """Start Gazebo, then spawn N PX4 instances once that process is up."""
    num_drones = int(LaunchConfiguration("num_drones").perform(context))
    world_path = LaunchConfiguration("world").perform(context)
    dds_port = LaunchConfiguration("dds_port").perform(context)
    zenoh_port = LaunchConfiguration("zenoh_port").perform(context)
    zenoh_host = LaunchConfiguration("zenoh_host").perform(context)
    gazebo, uxrce_agent, zenoh_bridge = _build_core_processes(
        world_path, dds_port, zenoh_port, zenoh_host
    )
    world_name = Path(world_path).stem
    px4 = [_px4_process(idx, dds_port, world_name) for idx in range(num_drones)]
    after_gazebo = RegisterEventHandler(
        OnProcessStart(target_action=gazebo, on_start=px4)
    )
    return [gazebo, uxrce_agent, zenoh_bridge, after_gazebo]


def generate_launch_description() -> LaunchDescription:
    """Build the ROS 2 Jazzy multi-vehicle PX4 swarm launch description."""
    default_world = str(Path(__file__).resolve().parents[1] / "worlds" / "swarm_arena.sdf")
    return LaunchDescription([
        DeclareLaunchArgument("num_drones", default_value="4"),
        DeclareLaunchArgument("world", default_value=default_world),
        DeclareLaunchArgument("dds_port", default_value="8888"),
        DeclareLaunchArgument("zenoh_host", default_value="127.0.0.1"),
        DeclareLaunchArgument("zenoh_port", default_value="7447"),
        OpaqueFunction(function=_spawn_px4_swarm),
    ])
