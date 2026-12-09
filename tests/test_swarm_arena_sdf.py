"""Regression tests for sim/worlds/swarm_arena.sdf PX4 sensor systems."""

import xml.etree.ElementTree as ET
from pathlib import Path

WORLD_PATH = Path(__file__).resolve().parents[1] / "sim" / "worlds" / "swarm_arena.sdf"

REQUIRED_PLUGINS = {
    ("gz-sim-physics-system", "gz::sim::systems::Physics"),
    ("gz-sim-user-commands-system", "gz::sim::systems::UserCommands"),
    ("gz-sim-scene-broadcaster-system", "gz::sim::systems::SceneBroadcaster"),
    ("gz-sim-contact-system", "gz::sim::systems::Contact"),
    ("gz-sim-imu-system", "gz::sim::systems::Imu"),
    ("gz-sim-air-pressure-system", "gz::sim::systems::AirPressure"),
    ("gz-sim-magnetometer-system", "gz::sim::systems::Magnetometer"),
    ("gz-sim-navsat-system", "gz::sim::systems::NavSat"),
    ("gz-sim-apply-link-wrench-system", "gz::sim::systems::ApplyLinkWrench"),
    ("gz-sim-sensors-system", "gz::sim::systems::Sensors"),
}


def _load_world() -> ET.Element:
    root = ET.parse(WORLD_PATH).getroot()
    world = root.find("world")
    assert world is not None, "SDF must define a <world> element"
    return world


def test_swarm_arena_declares_px4_sensor_systems():
    world = _load_world()
    plugins = {(p.attrib.get("filename"), p.attrib.get("name")) for p in world.findall("plugin")}
    missing = REQUIRED_PLUGINS - plugins
    assert not missing, f"Missing required Gazebo systems: {sorted(missing)}"

    sensors = next(
        p for p in world.findall("plugin") if p.attrib.get("name") == "gz::sim::systems::Sensors"
    )
    render_engine = sensors.find("render_engine")
    assert render_engine is not None and (render_engine.text or "").strip() == "ogre2"


def test_swarm_arena_defines_spherical_coordinates():
    world = _load_world()
    coords = world.find("spherical_coordinates")
    assert coords is not None, "World must define <spherical_coordinates> for NavSat"
    for tag in ("surface_model", "latitude_deg", "longitude_deg", "elevation"):
        elem = coords.find(tag)
        assert elem is not None and (elem.text or "").strip(), f"Missing <{tag}>"
