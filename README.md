# swarm-net

Decentralized autonomous drone swarm simulation and mesh coordination engine for ROS 2 and PX4.

![Swarm-Net Demo](assets/foxglove-live.gif)

## Live Demo

Run the interactive swarm simulation demo using either the Rust core CLI or the Python package CLI.

```bash
cargo run --manifest-path crates/swarm-core/Cargo.toml --bin swarm_cli -- demo
```

```bash
python3 -m swarm_net.cli demo
```

## Technology Stack

- **Flight & Physics Simulation:** PX4 SITL (Multi-Vehicle) + Gazebo
- **Middleware & Networking:** ROS 2 Jazzy + Micro-XRCE-DDS (`uXRCE-DDS`) + Zenoh (`rmw_zenoh_cpp`) peer-to-peer Mesh/Gossip layer
- **Swarm Engine:** Python 3.11+ package (`swarm_net/`) for simulation/prototyping and Rust core (`crates/swarm-core/`) for high-performance coordination; C++ is used only in ROS 2/PX4 middleware dependencies (`rmw_zenoh_cpp`, `uXRCE-DDS`)
- **Tactical Telemetry:** CoT / ATAK integration

## Virtual Environment & Scenarios

- **Area Search & Target Lock:** Distributed sector sweep with decentralized auction assignment and target lock handoff.
- **Jamming & Loss Failover:** Dynamic link degradation, packet-loss injection, and automatic task reassignment when nodes drop or lose connectivity.
- **Dynamic Formation:** Real-time formation adaptation and collision-free trajectory updates across multi-vehicle topologies.

## Architecture

- `swarm_net/`: Python 3.11+ simulation and prototyping package (`models.py`, `mesh.py`, `coordinator.py`, `sim.py`, `audit_log.py`).
- `crates/swarm-core/`: Rust core workspace for high-performance swarm coordination and CLI (`swarm_cli`).
- **Audit Log Note:** Python and Rust `audit_log` implementations do not share a common wire or storage format yet.

## Quickstart

Install test dependencies (`pytest`, `numpy`, `pytest-asyncio`) and run the test suite:

```bash
pip install pytest numpy pytest-asyncio
python -m pytest -q
```

## Roadmap

1. **Core Simulation (Current):** Decentralized auction/consensus engine, mesh jamming/packet-loss model, and multi-step virtual runner.
2. **Collision Avoidance & Formation:** ORCA/Boids local avoidance and dynamic formation controller.
3. **ROS 2 & PX4 SITL Bridge:** Micro-XRCE-DDS (`uXRCE-DDS`) PX4 topic bindings, Zenoh (`rmw_zenoh_cpp`) inter-agent routing, and multi-vehicle Gazebo SITL integration on ROS 2 Jazzy.
4. **CoT / ATAK Telemetry:** Cursor-on-Target state streaming for live situational awareness.

See [docs/ROADMAP.md](docs/ROADMAP.md) for the full engineering roadmap, subsystem architecture, and verification matrix.
