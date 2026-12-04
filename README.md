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
- **Swarm Engine:** Python 3.11+ / C++ decentralized coordination (auction/consensus task allocation, ORCA/Boids collision avoidance, automatic failover)
- **Tactical Telemetry:** CoT / ATAK integration

## Virtual Environment & Scenarios

- **Area Search & Target Lock:** Distributed sector sweep with decentralized auction assignment and target lock handoff.
- **Jamming & Loss Failover:** Dynamic link degradation, packet-loss injection, and automatic task reassignment when nodes drop or lose connectivity.
- **Dynamic Formation:** Real-time formation adaptation and collision-free trajectory updates across multi-vehicle topologies.

## Architecture

- `swarm_net/models.py`: `Vec3`, `Task`, and `DroneState` data structures.
- `swarm_net/mesh.py`: Peer-to-peer gossip/mesh link with jamming and packet-loss simulation.
- `swarm_net/coordinator.py`: Decentralized auction task allocation and automatic failover.
- `swarm_net/sim.py`: Multi-step virtual swarm simulation runner.

## Quickstart

Run the core simulation and unit test suite:

```bash
python3 -m unittest discover -s tests -v
```

## Roadmap

1. **Core Simulation (Current):** Decentralized auction/consensus engine, mesh jamming/packet-loss model, and multi-step virtual runner.
2. **Collision Avoidance & Formation:** ORCA/Boids local avoidance and dynamic formation controller.
3. **ROS 2 & PX4 SITL Bridge:** Micro-XRCE-DDS (`uXRCE-DDS`) PX4 topic bindings, Zenoh (`rmw_zenoh_cpp`) inter-agent routing, and multi-vehicle Gazebo SITL integration on ROS 2 Jazzy.
4. **CoT / ATAK Telemetry:** Cursor-on-Target state streaming for live situational awareness.

See [docs/ROADMAP.md](docs/ROADMAP.md) for the full engineering roadmap, subsystem architecture, and verification matrix.
