# swarm-net Engineering Roadmap

This document defines the phased engineering milestones for transitioning `swarm-net` from pure-Python simulation to a decentralized, hardware-in-the-loop (HIL) and software-in-the-loop (SITL) autonomous drone swarm platform.

## 1. Flight & Physics (PX4 SITL + Gazebo)

- **Multi-Vehicle PX4 SITL:** Parameterized launch profiles supporting 3 to 50+ concurrent PX4 instances with isolated MAVLink/uXRCE-DDS ports and deterministic spawn coordinates.
- **Gazebo Worlds & Launchers:** Custom Gazebo Harmonic/Garden worlds featuring obstacle fields, RF-attenuated zones, and GPS-denied corridors.
- **Offboard Control Loop:** High-frequency trajectory setpoint and attitude/velocity offboard bridge translating `swarm-net` kinematics into PX4 `VehicleLocalPosition` and `TrajectorySetpoint` messages.

## 2. Middleware & Transport (ROS 2 Jazzy + uXRCE-DDS + Zenoh)

- **ROS 2 Jazzy Core:** Native Python/C++ ROS 2 nodes for decentralized auctioning, ORCA collision avoidance, and health heartbeats.
- **Micro-XRCE-DDS (`uXRCE-DDS`):** Low-overhead PX4-to-ROS 2 topic bindings over serial/UDP for onboard companion computers.
- **Zenoh (`rmw_zenoh_cpp`):** Peer-to-peer inter-vehicle discovery and WAN/mesh routing without a centralized DDS discovery broker.

## 3. P2P Mesh Subsystem (`ghostmesh`)

- **Rust FFI / UDP Bridge:** Zero-copy or minimal-overhead Rust transport library exposed to Python/C++ swarm nodes via FFI and local UDP sockets.
- **Ed25519 Identity:** Cryptographic node identity verification and signed gossip frames to prevent spoofing and rogue task injection.
- **CRDT State Sync:** Conflict-free replicated data types (`LWW-Element-Set` / `OR-Set`) for convergent task ownership and neighbor state under partition-heal cycles.

## 4. Tactical Visualization (ATAK/TAK + 3D Viewer)

- **Live ATAK/TAK CoT Streaming:** Cursor-on-Target (CoT) XML/Protobuf event emission over UDP/TCP multicast for real-time friendly force and target-lock tracks.
- **Lightweight TUI & Web 3D Viewer:** Terminal telemetry dashboard for headless CI/field ops alongside a browser-based 3D WebGL/Three.js visualizer for trajectory and mesh-link inspection.

## 5. Verification Matrix

| Gate | Scope | Target Metric |
| :--- | :--- | :--- |
| **Jamming & Loss Chaos** | Synthetic RF attenuation, burst packet loss (0-60%), and partition-heal | 100% CRDT convergence within 2s after link recovery |
| **Failover Benchmarks** | Sudden node drop / heartbeat timeout during active task execution | Task reassignment latency < 500ms with zero duplicate locks |
| **Multi-Drone Scale** | 10, 25, and 50+ vehicle SITL + Gazebo / headless stress runs | Collision-free ORCA separation and < 5% CPU overhead per node |
