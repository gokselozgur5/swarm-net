# Architecture

`swarm-net` models a decentralized UAV swarm simulation with range-limited mesh networking, auction-based task allocation, and automatic failover across two implementation layers:

- **Python layer (`swarm_net/`):** Simulation, prototyping, and test harness.
- **Rust core (`crates/swarm-core/`):** High-performance coordination engine and `swarm_cli` binary.

> **Audit Log Format Note:** Python (`swarm_net/audit_log.py`) and Rust (`crates/swarm-core/src/audit.rs`) `audit_log` implementations do not share a common wire or storage format yet. That note is only about `audit_log`. It does not describe mission checksum roots or proofs.

> **Archive Checksum Compatibility:** Python and Rust each hash their own leaf bytes. A root or inclusion proof from one language is not valid input to the other. This note records the split; it does not define a shared encoding.

| Producer | Canonical leaf | Matching verifier | Named test |
| --- | --- | --- | --- |
| Python `canonicalize_leaf` in `swarm_net/mission_checksum.py` | UTF-8 JSON with sorted keys and compact separators (default encoding version 3, which escapes sequences starting with `__bin__`) | `verify_inclusion_proof` in the same module | `test_canonicalize_leaf_determinism_and_validation` in `tests/test_mission_checksum.py` |
| Rust `canonical_step_bytes` in `crates/swarm-core/src/mission_checksum.rs` | One record tag, then the step fields as normalized little-endian `f64` values | `verify_step` in the same module | `canonical_encoding_normalizes_zero_and_rejects_non_finite` in that file's unit tests |

Keep the Python leaf encoding version with the archive. A bare root records no encoding version.

For a known historical archive, pass `version=1` or `version=2` to the verification function. Use the version recorded at creation even when multiple versions yield the same root.

## Module Map

| Module | Primary Responsibility | Key Types |
| --- | --- | --- |
| `swarm_net.models` | Core domain data structures | `Vec3`, `Task`, `DroneState` |
| `swarm_net.mesh` | Peer discovery, RF jamming, and packet loss | `MeshNetwork` |
| `swarm_net.coordinator` | Auction allocation and stale-task recovery | `SwarmCoordinator` |
| `swarm_net.sim` | Discrete-time simulation loop and kinematics | `SwarmSimulation` |

## Dependency Direction

`sim.py` orchestrates `mesh.py` and `coordinator.py`, and all three depend on `models.py`.

`models.py`, `mesh.py`, and `coordinator.py` have no dependency on `sim.py`.

## Module Boundary Contracts

### `swarm_net.models`

- **Owns:** `Vec3` (immutable 3D coordinates and Euclidean distance), `Task` (target, priority, assignment, completion), and `DroneState` (position, battery, liveness, heartbeat, active task, neighbor IDs).
- **Must Not:** Perform network I/O, task allocation, or simulation stepping.
- **Boundary Contract:** `Vec3` is frozen and safe to share; `Task` and `DroneState` are mutable state containers mutated only by `mesh`, `coordinator`, and `sim`.

### `swarm_net.mesh`

- **Owns:** `MeshNetwork.jam`, `MeshNetwork.clear_jam`, and `MeshNetwork.discover_neighbors`.
- **Must Not:** Mutate `Task` state, drone positions, or battery levels.
- **Boundary Contract:** `discover_neighbors(drones)` clears and repopulates `drone.neighbors` for each alive, unjammed drone whose Euclidean distance to another alive, unjammed drone is `<= comm_range` and passes the `packet_loss` RNG check.

### `swarm_net.coordinator`

- **Owns:** `SwarmCoordinator.reclaim_stale_tasks` and `SwarmCoordinator.allocate_tasks`.
- **Must Not:** Move drones, drain battery, or alter `MeshNetwork` topology.
- **Boundary Contract:** `reclaim_stale_tasks(drones, tasks, now)` releases incomplete tasks owned by missing, dead, or timed-out (`now - owner.last_heartbeat > heartbeat_timeout`) drones.
- **Allocation Rule:** `allocate_tasks(drones, tasks)` sorts incomplete, unassigned tasks by `(-priority, task_id)` and assigns each to the alive, idle (`active_task_id is None`), `battery > 10.0` drone minimizing `distance_to(target) / max(battery, 1.0)`.

### `swarm_net.sim`

- **Owns:** `SwarmSimulation.step` and kinematics/battery updates.
- **Must Not:** Reimplement neighbor discovery or auction bidding logic.
- **Boundary Contract:** `step(dt)` advances `sim_time`, refreshes `last_heartbeat` for alive drones, invokes `mesh.discover_neighbors`, `coordinator.reclaim_stale_tasks`, and `coordinator.allocate_tasks`, then advances assigned drones toward targets at `speed_mps * dt` while draining `0.1 * dt` battery.

## Simulation Step Data Flow

1. `sim_time` increments by `dt` and alive drones record `last_heartbeat = sim_time`.
2. `MeshNetwork.discover_neighbors` refreshes `DroneState.neighbors` under range, jam, and packet-loss constraints.
3. `SwarmCoordinator.reclaim_stale_tasks` frees tasks held by dead or timed-out drones.
4. `SwarmCoordinator.allocate_tasks` assigns remaining tasks to eligible drones.
5. `SwarmSimulation._move_drones` advances positions, marks reached tasks completed, and drains battery.

## System Invariants

- A completed task (`task.completed == True`) is never reassigned or reclaimed.
- A drone with `battery <= 10.0` or `alive == False` is never selected as a bidder.
- Jammed or dead drones always have an empty `neighbors` set after `discover_neighbors`.

## ROS 2 Jazzy middleware status

The Python and Rust adapters model message payloads, topic names and Zenoh key expressions in process. The simulation exchanges bids and heartbeats in memory.

The Compose and launch files provide middleware scaffolding. The launch file starts a Micro XRCE-DDS agent and `zenoh-bridge-ros2dds`. Neither scaffold starts a swarm-net ROS 2 node.

Live ROS 2 and Zenoh transport for swarm-net is [planned in the middleware roadmap](ROADMAP.md#2-middleware--transport-ros-2-jazzy--uxrce-dds--zenoh).

## Firmware manifest authentication

Python signs canonical JSON. Rust uses a distinct binary encoding for its numeric version and fixed-size digests. In both formats the verifier needs a trusted HMAC-SHA256 key obtained independently of the manifest.

In Rust the authenticated bytes are the ASCII prefix `swarm-core/ota/v1`, the three big-endian u16 version components, the total byte count and chunk size as big-endian u64 values, the 32-byte image SHA-256, and the concatenated 32-byte chunk digests in index order. The signature field is excluded. Legacy FNV manifests require regeneration from trusted firmware before use.
