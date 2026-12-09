# Architecture

`swarm-net` models a decentralized UAV swarm simulation with range-limited mesh networking, auction-based task allocation, and automatic failover across two implementation layers:

- **Python layer (`swarm_net/`):** Simulation, prototyping, and test harness.
- **Rust core (`crates/swarm-core/`):** High-performance coordination engine and `swarm_cli` binary.

> **Audit Log Format Note:** Python (`swarm_net/audit_log.py`) and Rust (`crates/swarm-core/src/audit.rs`) `audit_log` implementations do not share a common wire or storage format yet. That note is only about `audit_log`. It does not describe mission checksum roots or proofs.

> **Archive Checksum Compatibility:** Python and Rust each hash their own leaf bytes. A root or inclusion proof from one language is not valid input to the other. This note records the split; it does not define a shared encoding.

> **GhostMesh Wire Frame Compatibility:** Both Python (`swarm_net/ghostmesh_adapter.py`) and Rust (`crates/swarm-core/src/ghostmesh.rs`) use the shared 16-byte big-endian `GM01` binary header (`>4sBBIIH`: magic `GM01`, version `1`, kind, `u32` sender ID, `u32` sequence number, `u16` payload length). Python maps numeric node IDs directly to `u32` and hashes non-numeric string IDs with CRC32, carrying a compact UTF-8 JSON body in the payload. Rust `BeaconAdapter::build_beacon` emits an empty payload, which Python decodes using the header `sender_id` and `seq`. Cross-language hex fixture tests verify both directions.

> **Acoustic Modem Frame Compatibility:** Python (`swarm_net/acoustic_modem.py`) and Rust (`crates/swarm-core/src/acoustic_modem.rs`) use distinct acoustic FSK frame layouts and sync words. Python frames `AA AA | 2D D4 | seq | len | payload | crc16` (sync word `0x2DD4`, default tones 1200/1800 Hz). Rust frames `AA AA AA AA | 2D D5 | src | dst | seq | len | payload | crc16` (sync word `0x2DD5`, default tones 12000/14000 Hz). Each modem rejects the other language's wire frame with a sync-word-not-found error rather than misparsing header fields.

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

- **Owns:** `SwarmSimulation.step`, pending-mission delivery, order-release and higher-priority preemption passes, walker selection, and kinematics/battery updates.
- **Must Not:** Reimplement neighbor discovery or general idle-drone auction allocation. Higher-priority preemption in `_release_for_higher_priority` intentionally shares the coordinator's `distance_to(target) / max(battery, 1.0)` bid key to select a busy drone to preempt.
- **Boundary Contract:** `step(dt)` advances `sim_time`, runs `mesh.discover_neighbors`, delivers pending missions (stamping `last_heartbeat` on the receiving drone), calls `coordinator.reclaim_stale_tasks`, runs order-release and higher-priority preemption passes, calls `coordinator.allocate_tasks`, refreshes `last_heartbeat = sim_time` only for alive, unjammed drones that have neighbors or an active task, runs `_keep_closer_walker`, and advances assigned drones toward targets at `speed_mps * dt` while draining `0.1 * dt` battery.

## Simulation Step Data Flow

1. `sim_time` increments by `dt` after input validation and observation normalization.
2. `MeshNetwork.discover_neighbors` refreshes `DroneState.neighbors` under range, jam, and packet-loss constraints.
3. `SwarmSimulation._deliver_pending_mission` assigns pending orders to their named unjammed drones and stamps `last_heartbeat = sim_time` on each receiving drone.
4. `SwarmCoordinator.reclaim_stale_tasks` frees tasks held by dead or timed-out drones.
5. Release and preemption passes clear non-finite, lost, spent, blocked, jammed, unwalked, or dead assignments; `_release_for_higher_priority` preempts lower-priority active tasks using the `distance_to(target) / max(battery, 1.0)` bid key and directly assigns the higher-priority task when the winning busy drone has `0 < battery <= 10.0`.
6. `SwarmCoordinator.allocate_tasks` assigns remaining unassigned tasks to eligible idle drones.
7. Heartbeat refresh sets `last_heartbeat = sim_time` only for alive, unjammed drones that were heard (`bool(drone.neighbors) or drone.active_task_id is not None`).
8. `SwarmSimulation._keep_closer_walker` and `SwarmSimulation._move_drones` refine walker ownership, advance positions, mark reached tasks completed, and drain battery.

## System Invariants

- A completed task (`task.completed == True`) is never reassigned or reclaimed.
- `SwarmCoordinator.allocate_tasks` never selects a drone with `battery <= 10.0` or `alive == False` as an idle bidder; the sole exception is higher-priority preemption in `SwarmSimulation._release_for_higher_priority`, which may reassign a busy alive drone with `0 < battery <= 10.0` directly to a higher-priority task.
- Jammed or dead drones always have an empty `neighbors` set after `discover_neighbors`, and jammed or isolated idle drones do not receive a heartbeat refresh in `step()`.

## ROS 2 Jazzy middleware status

The Python and Rust adapters model message payloads, topic names and Zenoh key expressions in process. The simulation exchanges bids and heartbeats in memory.

The Compose and launch files provide middleware scaffolding. The launch file starts a Micro XRCE-DDS agent and `zenoh-bridge-ros2dds`. Neither scaffold starts a swarm-net ROS 2 node.

Live ROS 2 and Zenoh transport for swarm-net is [planned in the middleware roadmap](ROADMAP.md#2-middleware--transport-ros-2-jazzy--uxrce-dds--zenoh).

## Firmware manifest authentication

Python signs canonical JSON. Rust uses a distinct binary encoding for its numeric version and fixed-size digests. In both formats the verifier needs a trusted HMAC-SHA256 key obtained independently of the manifest.

In Rust the authenticated bytes are the ASCII prefix `swarm-core/ota/v1`, the three big-endian u16 version components, the total byte count and chunk size as big-endian u64 values, the 32-byte image SHA-256, and the concatenated 32-byte chunk digests in index order. The signature field is excluded. Legacy FNV manifests require regeneration from trusted firmware before use.
