# Architecture

`swarm-net` models a decentralized UAV swarm simulation with range-limited mesh networking, auction-based task allocation, and automatic failover.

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
