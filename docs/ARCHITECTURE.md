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
