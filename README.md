# swarm-net

Decentralized autonomous drone swarm simulation and mesh coordination engine for ROS 2 and PX4.

## Architecture

- `swarm_net/models.py`: `Vec3`, `Task`, and `DroneState` data structures.
- `swarm_net/mesh.py`: Peer-to-peer gossip/mesh link with jamming and packet-loss simulation.
- `swarm_net/coordinator.py`: Decentralized auction task allocation and automatic failover.
- `swarm_net/sim.py`: Multi-step virtual swarm simulation runner.

## Quickstart

```bash
python3 -m unittest discover -s tests -v
```
