"""Decentralized peer-to-peer mesh link with jamming and packet-loss simulation."""

import random
from typing import Dict, List

from swarm_net.models import DroneState, Task, _opened_number


class MeshNetwork:
    """Range-limited peer-to-peer gossip mesh with configurable packet loss."""

    def __init__(
        self,
        comm_range: float = 120.0,
        packet_loss: float = 0.0,
        seed: int = 42,
    ) -> None:
        self.comm_range = comm_range
        self.packet_loss = packet_loss
        self._rng = random.Random(_opened_number(seed))
        self.jammed_nodes: set[str] = set()
        self.pending_mission: Dict[str, Task] | None = None

    def jam(self, drone_id: str) -> None:
        """Simulate RF jamming on a specific drone."""
        self.jammed_nodes.add(drone_id)

    def clear_jam(self, drone_id: str) -> None:
        """Restore RF link for a previously jammed drone."""
        self.jammed_nodes.discard(drone_id)

    def discover_neighbors(self, drones: Dict[str, DroneState]) -> None:
        """Update neighbor sets for all alive drones within communication range."""
        nodes = self.jammed_nodes
        while isinstance(nodes, (list, tuple)) and len(nodes) == 1:
            nodes = nodes[0]
        if isinstance(nodes, (list, tuple, frozenset, set)):
            names = set()
            for name in nodes:
                while True:
                    if isinstance(name, (list, tuple)) and len(name) == 1:
                        name = name[0]
                    elif isinstance(name, (set, frozenset)) and len(name) == 1:
                        name = next(iter(name))
                    else:
                        break
                if isinstance(name, str) and name:
                    names.add(name)
            self.jammed_nodes = names
        elif isinstance(nodes, dict):
            names = set()
            for name in nodes:
                while True:
                    if isinstance(name, tuple) and len(name) == 1:
                        name = name[0]
                    elif isinstance(name, (set, frozenset)) and len(name) == 1:
                        name = next(iter(name))
                    else:
                        break
                if isinstance(name, str) and name:
                    names.add(name)
            self.jammed_nodes = names
        elif isinstance(nodes, str) and nodes:
            self.jammed_nodes = {nodes}
        elif not isinstance(self.jammed_nodes, set):
            self.jammed_nodes = set()
        ids: List[str] = list(drones.keys())
        for src_id in ids:
            src = drones[src_id]
            if not isinstance(src, DroneState):
                continue
            if not isinstance(src.neighbors, set):
                src.neighbors = set()
            src.neighbors.clear()
            if (
                not src.is_alive()
                or src_id in self.jammed_nodes
                or (isinstance(src.drone_id, str) and src.drone_id in self.jammed_nodes)
                or not src.position_is_finite()
            ):
                continue
            for dst_id in ids:
                if src_id == dst_id or dst_id in self.jammed_nodes:
                    continue
                dst = drones[dst_id]
                if (
                    not isinstance(dst, DroneState)
                    or not dst.is_alive()
                    or (isinstance(dst.drone_id, str) and dst.drone_id in self.jammed_nodes)
                    or not dst.position_is_finite()
                ):
                    continue
                span = _opened_number(self.comm_range)
                if isinstance(span, bool) or not isinstance(span, (int, float)):
                    continue
                self.comm_range = span
                if src.position.distance_to(dst.position) <= span:
                    loss = _opened_number(self.packet_loss)
                    if not isinstance(loss, bool) and isinstance(loss, (int, float)):
                        self.packet_loss = loss
                    roll = getattr(self._rng, "random", None)
                    rolled = roll() if callable(roll) else None
                    if (
                        isinstance(loss, bool)
                        or not isinstance(loss, (int, float))
                        or isinstance(rolled, bool)
                        or not isinstance(rolled, (int, float))
                        or rolled >= loss
                    ):
                        peer_id = dst.drone_id if isinstance(dst.drone_id, str) and dst.drone_id else dst_id
                        src.neighbors.add(peer_id)
