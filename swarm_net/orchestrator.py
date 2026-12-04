"""Multi-phase mission state machine for swarm-net."""

from enum import Enum


class MissionPhase(str, Enum):
    """Supported mission phases in nominal execution order."""

    TAKEOFF = "takeoff"
    TRANSIT = "transit"
    ORBIT = "orbit"
    RTH = "rth"
    LAND = "land"
    COMPLETE = "complete"


VALID_TRANSITIONS: dict[MissionPhase, tuple[MissionPhase, ...]] = {
    MissionPhase.TAKEOFF: (MissionPhase.TRANSIT, MissionPhase.RTH),
    MissionPhase.TRANSIT: (MissionPhase.ORBIT, MissionPhase.RTH),
    MissionPhase.ORBIT: (MissionPhase.RTH, MissionPhase.TRANSIT),
    MissionPhase.RTH: (MissionPhase.LAND,),
    MissionPhase.LAND: (MissionPhase.COMPLETE,),
    MissionPhase.COMPLETE: (),
}

_NOMINAL_NEXT: dict[MissionPhase, MissionPhase] = {
    MissionPhase.TAKEOFF: MissionPhase.TRANSIT,
    MissionPhase.TRANSIT: MissionPhase.ORBIT,
    MissionPhase.ORBIT: MissionPhase.RTH,
    MissionPhase.RTH: MissionPhase.LAND,
    MissionPhase.LAND: MissionPhase.COMPLETE,
}


class MissionOrchestrator:
    """Deterministic state machine managing multi-phase swarm missions."""

    def __init__(self, initial_phase: MissionPhase = MissionPhase.TAKEOFF) -> None:
        self.phase = initial_phase
        self.history: list[MissionPhase] = [initial_phase]
        self.abort_reason: str | None = None

    def transition(self, target: MissionPhase) -> MissionPhase:
        """Transition to target phase if allowed, otherwise raise ValueError."""
        allowed = VALID_TRANSITIONS.get(self.phase, ())
        if target not in allowed:
            raise ValueError(f"Invalid transition from {self.phase.value} to {target.value}")
        self.phase = target
        self.history.append(target)
        return self.phase

    def step(self, ready: bool = True) -> MissionPhase:
        """Advance to the next nominal phase when ready is True."""
        if not ready or self.phase not in _NOMINAL_NEXT:
            return self.phase
        return self.transition(_NOMINAL_NEXT[self.phase])

    def abort(self, reason: str) -> MissionPhase:
        """Trigger emergency RTH from pre-landing phases."""
        self.abort_reason = reason
        if self.phase in (MissionPhase.TAKEOFF, MissionPhase.TRANSIT, MissionPhase.ORBIT):
            return self.transition(MissionPhase.RTH)
        return self.phase
