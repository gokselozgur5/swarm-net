"""Next sector only after the vehicle is inside the capture radius."""

from dataclasses import dataclass
from typing import Optional

from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig, select_best


@dataclass(frozen=True)
class HandoffInput:
    """Current pose, the target being worked, and the capture radius."""

    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    radius_m: float


@dataclass(frozen=True)
class HandoffOutput:
    """Whether to leave the current target, and the chosen sector if so."""

    switch: bool
    sector_id: Optional[int]
    score: Optional[float]


def patrol_handoff(
    inp: HandoffInput, cfg: SectorScorerConfig, nxt: list[SectorCandidate]
) -> HandoffOutput:
    """Stays on the current target until capture. Then scores the supplied candidates."""

    here = evaluate_capture(
        CaptureInput(
            pose=CapturePose(x_m=inp.x_m, y_m=inp.y_m),
            target=CapturePose(x_m=inp.target_x_m, y_m=inp.target_y_m),
            radius_m=inp.radius_m,
        )
    )
    if not here.captured:
        return HandoffOutput(switch=False, sector_id=None, score=None)
    best = select_best(cfg, nxt)
    if best is None:
        return HandoffOutput(switch=False, sector_id=None, score=None)
    return HandoffOutput(switch=True, sector_id=best.sector_id, score=best.score)
