"""A switched arrival walks toward home from the pose it already has."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig
from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_pace import PaceInput, patrol_pace
from swarm_net.patrol_quit import QuitInput, patrol_quit
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig
from swarm_net.patrol_track_step import TrackPose, TrackStepInput, step_patrol_track


@dataclass(frozen=True)
class HaulInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    next_x_m: float
    next_y_m: float
    home_x_m: float
    home_y_m: float
    hold_rad: float
    heading_rad: float
    max_speed_mps: float
    max_rate_rad_s: float
    catch_rate_rad_s: float
    quit_rate_rad_s: float
    dt_s: float
    next_dt_s: float
    catch_dt_s: float
    press_dt_s: float
    quit_dt_s: float
    haul_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class HaulOutput:
    x_m: float
    y_m: float
    heading_rad: float
    speed_mps: float
    remaining_m: float
    switch: bool


def patrol_haul(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: HaulInput,
    nxt: list[SectorCandidate],
) -> HaulOutput:
    """Walks toward home only after a switch, from the pose the quit left."""
    quit = patrol_quit(
        gate,
        score,
        QuitInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.next_x_m,
            inp.next_y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.max_speed_mps,
            inp.max_rate_rad_s,
            inp.catch_rate_rad_s,
            inp.quit_rate_rad_s,
            inp.dt_s,
            inp.next_dt_s,
            inp.catch_dt_s,
            inp.press_dt_s,
            inp.quit_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
        ),
        nxt,
    )
    home = evaluate_capture(
        CaptureInput(
            CapturePose(quit.x_m, quit.y_m),
            CapturePose(inp.home_x_m, inp.home_y_m),
            inp.radius_m,
        )
    )
    if (not quit.switch) or home.distance_m == 0.0:
        return HaulOutput(quit.x_m, quit.y_m, quit.heading_rad, 0.0, home.distance_m, quit.switch)
    speed_mps = patrol_pace(PaceInput(home.distance_m, inp.haul_dt_s, inp.max_speed_mps))
    stepped = step_patrol_track(
        TrackStepInput(
            TrackPose(quit.x_m, quit.y_m),
            TrackPose(inp.home_x_m, inp.home_y_m),
            speed_mps,
            inp.haul_dt_s,
        )
    )
    return HaulOutput(
        stepped.pose.x_m,
        stepped.pose.y_m,
        quit.heading_rad,
        speed_mps,
        stepped.remaining_m,
        quit.switch,
    )
