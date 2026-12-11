"""The next order leaves the flyzy pose, not from the origin."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_closure import ClosureInput, ClosurePose, evaluate_closure
from swarm_net.patrol_dash import DashInput, patrol_dash
from swarm_net.patrol_flyzy import FlyzyInput, patrol_flyzy
from swarm_net.patrol_round_trip import RoundTripInput, evaluate_round_trip
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig

@dataclass(frozen=True)
class FlyzzInput:
    x_m: float
    y_m: float
    target_x_m: float
    target_y_m: float
    next_x_m: float
    next_y_m: float
    home_x_m: float
    home_y_m: float
    depart_x_m: float
    depart_y_m: float
    onward_x_m: float
    onward_y_m: float
    fire_x_m: float
    fire_y_m: float
    flip_x_m: float
    flip_y_m: float
    flue_x_m: float
    flue_y_m: float
    fly_x_m: float
    fly_y_m: float
    flyway_x_m: float
    flyway_y_m: float
    flywort_x_m: float
    flywort_y_m: float
    flywrong_x_m: float
    flywrong_y_m: float
    flyx_x_m: float
    flyx_y_m: float
    flyy_x_m: float
    flyy_y_m: float
    flyz_x_m: float
    flyz_y_m: float
    flyza_x_m: float
    flyza_y_m: float
    flyzb_x_m: float
    flyzb_y_m: float
    flyzc_x_m: float
    flyzc_y_m: float
    flyzd_x_m: float
    flyzd_y_m: float
    flyze_x_m: float
    flyze_y_m: float
    flyzf_x_m: float
    flyzf_y_m: float
    flyzg_x_m: float
    flyzg_y_m: float
    flyzh_x_m: float
    flyzh_y_m: float
    flyzi_x_m: float
    flyzi_y_m: float
    flyzj_x_m: float
    flyzj_y_m: float
    flyzk_x_m: float
    flyzk_y_m: float
    flyzl_x_m: float
    flyzl_y_m: float
    flyzm_x_m: float
    flyzm_y_m: float
    flyzn_x_m: float
    flyzn_y_m: float
    flyzo_x_m: float
    flyzo_y_m: float
    flyzp_x_m: float
    flyzp_y_m: float
    flyzq_x_m: float
    flyzq_y_m: float
    flyzr_x_m: float
    flyzr_y_m: float
    flyzs_x_m: float
    flyzs_y_m: float
    flyzt_x_m: float
    flyzt_y_m: float
    flyzu_x_m: float
    flyzu_y_m: float
    flyzv_x_m: float
    flyzv_y_m: float
    flyzw_x_m: float
    flyzw_y_m: float
    flyzx_x_m: float
    flyzx_y_m: float
    flyzy_x_m: float
    flyzy_y_m: float
    flyzz_x_m: float
    flyzz_y_m: float
    hold_rad: float
    heading_rad: float
    max_speed_mps: float
    max_rate_rad_s: float
    catch_rate_rad_s: float
    quit_rate_rad_s: float
    true_rate_rad_s: float
    steady_rate_rad_s: float
    depart_rate_rad_s: float
    bear_rate_rad_s: float
    onward_rate_rad_s: float
    fire_rate_rad_s: float
    flip_rate_rad_s: float
    flue_rate_rad_s: float
    fly_rate_rad_s: float
    flyway_rate_rad_s: float
    flywort_rate_rad_s: float
    flywrong_rate_rad_s: float
    flyx_rate_rad_s: float
    flyy_rate_rad_s: float
    flyz_rate_rad_s: float
    flyza_rate_rad_s: float
    flyzb_rate_rad_s: float
    flyzc_rate_rad_s: float
    flyzd_rate_rad_s: float
    flyze_rate_rad_s: float
    flyzf_rate_rad_s: float
    flyzg_rate_rad_s: float
    flyzh_rate_rad_s: float
    flyzi_rate_rad_s: float
    flyzj_rate_rad_s: float
    flyzk_rate_rad_s: float
    flyzl_rate_rad_s: float
    flyzm_rate_rad_s: float
    flyzn_rate_rad_s: float
    flyzo_rate_rad_s: float
    flyzp_rate_rad_s: float
    flyzq_rate_rad_s: float
    flyzr_rate_rad_s: float
    flyzs_rate_rad_s: float
    flyzt_rate_rad_s: float
    flyzu_rate_rad_s: float
    flyzv_rate_rad_s: float
    flyzw_rate_rad_s: float
    flyzx_rate_rad_s: float
    flyzy_rate_rad_s: float
    flyzz_rate_rad_s: float
