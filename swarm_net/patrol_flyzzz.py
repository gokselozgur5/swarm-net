"""The next order leaves the flyzzy pose, not from the origin."""

from __future__ import annotations

from dataclasses import dataclass

from swarm_net.patrol_battery_gate import BatteryGateConfig, PatrolBatteryDecision
from swarm_net.patrol_capture import CaptureInput, CapturePose, evaluate_capture
from swarm_net.patrol_closure import ClosureInput, ClosurePose, evaluate_closure
from swarm_net.patrol_dash import DashInput, patrol_dash
from swarm_net.patrol_flyzzy import FlyzzyInput, patrol_flyzzy
from swarm_net.patrol_round_trip import RoundTripInput, evaluate_round_trip
from swarm_net.patrol_sector_scorer import SectorCandidate, SectorScorerConfig


@dataclass(frozen=True)
class FlyzzzInput:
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
    flyzza_x_m: float
    flyzza_y_m: float
    flyzzb_x_m: float
    flyzzb_y_m: float
    flyzzc_x_m: float
    flyzzc_y_m: float
    flyzzd_x_m: float
    flyzzd_y_m: float
    flyzze_x_m: float
    flyzze_y_m: float
    flyzzf_x_m: float
    flyzzf_y_m: float
    flyzzg_x_m: float
    flyzzg_y_m: float
    flyzzh_x_m: float
    flyzzh_y_m: float
    flyzzi_x_m: float
    flyzzi_y_m: float
    flyzzj_x_m: float
    flyzzj_y_m: float
    flyzzk_x_m: float
    flyzzk_y_m: float
    flyzzl_x_m: float
    flyzzl_y_m: float
    flyzzm_x_m: float
    flyzzm_y_m: float
    flyzzn_x_m: float
    flyzzn_y_m: float
    flyzzo_x_m: float
    flyzzo_y_m: float
    flyzzp_x_m: float
    flyzzp_y_m: float
    flyzzq_x_m: float
    flyzzq_y_m: float
    flyzzr_x_m: float
    flyzzr_y_m: float
    flyzzs_x_m: float
    flyzzs_y_m: float
    flyzzt_x_m: float
    flyzzt_y_m: float
    flyzzu_x_m: float
    flyzzu_y_m: float
    flyzzv_x_m: float
    flyzzv_y_m: float
    flyzzw_x_m: float
    flyzzw_y_m: float
    flyzzx_x_m: float
    flyzzx_y_m: float
    flyzzy_x_m: float
    flyzzy_y_m: float
    flyzzz_x_m: float
    flyzzz_y_m: float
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
    flyzza_rate_rad_s: float
    flyzzb_rate_rad_s: float
    flyzzc_rate_rad_s: float
    flyzzd_rate_rad_s: float
    flyzze_rate_rad_s: float
    flyzzf_rate_rad_s: float
    flyzzg_rate_rad_s: float
    flyzzh_rate_rad_s: float
    flyzzi_rate_rad_s: float
    flyzzj_rate_rad_s: float
    flyzzk_rate_rad_s: float
    flyzzl_rate_rad_s: float
    flyzzm_rate_rad_s: float
    flyzzn_rate_rad_s: float
    flyzzo_rate_rad_s: float
    flyzzp_rate_rad_s: float
    flyzzq_rate_rad_s: float
    flyzzr_rate_rad_s: float
    flyzzs_rate_rad_s: float
    flyzzt_rate_rad_s: float
    flyzzu_rate_rad_s: float
    flyzzv_rate_rad_s: float
    flyzzw_rate_rad_s: float
    flyzzx_rate_rad_s: float
    flyzzy_rate_rad_s: float
    flyzzz_rate_rad_s: float
    dt_s: float
    next_dt_s: float
    catch_dt_s: float
    press_dt_s: float
    quit_dt_s: float
    haul_dt_s: float
    true_dt_s: float
    inch_dt_s: float
    steady_dt_s: float
    nest_dt_s: float
    depart_dt_s: float
    bear_dt_s: float
    push_dt_s: float
    alight_dt_s: float
    onward_dt_s: float
    extend_dt_s: float
    fetch_dt_s: float
    fire_dt_s: float
    flash_dt_s: float
    flick_dt_s: float
    flip_dt_s: float
    flock_dt_s: float
    flop_dt_s: float
    flue_dt_s: float
    fluid_dt_s: float
    flute_dt_s: float
    fly_dt_s: float
    flying_dt_s: float
    flyover_dt_s: float
    flyway_dt_s: float
    flywire_dt_s: float
    flywolf_dt_s: float
    flywort_dt_s: float
    flywoven_dt_s: float
    flywright_dt_s: float
    flywrong_dt_s: float
    flywrung_dt_s: float
    flywrye_dt_s: float
    flyx_dt_s: float
    flyxer_dt_s: float
    flyxest_dt_s: float
    flyy_dt_s: float
    flyz_dt_s: float
    flyza_dt_s: float
    flyzb_dt_s: float
    flyzc_dt_s: float
    flyzd_dt_s: float
    flyze_dt_s: float
    flyzf_dt_s: float
    flyzg_dt_s: float
    flyzh_dt_s: float
    flyzi_dt_s: float
    flyzj_dt_s: float
    flyzk_dt_s: float
    flyzl_dt_s: float
    flyzm_dt_s: float
    flyzn_dt_s: float
    flyzo_dt_s: float
    flyzp_dt_s: float
    flyzq_dt_s: float
    flyzr_dt_s: float
    flyzs_dt_s: float
    flyzt_dt_s: float
    flyzu_dt_s: float
    flyzv_dt_s: float
    flyzw_dt_s: float
    flyzx_dt_s: float
    flyzy_dt_s: float
    flyzz_dt_s: float
    flyzza_dt_s: float
    flyzzb_dt_s: float
    flyzzc_dt_s: float
    flyzzd_dt_s: float
    flyzze_dt_s: float
    flyzzf_dt_s: float
    flyzzg_dt_s: float
    flyzzh_dt_s: float
    flyzzi_dt_s: float
    flyzzj_dt_s: float
    flyzzk_dt_s: float
    flyzzl_dt_s: float
    flyzzm_dt_s: float
    flyzzn_dt_s: float
    flyzzo_dt_s: float
    flyzzp_dt_s: float
    flyzzq_dt_s: float
    flyzzr_dt_s: float
    flyzzs_dt_s: float
    flyzzt_dt_s: float
    flyzzu_dt_s: float
    flyzzv_dt_s: float
    flyzzw_dt_s: float
    flyzzx_dt_s: float
    flyzzy_dt_s: float
    flyzzz_dt_s: float
    radius_m: float
    current_soc: float
    headwind_factor: float


@dataclass(frozen=True)
class FlyzzzOutput:
    x_m: float
    y_m: float
    heading_rad: float
    applied_rad: float
    speed_mps: float
    remaining_m: float
    flyzzz: bool
    closure_mps: float


def _handed(inp: FlyzzzInput) -> FlyzzyInput:
    return FlyzzyInput(
            inp.x_m,
            inp.y_m,
            inp.target_x_m,
            inp.target_y_m,
            inp.next_x_m,
            inp.next_y_m,
            inp.home_x_m,
            inp.home_y_m,
            inp.depart_x_m,
            inp.depart_y_m,
            inp.onward_x_m,
            inp.onward_y_m,
            inp.fire_x_m,
            inp.fire_y_m,
            inp.flip_x_m,
            inp.flip_y_m,
            inp.flue_x_m,
            inp.flue_y_m,
            inp.fly_x_m,
            inp.fly_y_m,
            inp.flyway_x_m,
            inp.flyway_y_m,
            inp.flywort_x_m,
            inp.flywort_y_m,
            inp.flywrong_x_m,
            inp.flywrong_y_m,
            inp.flyx_x_m,
            inp.flyx_y_m,
            inp.flyy_x_m,
            inp.flyy_y_m,
            inp.flyz_x_m,
            inp.flyz_y_m,
            inp.flyza_x_m,
            inp.flyza_y_m,
            inp.flyzb_x_m,
            inp.flyzb_y_m,
            inp.flyzc_x_m,
            inp.flyzc_y_m,
            inp.flyzd_x_m,
            inp.flyzd_y_m,
            inp.flyze_x_m,
            inp.flyze_y_m,
            inp.flyzf_x_m,
            inp.flyzf_y_m,
            inp.flyzg_x_m,
            inp.flyzg_y_m,
            inp.flyzh_x_m,
            inp.flyzh_y_m,
            inp.flyzi_x_m,
            inp.flyzi_y_m,
            inp.flyzj_x_m,
            inp.flyzj_y_m,
            inp.flyzk_x_m,
            inp.flyzk_y_m,
            inp.flyzl_x_m,
            inp.flyzl_y_m,
            inp.flyzm_x_m,
            inp.flyzm_y_m,
            inp.flyzn_x_m,
            inp.flyzn_y_m,
            inp.flyzo_x_m,
            inp.flyzo_y_m,
            inp.flyzp_x_m,
            inp.flyzp_y_m,
            inp.flyzq_x_m,
            inp.flyzq_y_m,
            inp.flyzr_x_m,
            inp.flyzr_y_m,
            inp.flyzs_x_m,
            inp.flyzs_y_m,
            inp.flyzt_x_m,
            inp.flyzt_y_m,
            inp.flyzu_x_m,
            inp.flyzu_y_m,
            inp.flyzv_x_m,
            inp.flyzv_y_m,
            inp.flyzw_x_m,
            inp.flyzw_y_m,
            inp.flyzx_x_m,
            inp.flyzx_y_m,
            inp.flyzy_x_m,
            inp.flyzy_y_m,
            inp.flyzz_x_m,
            inp.flyzz_y_m,
            inp.flyzza_x_m,
            inp.flyzza_y_m,
            inp.flyzzb_x_m,
            inp.flyzzb_y_m,
            inp.flyzzc_x_m,
            inp.flyzzc_y_m,
            inp.flyzzd_x_m,
            inp.flyzzd_y_m,
            inp.flyzze_x_m,
            inp.flyzze_y_m,
            inp.flyzzf_x_m,
            inp.flyzzf_y_m,
            inp.flyzzg_x_m,
            inp.flyzzg_y_m,
            inp.flyzzh_x_m,
            inp.flyzzh_y_m,
            inp.flyzzi_x_m,
            inp.flyzzi_y_m,
            inp.flyzzj_x_m,
            inp.flyzzj_y_m,
            inp.flyzzk_x_m,
            inp.flyzzk_y_m,
            inp.flyzzl_x_m,
            inp.flyzzl_y_m,
            inp.flyzzm_x_m,
            inp.flyzzm_y_m,
            inp.flyzzn_x_m,
            inp.flyzzn_y_m,
            inp.flyzzo_x_m,
            inp.flyzzo_y_m,
            inp.flyzzp_x_m,
            inp.flyzzp_y_m,
            inp.flyzzq_x_m,
            inp.flyzzq_y_m,
            inp.flyzzr_x_m,
            inp.flyzzr_y_m,
            inp.flyzzs_x_m,
            inp.flyzzs_y_m,
            inp.flyzzt_x_m,
            inp.flyzzt_y_m,
            inp.flyzzu_x_m,
            inp.flyzzu_y_m,
            inp.flyzzv_x_m,
            inp.flyzzv_y_m,
            inp.flyzzw_x_m,
            inp.flyzzw_y_m,
            inp.flyzzx_x_m,
            inp.flyzzx_y_m,
            inp.flyzzy_x_m,
            inp.flyzzy_y_m,
            inp.hold_rad,
            inp.heading_rad,
            inp.max_speed_mps,
            inp.max_rate_rad_s,
            inp.catch_rate_rad_s,
            inp.quit_rate_rad_s,
            inp.true_rate_rad_s,
            inp.steady_rate_rad_s,
            inp.depart_rate_rad_s,
            inp.bear_rate_rad_s,
            inp.onward_rate_rad_s,
            inp.fire_rate_rad_s,
            inp.flip_rate_rad_s,
            inp.flue_rate_rad_s,
            inp.fly_rate_rad_s,
            inp.flyway_rate_rad_s,
            inp.flywort_rate_rad_s,
            inp.flywrong_rate_rad_s,
            inp.flyx_rate_rad_s,
            inp.flyy_rate_rad_s,
            inp.flyz_rate_rad_s,
            inp.flyza_rate_rad_s,
            inp.flyzb_rate_rad_s,
            inp.flyzc_rate_rad_s,
            inp.flyzd_rate_rad_s,
            inp.flyze_rate_rad_s,
            inp.flyzf_rate_rad_s,
            inp.flyzg_rate_rad_s,
            inp.flyzh_rate_rad_s,
            inp.flyzi_rate_rad_s,
            inp.flyzj_rate_rad_s,
            inp.flyzk_rate_rad_s,
            inp.flyzl_rate_rad_s,
            inp.flyzm_rate_rad_s,
            inp.flyzn_rate_rad_s,
            inp.flyzo_rate_rad_s,
            inp.flyzp_rate_rad_s,
            inp.flyzq_rate_rad_s,
            inp.flyzr_rate_rad_s,
            inp.flyzs_rate_rad_s,
            inp.flyzt_rate_rad_s,
            inp.flyzu_rate_rad_s,
            inp.flyzv_rate_rad_s,
            inp.flyzw_rate_rad_s,
            inp.flyzx_rate_rad_s,
            inp.flyzy_rate_rad_s,
            inp.flyzz_rate_rad_s,
            inp.flyzza_rate_rad_s,
            inp.flyzzb_rate_rad_s,
            inp.flyzzc_rate_rad_s,
            inp.flyzzd_rate_rad_s,
            inp.flyzze_rate_rad_s,
            inp.flyzzf_rate_rad_s,
            inp.flyzzg_rate_rad_s,
            inp.flyzzh_rate_rad_s,
            inp.flyzzi_rate_rad_s,
            inp.flyzzj_rate_rad_s,
            inp.flyzzk_rate_rad_s,
            inp.flyzzl_rate_rad_s,
            inp.flyzzm_rate_rad_s,
            inp.flyzzn_rate_rad_s,
            inp.flyzzo_rate_rad_s,
            inp.flyzzp_rate_rad_s,
            inp.flyzzq_rate_rad_s,
            inp.flyzzr_rate_rad_s,
            inp.flyzzs_rate_rad_s,
            inp.flyzzt_rate_rad_s,
            inp.flyzzu_rate_rad_s,
            inp.flyzzv_rate_rad_s,
            inp.flyzzw_rate_rad_s,
            inp.flyzzx_rate_rad_s,
            inp.flyzzy_rate_rad_s,
            inp.dt_s,
            inp.next_dt_s,
            inp.catch_dt_s,
            inp.press_dt_s,
            inp.quit_dt_s,
            inp.haul_dt_s,
            inp.true_dt_s,
            inp.inch_dt_s,
            inp.steady_dt_s,
            inp.nest_dt_s,
            inp.depart_dt_s,
            inp.bear_dt_s,
            inp.push_dt_s,
            inp.alight_dt_s,
            inp.onward_dt_s,
            inp.extend_dt_s,
            inp.fetch_dt_s,
            inp.fire_dt_s,
            inp.flash_dt_s,
            inp.flick_dt_s,
            inp.flip_dt_s,
            inp.flock_dt_s,
            inp.flop_dt_s,
            inp.flue_dt_s,
            inp.fluid_dt_s,
            inp.flute_dt_s,
            inp.fly_dt_s,
            inp.flying_dt_s,
            inp.flyover_dt_s,
            inp.flyway_dt_s,
            inp.flywire_dt_s,
            inp.flywolf_dt_s,
            inp.flywort_dt_s,
            inp.flywoven_dt_s,
            inp.flywright_dt_s,
            inp.flywrong_dt_s,
            inp.flywrung_dt_s,
            inp.flywrye_dt_s,
            inp.flyx_dt_s,
            inp.flyxer_dt_s,
            inp.flyxest_dt_s,
            inp.flyy_dt_s,
            inp.flyz_dt_s,
            inp.flyza_dt_s,
            inp.flyzb_dt_s,
            inp.flyzc_dt_s,
            inp.flyzd_dt_s,
            inp.flyze_dt_s,
            inp.flyzf_dt_s,
            inp.flyzg_dt_s,
            inp.flyzh_dt_s,
            inp.flyzi_dt_s,
            inp.flyzj_dt_s,
            inp.flyzk_dt_s,
            inp.flyzl_dt_s,
            inp.flyzm_dt_s,
            inp.flyzn_dt_s,
            inp.flyzo_dt_s,
            inp.flyzp_dt_s,
            inp.flyzq_dt_s,
            inp.flyzr_dt_s,
            inp.flyzs_dt_s,
            inp.flyzt_dt_s,
            inp.flyzu_dt_s,
            inp.flyzv_dt_s,
            inp.flyzw_dt_s,
            inp.flyzx_dt_s,
            inp.flyzy_dt_s,
            inp.flyzz_dt_s,
            inp.flyzza_dt_s,
            inp.flyzzb_dt_s,
            inp.flyzzc_dt_s,
            inp.flyzzd_dt_s,
            inp.flyzze_dt_s,
            inp.flyzzf_dt_s,
            inp.flyzzg_dt_s,
            inp.flyzzh_dt_s,
            inp.flyzzi_dt_s,
            inp.flyzzj_dt_s,
            inp.flyzzk_dt_s,
            inp.flyzzl_dt_s,
            inp.flyzzm_dt_s,
            inp.flyzzn_dt_s,
            inp.flyzzo_dt_s,
            inp.flyzzp_dt_s,
            inp.flyzzq_dt_s,
            inp.flyzzr_dt_s,
            inp.flyzzs_dt_s,
            inp.flyzzt_dt_s,
            inp.flyzzu_dt_s,
            inp.flyzzv_dt_s,
            inp.flyzzw_dt_s,
            inp.flyzzx_dt_s,
            inp.flyzzy_dt_s,
            inp.radius_m,
            inp.current_soc,
            inp.headwind_factor,
    )

def patrol_flyzzz(
    gate: BatteryGateConfig,
    score: SectorScorerConfig,
    inp: FlyzzzInput,
    nxt: list[SectorCandidate],
) -> FlyzzzOutput:
    """Leave the flyzzy pose only when the next leg still fits."""
    handed = patrol_flyzzy(gate, score, _handed(inp), nxt)
    if not handed.flyzzy:
        return FlyzzzOutput(
            handed.x_m,
            handed.y_m,
            handed.heading_rad,
            0.0,
            0.0,
            handed.remaining_m,
            False,
            0.0,
        )
    pose = CapturePose(handed.x_m, handed.y_m)
    leg = evaluate_capture(
        CaptureInput(pose, CapturePose(inp.flyzzz_x_m, inp.flyzzz_y_m), inp.radius_m)
    )
    home = evaluate_capture(
        CaptureInput(
            CapturePose(inp.flyzzz_x_m, inp.flyzzz_y_m),
            CapturePose(inp.home_x_m, inp.home_y_m),
            inp.radius_m,
        )
    )
    trip = evaluate_round_trip(
        gate,
        RoundTripInput(leg.distance_m, home.distance_m, inp.current_soc, inp.headwind_factor),
    )
    if trip.decision != PatrolBatteryDecision.CONTINUE_PATROL:
        return FlyzzzOutput(
            handed.x_m,
            handed.y_m,
            handed.heading_rad,
            0.0,
            0.0,
            handed.remaining_m,
            False,
            0.0,
        )
    dashed = patrol_dash(
        DashInput(
            handed.x_m,
            handed.y_m,
            inp.flyzzz_x_m,
            inp.flyzzz_y_m,
            inp.hold_rad,
            handed.heading_rad,
            inp.max_speed_mps,
            inp.flyzzz_rate_rad_s,
            inp.flyzzz_dt_s,
            inp.radius_m,
        )
    )
    if dashed.remaining_m == 0.0 or dashed.speed_mps == 0.0:
        vx_mps = 0.0
        vy_mps = 0.0
    else:
        scale = dashed.speed_mps / dashed.remaining_m
        vx_mps = (inp.flyzzz_x_m - dashed.x_m) * scale
        vy_mps = (inp.flyzzz_y_m - dashed.y_m) * scale
    closing = evaluate_closure(
        ClosureInput(
            ClosurePose(dashed.x_m, dashed.y_m),
            ClosurePose(inp.flyzzz_x_m, inp.flyzzz_y_m),
            vx_mps,
            vy_mps,
        )
    )
    return FlyzzzOutput(
        dashed.x_m,
        dashed.y_m,
        dashed.heading_rad,
        dashed.applied_rad,
        dashed.speed_mps,
        dashed.remaining_m,
        True,
        closing.closure_mps,
    )
