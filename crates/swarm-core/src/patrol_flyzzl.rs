//! The next order leaves the flyzzk pose, not from the origin.

use crate::patrol_battery_gate::{BatteryGateConfig, PatrolBatteryDecision};
use crate::patrol_capture::{evaluate_capture, CaptureInput, CapturePose};
use crate::patrol_closure::{evaluate_closure, ClosureInput, ClosurePose};
use crate::patrol_dash::{patrol_dash, DashInput};
use crate::patrol_flyzzk::{patrol_flyzzk, FlyzzkInput, FlyzzkOutput};
use crate::patrol_round_trip::{evaluate_round_trip, RoundTripInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlyzzlInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub next_x_m: f64,
    pub next_y_m: f64,
    pub home_x_m: f64,
    pub home_y_m: f64,
    pub depart_x_m: f64,
    pub depart_y_m: f64,
    pub onward_x_m: f64,
    pub onward_y_m: f64,
    pub fire_x_m: f64,
    pub fire_y_m: f64,
    pub flip_x_m: f64,
    pub flip_y_m: f64,
    pub flue_x_m: f64,
    pub flue_y_m: f64,
    pub fly_x_m: f64,
    pub fly_y_m: f64,
    pub flyway_x_m: f64,
    pub flyway_y_m: f64,
    pub flywort_x_m: f64,
    pub flywort_y_m: f64,
    pub flywrong_x_m: f64,
    pub flywrong_y_m: f64,
    pub flyx_x_m: f64,
    pub flyx_y_m: f64,
    pub flyy_x_m: f64,
    pub flyy_y_m: f64,
    pub flyz_x_m: f64,
    pub flyz_y_m: f64,
    pub flyza_x_m: f64,
    pub flyza_y_m: f64,
    pub flyzb_x_m: f64,
    pub flyzb_y_m: f64,
    pub flyzc_x_m: f64,
    pub flyzc_y_m: f64,
    pub flyzd_x_m: f64,
    pub flyzd_y_m: f64,
    pub flyze_x_m: f64,
    pub flyze_y_m: f64,
    pub flyzf_x_m: f64,
    pub flyzf_y_m: f64,
    pub flyzg_x_m: f64,
    pub flyzg_y_m: f64,
    pub flyzh_x_m: f64,
    pub flyzh_y_m: f64,
    pub flyzi_x_m: f64,
    pub flyzi_y_m: f64,
    pub flyzj_x_m: f64,
    pub flyzj_y_m: f64,
    pub flyzk_x_m: f64,
    pub flyzk_y_m: f64,
    pub flyzl_x_m: f64,
    pub flyzl_y_m: f64,
    pub flyzm_x_m: f64,
    pub flyzm_y_m: f64,
    pub flyzn_x_m: f64,
    pub flyzn_y_m: f64,
    pub flyzo_x_m: f64,
    pub flyzo_y_m: f64,
    pub flyzp_x_m: f64,
    pub flyzp_y_m: f64,
    pub flyzq_x_m: f64,
    pub flyzq_y_m: f64,
    pub flyzr_x_m: f64,
    pub flyzr_y_m: f64,
    pub flyzs_x_m: f64,
    pub flyzs_y_m: f64,
    pub flyzt_x_m: f64,
    pub flyzt_y_m: f64,
    pub flyzu_x_m: f64,
    pub flyzu_y_m: f64,
    pub flyzv_x_m: f64,
    pub flyzv_y_m: f64,
    pub flyzw_x_m: f64,
    pub flyzw_y_m: f64,
    pub flyzx_x_m: f64,
    pub flyzx_y_m: f64,
    pub flyzy_x_m: f64,
    pub flyzy_y_m: f64,
    pub flyzz_x_m: f64,
    pub flyzz_y_m: f64,
    pub flyzza_x_m: f64,
    pub flyzza_y_m: f64,
    pub flyzzb_x_m: f64,
    pub flyzzb_y_m: f64,
    pub flyzzc_x_m: f64,
    pub flyzzc_y_m: f64,
    pub flyzzd_x_m: f64,
    pub flyzzd_y_m: f64,
    pub flyzze_x_m: f64,
    pub flyzze_y_m: f64,
    pub flyzzf_x_m: f64,
    pub flyzzf_y_m: f64,
    pub flyzzg_x_m: f64,
    pub flyzzg_y_m: f64,
    pub flyzzh_x_m: f64,
    pub flyzzh_y_m: f64,
    pub flyzzi_x_m: f64,
    pub flyzzi_y_m: f64,
    pub flyzzj_x_m: f64,
    pub flyzzj_y_m: f64,
    pub flyzzk_x_m: f64,
    pub flyzzk_y_m: f64,
    pub flyzzl_x_m: f64,
    pub flyzzl_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub catch_rate_rad_s: f64,
    pub quit_rate_rad_s: f64,
    pub true_rate_rad_s: f64,
    pub steady_rate_rad_s: f64,
    pub depart_rate_rad_s: f64,
    pub bear_rate_rad_s: f64,
    pub onward_rate_rad_s: f64,
    pub fire_rate_rad_s: f64,
    pub flip_rate_rad_s: f64,
    pub flue_rate_rad_s: f64,
    pub fly_rate_rad_s: f64,
    pub flyway_rate_rad_s: f64,
    pub flywort_rate_rad_s: f64,
    pub flywrong_rate_rad_s: f64,
    pub flyx_rate_rad_s: f64,
    pub flyy_rate_rad_s: f64,
    pub flyz_rate_rad_s: f64,
    pub flyza_rate_rad_s: f64,
    pub flyzb_rate_rad_s: f64,
    pub flyzc_rate_rad_s: f64,
    pub flyzd_rate_rad_s: f64,
    pub flyze_rate_rad_s: f64,
    pub flyzf_rate_rad_s: f64,
    pub flyzg_rate_rad_s: f64,
    pub flyzh_rate_rad_s: f64,
    pub flyzi_rate_rad_s: f64,
    pub flyzj_rate_rad_s: f64,
    pub flyzk_rate_rad_s: f64,
    pub flyzl_rate_rad_s: f64,
    pub flyzm_rate_rad_s: f64,
    pub flyzn_rate_rad_s: f64,
    pub flyzo_rate_rad_s: f64,
    pub flyzp_rate_rad_s: f64,
    pub flyzq_rate_rad_s: f64,
    pub flyzr_rate_rad_s: f64,
    pub flyzs_rate_rad_s: f64,
    pub flyzt_rate_rad_s: f64,
    pub flyzu_rate_rad_s: f64,
    pub flyzv_rate_rad_s: f64,
    pub flyzw_rate_rad_s: f64,
    pub flyzx_rate_rad_s: f64,
    pub flyzy_rate_rad_s: f64,
    pub flyzz_rate_rad_s: f64,
    pub flyzza_rate_rad_s: f64,
    pub flyzzb_rate_rad_s: f64,
    pub flyzzc_rate_rad_s: f64,
    pub flyzzd_rate_rad_s: f64,
    pub flyzze_rate_rad_s: f64,
    pub flyzzf_rate_rad_s: f64,
    pub flyzzg_rate_rad_s: f64,
    pub flyzzh_rate_rad_s: f64,
    pub flyzzi_rate_rad_s: f64,
    pub flyzzj_rate_rad_s: f64,
    pub flyzzk_rate_rad_s: f64,
    pub flyzzl_rate_rad_s: f64,
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub quit_dt_s: f64,
    pub haul_dt_s: f64,
    pub true_dt_s: f64,
    pub inch_dt_s: f64,
    pub steady_dt_s: f64,
    pub nest_dt_s: f64,
    pub depart_dt_s: f64,
    pub bear_dt_s: f64,
    pub push_dt_s: f64,
    pub alight_dt_s: f64,
    pub onward_dt_s: f64,
    pub extend_dt_s: f64,
    pub fetch_dt_s: f64,
    pub fire_dt_s: f64,
    pub flash_dt_s: f64,
    pub flick_dt_s: f64,
    pub flip_dt_s: f64,
    pub flock_dt_s: f64,
    pub flop_dt_s: f64,
    pub flue_dt_s: f64,
    pub fluid_dt_s: f64,
    pub flute_dt_s: f64,
    pub fly_dt_s: f64,
    pub flying_dt_s: f64,
    pub flyover_dt_s: f64,
    pub flyway_dt_s: f64,
    pub flywire_dt_s: f64,
    pub flywolf_dt_s: f64,
    pub flywort_dt_s: f64,
    pub flywoven_dt_s: f64,
    pub flywright_dt_s: f64,
    pub flywrong_dt_s: f64,
    pub flywrung_dt_s: f64,
    pub flywrye_dt_s: f64,
    pub flyx_dt_s: f64,
    pub flyxer_dt_s: f64,
    pub flyxest_dt_s: f64,
    pub flyy_dt_s: f64,
    pub flyz_dt_s: f64,
    pub flyza_dt_s: f64,
    pub flyzb_dt_s: f64,
    pub flyzc_dt_s: f64,
    pub flyzd_dt_s: f64,
    pub flyze_dt_s: f64,
    pub flyzf_dt_s: f64,
    pub flyzg_dt_s: f64,
    pub flyzh_dt_s: f64,
    pub flyzi_dt_s: f64,
    pub flyzj_dt_s: f64,
    pub flyzk_dt_s: f64,
    pub flyzl_dt_s: f64,
    pub flyzm_dt_s: f64,
    pub flyzn_dt_s: f64,
    pub flyzo_dt_s: f64,
    pub flyzp_dt_s: f64,
    pub flyzq_dt_s: f64,
    pub flyzr_dt_s: f64,
    pub flyzs_dt_s: f64,
    pub flyzt_dt_s: f64,
    pub flyzu_dt_s: f64,
    pub flyzv_dt_s: f64,
    pub flyzw_dt_s: f64,
    pub flyzx_dt_s: f64,
    pub flyzy_dt_s: f64,
    pub flyzz_dt_s: f64,
    pub flyzza_dt_s: f64,
    pub flyzzb_dt_s: f64,
    pub flyzzc_dt_s: f64,
    pub flyzzd_dt_s: f64,
    pub flyzze_dt_s: f64,
    pub flyzzf_dt_s: f64,
    pub flyzzg_dt_s: f64,
    pub flyzzh_dt_s: f64,
    pub flyzzi_dt_s: f64,
    pub flyzzj_dt_s: f64,
    pub flyzzk_dt_s: f64,
    pub flyzzl_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The pose after the flyzzl order leaves, or the flyzzk pose that stayed.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct FlyzzlOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub flyzzl: bool,
    pub closure_mps: f64,
}

fn flyzzk_input(inp: &FlyzzlInput) -> FlyzzkInput {
    FlyzzkInput {
        x_m: inp.x_m,
        y_m: inp.y_m,
        target_x_m: inp.target_x_m,
        target_y_m: inp.target_y_m,
        next_x_m: inp.next_x_m,
        next_y_m: inp.next_y_m,
        home_x_m: inp.home_x_m,
        home_y_m: inp.home_y_m,
        depart_x_m: inp.depart_x_m,
        depart_y_m: inp.depart_y_m,
        onward_x_m: inp.onward_x_m,
        onward_y_m: inp.onward_y_m,
        fire_x_m: inp.fire_x_m,
        fire_y_m: inp.fire_y_m,
        flip_x_m: inp.flip_x_m,
        flip_y_m: inp.flip_y_m,
        flue_x_m: inp.flue_x_m,
        flue_y_m: inp.flue_y_m,
        fly_x_m: inp.fly_x_m,
        fly_y_m: inp.fly_y_m,
        flyway_x_m: inp.flyway_x_m,
        flyway_y_m: inp.flyway_y_m,
        flywort_x_m: inp.flywort_x_m,
        flywort_y_m: inp.flywort_y_m,
        flywrong_x_m: inp.flywrong_x_m,
        flywrong_y_m: inp.flywrong_y_m,
        flyx_x_m: inp.flyx_x_m,
        flyx_y_m: inp.flyx_y_m,
        flyy_x_m: inp.flyy_x_m,
        flyy_y_m: inp.flyy_y_m,
        flyz_x_m: inp.flyz_x_m,
        flyz_y_m: inp.flyz_y_m,
        flyza_x_m: inp.flyza_x_m,
        flyza_y_m: inp.flyza_y_m,
        flyzb_x_m: inp.flyzb_x_m,
        flyzb_y_m: inp.flyzb_y_m,
        flyzc_x_m: inp.flyzc_x_m,
        flyzc_y_m: inp.flyzc_y_m,
        flyzd_x_m: inp.flyzd_x_m,
        flyzd_y_m: inp.flyzd_y_m,
        flyze_x_m: inp.flyze_x_m,
        flyze_y_m: inp.flyze_y_m,
        flyzf_x_m: inp.flyzf_x_m,
        flyzf_y_m: inp.flyzf_y_m,
        flyzg_x_m: inp.flyzg_x_m,
        flyzg_y_m: inp.flyzg_y_m,
        flyzh_x_m: inp.flyzh_x_m,
        flyzh_y_m: inp.flyzh_y_m,
        flyzi_x_m: inp.flyzi_x_m,
        flyzi_y_m: inp.flyzi_y_m,
        flyzj_x_m: inp.flyzj_x_m,
        flyzj_y_m: inp.flyzj_y_m,
        flyzk_x_m: inp.flyzk_x_m,
        flyzk_y_m: inp.flyzk_y_m,
        flyzl_x_m: inp.flyzl_x_m,
        flyzl_y_m: inp.flyzl_y_m,
        flyzm_x_m: inp.flyzm_x_m,
        flyzm_y_m: inp.flyzm_y_m,
        flyzn_x_m: inp.flyzn_x_m,
        flyzn_y_m: inp.flyzn_y_m,
        flyzo_x_m: inp.flyzo_x_m,
        flyzo_y_m: inp.flyzo_y_m,
        flyzp_x_m: inp.flyzp_x_m,
        flyzp_y_m: inp.flyzp_y_m,
        flyzq_x_m: inp.flyzq_x_m,
        flyzq_y_m: inp.flyzq_y_m,
        flyzr_x_m: inp.flyzr_x_m,
        flyzr_y_m: inp.flyzr_y_m,
        flyzs_x_m: inp.flyzs_x_m,
        flyzs_y_m: inp.flyzs_y_m,
        flyzt_x_m: inp.flyzt_x_m,
        flyzt_y_m: inp.flyzt_y_m,
        flyzu_x_m: inp.flyzu_x_m,
        flyzu_y_m: inp.flyzu_y_m,
        flyzv_x_m: inp.flyzv_x_m,
        flyzv_y_m: inp.flyzv_y_m,
        flyzw_x_m: inp.flyzw_x_m,
        flyzw_y_m: inp.flyzw_y_m,
        flyzx_x_m: inp.flyzx_x_m,
        flyzx_y_m: inp.flyzx_y_m,
        flyzy_x_m: inp.flyzy_x_m,
        flyzy_y_m: inp.flyzy_y_m,
        flyzz_x_m: inp.flyzz_x_m,
        flyzz_y_m: inp.flyzz_y_m,
        flyzza_x_m: inp.flyzza_x_m,
        flyzza_y_m: inp.flyzza_y_m,
        flyzzb_x_m: inp.flyzzb_x_m,
        flyzzb_y_m: inp.flyzzb_y_m,
        flyzzc_x_m: inp.flyzzc_x_m,
        flyzzc_y_m: inp.flyzzc_y_m,
        flyzzd_x_m: inp.flyzzd_x_m,
        flyzzd_y_m: inp.flyzzd_y_m,
        flyzze_x_m: inp.flyzze_x_m,
        flyzze_y_m: inp.flyzze_y_m,
        flyzzf_x_m: inp.flyzzf_x_m,
        flyzzf_y_m: inp.flyzzf_y_m,
        flyzzg_x_m: inp.flyzzg_x_m,
        flyzzg_y_m: inp.flyzzg_y_m,
        flyzzh_x_m: inp.flyzzh_x_m,
        flyzzh_y_m: inp.flyzzh_y_m,
        flyzzi_x_m: inp.flyzzi_x_m,
        flyzzi_y_m: inp.flyzzi_y_m,
        flyzzj_x_m: inp.flyzzj_x_m,
        flyzzj_y_m: inp.flyzzj_y_m,
        flyzzk_x_m: inp.flyzzk_x_m,
        flyzzk_y_m: inp.flyzzk_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: inp.heading_rad,
        max_speed_mps: inp.max_speed_mps,
        max_rate_rad_s: inp.max_rate_rad_s,
        catch_rate_rad_s: inp.catch_rate_rad_s,
        quit_rate_rad_s: inp.quit_rate_rad_s,
        true_rate_rad_s: inp.true_rate_rad_s,
        steady_rate_rad_s: inp.steady_rate_rad_s,
        depart_rate_rad_s: inp.depart_rate_rad_s,
        bear_rate_rad_s: inp.bear_rate_rad_s,
        onward_rate_rad_s: inp.onward_rate_rad_s,
        fire_rate_rad_s: inp.fire_rate_rad_s,
        flip_rate_rad_s: inp.flip_rate_rad_s,
        flue_rate_rad_s: inp.flue_rate_rad_s,
        fly_rate_rad_s: inp.fly_rate_rad_s,
        flyway_rate_rad_s: inp.flyway_rate_rad_s,
        flywort_rate_rad_s: inp.flywort_rate_rad_s,
        flywrong_rate_rad_s: inp.flywrong_rate_rad_s,
        flyx_rate_rad_s: inp.flyx_rate_rad_s,
        flyy_rate_rad_s: inp.flyy_rate_rad_s,
        flyz_rate_rad_s: inp.flyz_rate_rad_s,
        flyza_rate_rad_s: inp.flyza_rate_rad_s,
        flyzb_rate_rad_s: inp.flyzb_rate_rad_s,
        flyzc_rate_rad_s: inp.flyzc_rate_rad_s,
        flyzd_rate_rad_s: inp.flyzd_rate_rad_s,
        flyze_rate_rad_s: inp.flyze_rate_rad_s,
        flyzf_rate_rad_s: inp.flyzf_rate_rad_s,
        flyzg_rate_rad_s: inp.flyzg_rate_rad_s,
        flyzh_rate_rad_s: inp.flyzh_rate_rad_s,
        flyzi_rate_rad_s: inp.flyzi_rate_rad_s,
        flyzj_rate_rad_s: inp.flyzj_rate_rad_s,
        flyzk_rate_rad_s: inp.flyzk_rate_rad_s,
        flyzl_rate_rad_s: inp.flyzl_rate_rad_s,
        flyzm_rate_rad_s: inp.flyzm_rate_rad_s,
        flyzn_rate_rad_s: inp.flyzn_rate_rad_s,
        flyzo_rate_rad_s: inp.flyzo_rate_rad_s,
        flyzp_rate_rad_s: inp.flyzp_rate_rad_s,
        flyzq_rate_rad_s: inp.flyzq_rate_rad_s,
        flyzr_rate_rad_s: inp.flyzr_rate_rad_s,
        flyzs_rate_rad_s: inp.flyzs_rate_rad_s,
        flyzt_rate_rad_s: inp.flyzt_rate_rad_s,
        flyzu_rate_rad_s: inp.flyzu_rate_rad_s,
        flyzv_rate_rad_s: inp.flyzv_rate_rad_s,
        flyzw_rate_rad_s: inp.flyzw_rate_rad_s,
        flyzx_rate_rad_s: inp.flyzx_rate_rad_s,
        flyzy_rate_rad_s: inp.flyzy_rate_rad_s,
        flyzz_rate_rad_s: inp.flyzz_rate_rad_s,
        flyzza_rate_rad_s: inp.flyzza_rate_rad_s,
        flyzzb_rate_rad_s: inp.flyzzb_rate_rad_s,
        flyzzc_rate_rad_s: inp.flyzzc_rate_rad_s,
        flyzzd_rate_rad_s: inp.flyzzd_rate_rad_s,
        flyzze_rate_rad_s: inp.flyzze_rate_rad_s,
        flyzzf_rate_rad_s: inp.flyzzf_rate_rad_s,
        flyzzg_rate_rad_s: inp.flyzzg_rate_rad_s,
        flyzzh_rate_rad_s: inp.flyzzh_rate_rad_s,
        flyzzi_rate_rad_s: inp.flyzzi_rate_rad_s,
        flyzzj_rate_rad_s: inp.flyzzj_rate_rad_s,
        flyzzk_rate_rad_s: inp.flyzzk_rate_rad_s,
        dt_s: inp.dt_s,
        next_dt_s: inp.next_dt_s,
        catch_dt_s: inp.catch_dt_s,
        press_dt_s: inp.press_dt_s,
        quit_dt_s: inp.quit_dt_s,
        haul_dt_s: inp.haul_dt_s,
        true_dt_s: inp.true_dt_s,
        inch_dt_s: inp.inch_dt_s,
        steady_dt_s: inp.steady_dt_s,
        nest_dt_s: inp.nest_dt_s,
        depart_dt_s: inp.depart_dt_s,
        bear_dt_s: inp.bear_dt_s,
        push_dt_s: inp.push_dt_s,
        alight_dt_s: inp.alight_dt_s,
        onward_dt_s: inp.onward_dt_s,
        extend_dt_s: inp.extend_dt_s,
        fetch_dt_s: inp.fetch_dt_s,
        fire_dt_s: inp.fire_dt_s,
        flash_dt_s: inp.flash_dt_s,
        flick_dt_s: inp.flick_dt_s,
        flip_dt_s: inp.flip_dt_s,
        flock_dt_s: inp.flock_dt_s,
        flop_dt_s: inp.flop_dt_s,
        flue_dt_s: inp.flue_dt_s,
        fluid_dt_s: inp.fluid_dt_s,
        flute_dt_s: inp.flute_dt_s,
        fly_dt_s: inp.fly_dt_s,
        flying_dt_s: inp.flying_dt_s,
        flyover_dt_s: inp.flyover_dt_s,
        flyway_dt_s: inp.flyway_dt_s,
        flywire_dt_s: inp.flywire_dt_s,
        flywolf_dt_s: inp.flywolf_dt_s,
        flywort_dt_s: inp.flywort_dt_s,
        flywoven_dt_s: inp.flywoven_dt_s,
        flywright_dt_s: inp.flywright_dt_s,
        flywrong_dt_s: inp.flywrong_dt_s,
        flywrung_dt_s: inp.flywrung_dt_s,
        flywrye_dt_s: inp.flywrye_dt_s,
        flyx_dt_s: inp.flyx_dt_s,
        flyxer_dt_s: inp.flyxer_dt_s,
        flyxest_dt_s: inp.flyxest_dt_s,
        flyy_dt_s: inp.flyy_dt_s,
        flyz_dt_s: inp.flyz_dt_s,
        flyza_dt_s: inp.flyza_dt_s,
        flyzb_dt_s: inp.flyzb_dt_s,
        flyzc_dt_s: inp.flyzc_dt_s,
        flyzd_dt_s: inp.flyzd_dt_s,
        flyze_dt_s: inp.flyze_dt_s,
        flyzf_dt_s: inp.flyzf_dt_s,
        flyzg_dt_s: inp.flyzg_dt_s,
        flyzh_dt_s: inp.flyzh_dt_s,
        flyzi_dt_s: inp.flyzi_dt_s,
        flyzj_dt_s: inp.flyzj_dt_s,
        flyzk_dt_s: inp.flyzk_dt_s,
        flyzl_dt_s: inp.flyzl_dt_s,
        flyzm_dt_s: inp.flyzm_dt_s,
        flyzn_dt_s: inp.flyzn_dt_s,
        flyzo_dt_s: inp.flyzo_dt_s,
        flyzp_dt_s: inp.flyzp_dt_s,
        flyzq_dt_s: inp.flyzq_dt_s,
        flyzr_dt_s: inp.flyzr_dt_s,
        flyzs_dt_s: inp.flyzs_dt_s,
        flyzt_dt_s: inp.flyzt_dt_s,
        flyzu_dt_s: inp.flyzu_dt_s,
        flyzv_dt_s: inp.flyzv_dt_s,
        flyzw_dt_s: inp.flyzw_dt_s,
        flyzx_dt_s: inp.flyzx_dt_s,
        flyzy_dt_s: inp.flyzy_dt_s,
        flyzz_dt_s: inp.flyzz_dt_s,
        flyzza_dt_s: inp.flyzza_dt_s,
        flyzzb_dt_s: inp.flyzzb_dt_s,
        flyzzc_dt_s: inp.flyzzc_dt_s,
        flyzzd_dt_s: inp.flyzzd_dt_s,
        flyzze_dt_s: inp.flyzze_dt_s,
        flyzzf_dt_s: inp.flyzzf_dt_s,
        flyzzg_dt_s: inp.flyzzg_dt_s,
        flyzzh_dt_s: inp.flyzzh_dt_s,
        flyzzi_dt_s: inp.flyzzi_dt_s,
        flyzzj_dt_s: inp.flyzzj_dt_s,
        flyzzk_dt_s: inp.flyzzk_dt_s,
        radius_m: inp.radius_m,
        current_soc: inp.current_soc,
        headwind_factor: inp.headwind_factor,
    }
}

fn stayed(handed: &FlyzzkOutput) -> FlyzzlOutput {
    FlyzzlOutput {
        x_m: handed.x_m,
        y_m: handed.y_m,
        heading_rad: handed.heading_rad,
        applied_rad: 0.0,
        speed_mps: 0.0,
        remaining_m: handed.remaining_m,
        flyzzl: false,
        closure_mps: 0.0,
    }
}

/// Leaves the flyzzk pose only when the next leg still fits.
pub fn patrol_flyzzl(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &FlyzzlInput,
    next: &[SectorCandidate],
) -> Result<FlyzzlOutput, String> {
    let handed = patrol_flyzzk(gate, score, &flyzzk_input(inp), next)?;
    if !handed.flyzzk {
        return Ok(stayed(&handed));
    }
    let pose = CapturePose {
        x_m: handed.x_m,
        y_m: handed.y_m,
    };
    let leg = evaluate_capture(&CaptureInput {
        pose,
        target: CapturePose {
            x_m: inp.flyzzl_x_m,
            y_m: inp.flyzzl_y_m,
        },
        radius_m: inp.radius_m,
    })
    .map_err(str::to_string)?;
    let home = evaluate_capture(&CaptureInput {
        pose: CapturePose {
            x_m: inp.flyzzl_x_m,
            y_m: inp.flyzzl_y_m,
        },
        target: CapturePose {
            x_m: inp.home_x_m,
            y_m: inp.home_y_m,
        },
        radius_m: inp.radius_m,
    })
    .map_err(str::to_string)?;
    let trip = evaluate_round_trip(
        gate,
        &RoundTripInput {
            leg_m: leg.distance_m,
            home_m: home.distance_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )
    .map_err(str::to_string)?;
    if trip.decision != PatrolBatteryDecision::ContinuePatrol {
        return Ok(stayed(&handed));
    }
    let dashed = patrol_dash(&DashInput {
        x_m: handed.x_m,
        y_m: handed.y_m,
        target_x_m: inp.flyzzl_x_m,
        target_y_m: inp.flyzzl_y_m,
        hold_rad: inp.hold_rad,
        heading_rad: handed.heading_rad,
        max_speed_mps: inp.max_speed_mps,
        max_rate_rad_s: inp.flyzzl_rate_rad_s,
        dt_s: inp.flyzzl_dt_s,
        radius_m: inp.radius_m,
    })?;
    let (vx_mps, vy_mps) = if dashed.remaining_m == 0.0 || dashed.speed_mps == 0.0 {
        (0.0, 0.0)
    } else {
        let scale = dashed.speed_mps / dashed.remaining_m;
        (
            (inp.flyzzl_x_m - dashed.x_m) * scale,
            (inp.flyzzl_y_m - dashed.y_m) * scale,
        )
    };
    let closing = evaluate_closure(&ClosureInput {
        pose: ClosurePose {
            x_m: dashed.x_m,
            y_m: dashed.y_m,
        },
        target: ClosurePose {
            x_m: inp.flyzzl_x_m,
            y_m: inp.flyzzl_y_m,
        },
        vx_mps,
        vy_mps,
    })
    .map_err(str::to_string)?;
    Ok(FlyzzlOutput {
        x_m: dashed.x_m,
        y_m: dashed.y_m,
        heading_rad: dashed.heading_rad,
        applied_rad: dashed.applied_rad,
        speed_mps: dashed.speed_mps,
        remaining_m: dashed.remaining_m,
        flyzzl: true,
        closure_mps: closing.closure_mps,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn gate() -> BatteryGateConfig {
        BatteryGateConfig {
            min_reserve_soc: 0.20,
            emergency_soc: 0.10,
            soc_per_meter: 0.001,
        }
    }

    fn score() -> SectorScorerConfig {
        SectorScorerConfig {
            staleness_weight: 2.0,
            priority_weight: 10.0,
            distance_penalty: 0.5,
        }
    }

    fn juicy() -> SectorCandidate {
        SectorCandidate {
            sector_id: 2,
            age_s: 10.0,
            priority: 10.0,
            distance_m: 1.0,
        }
    }

    fn fitting() -> FlyzzlInput {
        FlyzzlInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: 10.0,
            target_y_m: 0.0,
            next_x_m: 8.0,
            next_y_m: 10.0,
            home_x_m: 8.0,
            home_y_m: 0.0,
            depart_x_m: 18.0,
            depart_y_m: 0.0,
            onward_x_m: 28.0,
            onward_y_m: 0.0,
            fire_x_m: 38.0,
            fire_y_m: 0.0,
            flip_x_m: 48.0,
            flip_y_m: 0.0,
            flue_x_m: 58.0,
            flue_y_m: 0.0,
            fly_x_m: 68.0,
            fly_y_m: 0.0,
            flyway_x_m: 78.0,
            flyway_y_m: 0.0,
            flywort_x_m: 88.0,
            flywort_y_m: 0.0,
            flywrong_x_m: 98.0,
            flywrong_y_m: 0.0,
            flyx_x_m: 108.0,
            flyx_y_m: 0.0,
            flyy_x_m: 118.0,
            flyy_y_m: 0.0,
            flyz_x_m: 128.0,
            flyz_y_m: 0.0,
            flyza_x_m: 138.0,
            flyza_y_m: 0.0,
            flyzb_x_m: 148.0,
            flyzb_y_m: 0.0,
            flyzc_x_m: 158.0,
            flyzc_y_m: 0.0,
            flyzd_x_m: 168.0,
            flyzd_y_m: 0.0,
            flyze_x_m: 178.0,
            flyze_y_m: 0.0,
            flyzf_x_m: 188.0,
            flyzf_y_m: 0.0,
            flyzg_x_m: 198.0,
            flyzg_y_m: 0.0,
            flyzh_x_m: 208.0,
            flyzh_y_m: 0.0,
            flyzi_x_m: 218.0,
            flyzi_y_m: 0.0,
            flyzj_x_m: 228.0,
            flyzj_y_m: 0.0,
            flyzk_x_m: 238.0,
            flyzk_y_m: 0.0,
            flyzl_x_m: 248.0,
            flyzl_y_m: 0.0,
            flyzm_x_m: 258.0,
            flyzm_y_m: 0.0,
            flyzn_x_m: 268.0,
            flyzn_y_m: 0.0,
            flyzo_x_m: 278.0,
            flyzo_y_m: 0.0,
            flyzp_x_m: 288.0,
            flyzp_y_m: 0.0,
            flyzq_x_m: 298.0,
            flyzq_y_m: 0.0,
            flyzr_x_m: 308.0,
            flyzr_y_m: 0.0,
            flyzs_x_m: 318.0,
            flyzs_y_m: 0.0,
            flyzt_x_m: 328.0,
            flyzt_y_m: 0.0,
            flyzu_x_m: 338.0,
            flyzu_y_m: 0.0,
            flyzv_x_m: 348.0,
            flyzv_y_m: 0.0,
            flyzw_x_m: 358.0,
            flyzw_y_m: 0.0,
            flyzx_x_m: 368.0,
            flyzx_y_m: 0.0,
            flyzy_x_m: 378.0,
            flyzy_y_m: 0.0,
            flyzz_x_m: 388.0,
            flyzz_y_m: 0.0,
            flyzza_x_m: 398.0,
            flyzza_y_m: 0.0,
            flyzzb_x_m: 408.0,
            flyzzb_y_m: 0.0,
            flyzzc_x_m: 417.0,
            flyzzc_y_m: 0.0,
            flyzzd_x_m: 419.0,
            flyzzd_y_m: 0.0,
            flyzze_x_m: 421.0,
            flyzze_y_m: 0.0,
            flyzzf_x_m: 423.0,
            flyzzf_y_m: 0.0,
            flyzzg_x_m: 425.0,
            flyzzg_y_m: 0.0,
            flyzzh_x_m: 427.0,
            flyzzh_y_m: 0.0,
            flyzzi_x_m: 429.0,
            flyzzi_y_m: 0.0,
            flyzzj_x_m: 431.0,
            flyzzj_y_m: 0.0,
            flyzzk_x_m: 433.0,
            flyzzk_y_m: 0.0,
            flyzzl_x_m: 435.0,
            flyzzl_y_m: 0.0,
            hold_rad: 0.0,
            heading_rad: 0.2,
            max_speed_mps: 4.0,
            max_rate_rad_s: 1.0,
            catch_rate_rad_s: 1.0,
            quit_rate_rad_s: 1.0,
            true_rate_rad_s: 1.0,
            steady_rate_rad_s: 1.0,
            depart_rate_rad_s: 1.0,
            bear_rate_rad_s: 1.0,
            onward_rate_rad_s: 1.0,
            fire_rate_rad_s: 1.0,
            flip_rate_rad_s: 1.0,
            flue_rate_rad_s: 1.0,
            fly_rate_rad_s: 1.0,
            flyway_rate_rad_s: 1.0,
            flywort_rate_rad_s: 1.0,
            flywrong_rate_rad_s: 1.0,
            flyx_rate_rad_s: 1.0,
            flyy_rate_rad_s: 1.0,
            flyz_rate_rad_s: 1.0,
            flyza_rate_rad_s: 1.0,
            flyzb_rate_rad_s: 1.0,
            flyzc_rate_rad_s: 1.0,
            flyzd_rate_rad_s: 1.0,
            flyze_rate_rad_s: 1.0,
            flyzf_rate_rad_s: 1.0,
            flyzg_rate_rad_s: 1.0,
            flyzh_rate_rad_s: 1.0,
            flyzi_rate_rad_s: 1.0,
            flyzj_rate_rad_s: 1.0,
            flyzk_rate_rad_s: 1.0,
            flyzl_rate_rad_s: 1.0,
            flyzm_rate_rad_s: 1.0,
            flyzn_rate_rad_s: 1.0,
            flyzo_rate_rad_s: 1.0,
            flyzp_rate_rad_s: 1.0,
            flyzq_rate_rad_s: 1.0,
            flyzr_rate_rad_s: 1.0,
            flyzs_rate_rad_s: 1.0,
            flyzt_rate_rad_s: 1.0,
            flyzu_rate_rad_s: 1.0,
            flyzv_rate_rad_s: 1.0,
            flyzw_rate_rad_s: 1.0,
            flyzx_rate_rad_s: 1.0,
            flyzy_rate_rad_s: 1.0,
            flyzz_rate_rad_s: 1.0,
            flyzza_rate_rad_s: 1.0,
            flyzzb_rate_rad_s: 1.0,
            flyzzc_rate_rad_s: 1.0,
            flyzzd_rate_rad_s: 1.0,
            flyzze_rate_rad_s: 1.0,
            flyzzf_rate_rad_s: 1.0,
            flyzzg_rate_rad_s: 1.0,
            flyzzh_rate_rad_s: 1.0,
            flyzzi_rate_rad_s: 1.0,
            flyzzj_rate_rad_s: 1.0,
            flyzzk_rate_rad_s: 1.0,
            flyzzl_rate_rad_s: 1.0,
            dt_s: 2.0,
            next_dt_s: 1.0,
            catch_dt_s: 1.0,
            press_dt_s: 2.0,
            quit_dt_s: 1.0,
            haul_dt_s: 1.0,
            true_dt_s: 1.0,
            inch_dt_s: 1.0,
            steady_dt_s: 1.0,
            nest_dt_s: 1.0,
            depart_dt_s: 1.0,
            bear_dt_s: 1.0,
            push_dt_s: 1.0,
            alight_dt_s: 1.0,
            onward_dt_s: 1.0,
            extend_dt_s: 1.0,
            fetch_dt_s: 1.0,
            fire_dt_s: 1.0,
            flash_dt_s: 1.0,
            flick_dt_s: 1.0,
            flip_dt_s: 1.0,
            flock_dt_s: 1.0,
            flop_dt_s: 1.0,
            flue_dt_s: 1.0,
            fluid_dt_s: 1.0,
            flute_dt_s: 1.0,
            fly_dt_s: 1.0,
            flying_dt_s: 1.0,
            flyover_dt_s: 1.0,
            flyway_dt_s: 1.0,
            flywire_dt_s: 1.0,
            flywolf_dt_s: 1.0,
            flywort_dt_s: 1.0,
            flywoven_dt_s: 1.0,
            flywright_dt_s: 1.0,
            flywrong_dt_s: 1.0,
            flywrung_dt_s: 1.0,
            flywrye_dt_s: 1.0,
            flyx_dt_s: 1.0,
            flyxer_dt_s: 1.0,
            flyxest_dt_s: 1.0,
            flyy_dt_s: 1.0,
            flyz_dt_s: 1.0,
            flyza_dt_s: 1.0,
            flyzb_dt_s: 1.0,
            flyzc_dt_s: 1.0,
            flyzd_dt_s: 1.0,
            flyze_dt_s: 1.0,
            flyzf_dt_s: 1.0,
            flyzg_dt_s: 1.0,
            flyzh_dt_s: 1.0,
            flyzi_dt_s: 1.0,
            flyzj_dt_s: 1.0,
            flyzk_dt_s: 1.0,
            flyzl_dt_s: 1.0,
            flyzm_dt_s: 1.0,
            flyzn_dt_s: 1.0,
            flyzo_dt_s: 1.0,
            flyzp_dt_s: 1.0,
            flyzq_dt_s: 1.0,
            flyzr_dt_s: 1.0,
            flyzs_dt_s: 1.0,
            flyzt_dt_s: 1.0,
            flyzu_dt_s: 1.0,
            flyzv_dt_s: 1.0,
            flyzw_dt_s: 1.0,
            flyzx_dt_s: 1.0,
            flyzy_dt_s: 1.0,
            flyzz_dt_s: 1.0,
            flyzza_dt_s: 1.0,
            flyzzb_dt_s: 1.0,
            flyzzc_dt_s: 1.0,
            flyzzd_dt_s: 1.0,
            flyzze_dt_s: 1.0,
            flyzzf_dt_s: 1.0,
            flyzzg_dt_s: 1.0,
            flyzzh_dt_s: 1.0,
            flyzzi_dt_s: 1.0,
            flyzzj_dt_s: 1.0,
            flyzzk_dt_s: 1.0,
            flyzzl_dt_s: 1.0,
            radius_m: 1.0,
            current_soc: 0.80,
            headwind_factor: 1.0,
        }
    }

    fn sample(
        press_dt: f64,
        onward_x: f64,
        onward_dt: f64,
        extend_dt: f64,
        fetch_dt: f64,
        fire_x: f64,
        fire_dt: f64,
        flash_dt: f64,
        flick_dt: f64,
        flip_x: f64,
        flip_dt: f64,
        flock_dt: f64,
        flop_dt: f64,
        flue_x: f64,
        flue_dt: f64,
        fluid_dt: f64,
        flute_dt: f64,
        fly_x: f64,
        fly_dt: f64,
        flying_dt: f64,
        flyover_dt: f64,
        flyway_x: f64,
        flyway_dt: f64,
        flywire_dt: f64,
        flywolf_dt: f64,
        flywort_x: f64,
        flywort_dt: f64,
        flywoven_dt: f64,
        flywright_dt: f64,
        flywrong_x: f64,
        flywrong_dt: f64,
        flywrung_dt: f64,
        flywrye_dt: f64,
        flyx_x: f64,
        flyx_dt: f64,
        flyxer_dt: f64,
        flyxest_dt: f64,
        flyy_x: f64,
        flyy_dt: f64,
        flyz_x: f64,
        flyz_dt: f64,
    ) -> FlyzzlInput {
        let mut order = fitting();
        order.onward_x_m = onward_x;
        order.fire_x_m = fire_x;
        order.flip_x_m = flip_x;
        order.flue_x_m = flue_x;
        order.fly_x_m = fly_x;
        order.flyway_x_m = flyway_x;
        order.flywort_x_m = flywort_x;
        order.flywrong_x_m = flywrong_x;
        order.flyx_x_m = flyx_x;
        order.flyy_x_m = flyy_x;
        order.flyz_x_m = flyz_x;
        order.press_dt_s = press_dt;
        order.onward_dt_s = onward_dt;
        order.extend_dt_s = extend_dt;
        order.fetch_dt_s = fetch_dt;
        order.fire_dt_s = fire_dt;
        order.flash_dt_s = flash_dt;
        order.flick_dt_s = flick_dt;
        order.flip_dt_s = flip_dt;
        order.flock_dt_s = flock_dt;
        order.flop_dt_s = flop_dt;
        order.flue_dt_s = flue_dt;
        order.fluid_dt_s = fluid_dt;
        order.flute_dt_s = flute_dt;
        order.fly_dt_s = fly_dt;
        order.flying_dt_s = flying_dt;
        order.flyover_dt_s = flyover_dt;
        order.flyway_dt_s = flyway_dt;
        order.flywire_dt_s = flywire_dt;
        order.flywolf_dt_s = flywolf_dt;
        order.flywort_dt_s = flywort_dt;
        order.flywoven_dt_s = flywoven_dt;
        order.flywright_dt_s = flywright_dt;
        order.flywrong_dt_s = flywrong_dt;
        order.flywrung_dt_s = flywrung_dt;
        order.flywrye_dt_s = flywrye_dt;
        order.flyx_dt_s = flyx_dt;
        order.flyxer_dt_s = flyxer_dt;
        order.flyxest_dt_s = flyxest_dt;
        order.flyy_dt_s = flyy_dt;
        order.flyz_dt_s = flyz_dt;
        order
    }

    #[test]
    fn a_fitting_leg_leaves_the_handed_station() {
        let out = patrol_flyzzl(
            &gate(),
            &score(),
            &sample(
                2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0,
                1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0,
                1.0, 108.0, 1.0, 1.0, 1.0, 118.0, 1.0, 128.0, 1.0,
            ),
            &[juicy()],
        )
        .unwrap();
        assert!(out.flyzzl && (out.x_m - 268.0).abs() < 1e-12);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.speed_mps - 4.0).abs() < 1e-12 && (out.remaining_m - 167.0).abs() < 1e-12);
        assert!((out.closure_mps - 4.0).abs() < 1e-12);
        assert!(out.heading_rad.abs() < 1e-12 && out.applied_rad.abs() < 1e-12);
    }

    #[test]
    fn a_leg_that_does_not_fit_stays_on_the_flyzzk_pose() {
        let mut order = sample(
            2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0,
            1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0,
            1.0, 108.0, 1.0, 1.0, 1.0, 118.0, 1.0, 128.0, 1.0,
        );
        order.flyzzl_x_m = 608.0;
        order.flyzzl_dt_s = 0.0;
        let out = patrol_flyzzl(&gate(), &score(), &order, &[juicy()]).unwrap();
        assert!(!out.flyzzl);
        assert!((out.x_m - 264.0).abs() < 1e-12 && (out.speed_mps - 0.0).abs() < 1e-12);
        assert!(out.closure_mps.abs() < 1e-12);
    }

    #[test]
    fn a_return_from_the_flyzzl_point_stays_when_the_pose_return_would_fit() {
        let mut order = sample(
            2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0,
            1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0,
            1.0, 108.0, 1.0, 1.0, 1.0, 118.0, 1.0, 128.0, 1.0,
        );
        order.flyzzl_x_m = 436.0;
        let out = patrol_flyzzl(&gate(), &score(), &order, &[juicy()]).unwrap();
        assert!(!out.flyzzl);
        assert!((out.x_m - 264.0).abs() < 1e-12 && (out.speed_mps - 0.0).abs() < 1e-12);
        assert!(out.closure_mps.abs() < 1e-12);
    }

    #[test]
    fn a_flyzzk_false_sample_stays_on_the_earlier_pose() {
        let out = patrol_flyzzl(
            &gate(),
            &score(),
            &sample(
                2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0,
                1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0,
                1.0, 108.0, 1.0, 1.0, 1.0, 118.0, 1.0, 608.0, 0.0,
            ),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.flyzzl);
        assert!((out.x_m - 112.0).abs() < 1e-12 && (out.speed_mps - 0.0).abs() < 1e-12);
        assert!(out.closure_mps.abs() < 1e-12);
    }

    #[test]
    fn a_refused_hand_stays_on_the_previous_station() {
        let out = patrol_flyzzl(
            &gate(),
            &score(),
            &sample(
                2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0,
                1.0, 68.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0, 0.0, 88.0, 0.0, 0.0, 0.0, 98.0, 0.0,
                0.0, 0.0, 108.0, 0.0, 0.0, 0.0, 118.0, 0.0, 128.0, 1.0,
            ),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.flyzzl);
        assert!((out.x_m - 68.0).abs() < 1e-12 && (out.speed_mps - 0.0).abs() < 1e-12);
        assert!(out.closure_mps.abs() < 1e-12);
    }

    #[test]
    fn a_shortfall_stays_and_accepts_a_zero_flyzzl() {
        let mut held = sample(
            1.0, 28.0, 0.0, 0.0, 0.0, 38.0, 0.0, 0.0, 0.0, 48.0, 0.0, 0.0, 0.0, 58.0, 0.0, 0.0,
            0.0, 68.0, 0.0, 0.0, 0.0, 78.0, 0.0, 0.0, 0.0, 88.0, 0.0, 0.0, 0.0, 98.0, 0.0, 0.0,
            0.0, 108.0, 0.0, 0.0, 0.0, 118.0, 0.0, 128.0, 0.0,
        );
        held.haul_dt_s = 0.0;
        held.inch_dt_s = 0.0;
        held.nest_dt_s = 0.0;
        held.depart_dt_s = 0.0;
        held.push_dt_s = 0.0;
        held.alight_dt_s = 0.0;
        held.flyzzl_dt_s = 0.0;
        let out = patrol_flyzzl(&gate(), &score(), &held, &[juicy()]).unwrap();
        assert!(!out.flyzzl);
        assert!((out.y_m - 8.0).abs() < 1e-12 && (out.speed_mps - 0.0).abs() < 1e-12);
        assert!(out.closure_mps.abs() < 1e-12);
    }

    #[test]
    fn a_zero_flyzzl_on_a_fitting_leg_is_rejected() {
        let mut order = sample(
            2.0, 28.0, 1.0, 1.0, 1.0, 38.0, 1.0, 1.0, 1.0, 48.0, 1.0, 1.0, 1.0, 58.0, 1.0, 1.0,
            1.0, 68.0, 1.0, 1.0, 1.0, 78.0, 1.0, 1.0, 1.0, 88.0, 1.0, 1.0, 1.0, 98.0, 1.0, 1.0,
            1.0, 108.0, 1.0, 1.0, 1.0, 118.0, 1.0, 128.0, 1.0,
        );
        order.flyzzl_dt_s = 0.0;
        let err = patrol_flyzzl(&gate(), &score(), &order, &[juicy()]).unwrap_err();
        assert!(err.contains("dt_s"));
    }
}
