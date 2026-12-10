//! An arrival on the outbound order hands that station.

use crate::patrol_alight::{patrol_alight, AlightInput};
use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_handoff::{patrol_handoff, HandoffInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

/// Current pose, both old targets, home, the new order, caps, and a tick for each step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClaimInput {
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
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// Pose on the order, plus the station the handoff chose.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct ClaimOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub remaining_m: f64,
    pub departed: bool,
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub score: Option<f64>,
}

/// Hands the station only when the outbound order was taken and finished.
pub fn patrol_claim(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &ClaimInput,
    next: &[SectorCandidate],
) -> Result<ClaimOutput, String> {
    let alit = patrol_alight(
        gate,
        score,
        &AlightInput {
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
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
        next,
    )?;
    let (switch, sector_id, sector_score) = if alit.departed && alit.remaining_m == 0.0 {
        let handed = patrol_handoff(
            &HandoffInput {
                x_m: alit.x_m,
                y_m: alit.y_m,
                target_x_m: inp.depart_x_m,
                target_y_m: inp.depart_y_m,
                radius_m: inp.radius_m,
            },
            score,
            next,
        )?;
        (handed.switch, handed.sector_id, handed.score)
    } else {
        (false, None, None)
    };
    Ok(ClaimOutput {
        x_m: alit.x_m,
        y_m: alit.y_m,
        heading_rad: alit.heading_rad,
        remaining_m: alit.remaining_m,
        departed: alit.departed,
        switch,
        sector_id,
        score: sector_score,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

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

    fn sample(
        press_dt: f64,
        haul_dt: f64,
        inch_dt: f64,
        nest_dt: f64,
        depart_x: f64,
        depart_dt: f64,
        push_dt: f64,
        alight_dt: f64,
    ) -> ClaimInput {
        ClaimInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: 10.0,
            target_y_m: 0.0,
            next_x_m: 8.0,
            next_y_m: 10.0,
            home_x_m: 8.0,
            home_y_m: 0.0,
            depart_x_m: depart_x,
            depart_y_m: 0.0,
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
            dt_s: 2.0,
            next_dt_s: 1.0,
            catch_dt_s: 1.0,
            press_dt_s: press_dt,
            quit_dt_s: 1.0,
            haul_dt_s: haul_dt,
            true_dt_s: 1.0,
            inch_dt_s: inch_dt,
            steady_dt_s: 1.0,
            nest_dt_s: nest_dt,
            depart_dt_s: depart_dt,
            bear_dt_s: 1.0,
            push_dt_s: push_dt,
            alight_dt_s: alight_dt,
            radius_m: 1.0,
            current_soc: 0.80,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn an_outbound_arrival_hands_the_station() {
        let out = patrol_claim(
            &gate(),
            &score(),
            &sample(2.0, 1.0, 1.0, 1.0, 18.0, 1.0, 1.0, 1.0),
            &[juicy()],
        )
        .unwrap();
        assert!(out.departed);
        assert!(out.switch);
        assert!((out.x_m - 18.0).abs() < 1e-12);
        assert!((out.y_m - 0.0).abs() < 1e-12);
        assert!((out.remaining_m - 0.0).abs() < 1e-12);
        assert!(out.heading_rad.abs() < 1e-12);
        assert_eq!(out.sector_id, Some(2));
        assert!((out.score.unwrap() - 119.5).abs() < 1e-12);
    }

    #[test]
    fn a_refused_leg_on_home_does_not_hand_a_station() {
        let out = patrol_claim(
            &gate(),
            &score(),
            &sample(2.0, 1.0, 1.0, 1.0, 608.0, 0.0, 0.0, 0.0),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.departed);
        assert!(!out.switch);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.remaining_m - 0.0).abs() < 1e-12);
        assert!((out.heading_rad - (FRAC_PI_2 - 3.0)).abs() < 1e-12);
        assert_eq!(out.sector_id, None);
    }

    #[test]
    fn a_shortfall_does_not_hand_a_station() {
        let out = patrol_claim(
            &gate(),
            &score(),
            &sample(1.0, 0.0, 0.0, 0.0, 18.0, 0.0, 0.0, 0.0),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.departed);
        assert!(!out.switch);
        assert!((out.y_m - 8.0).abs() < 1e-12);
        assert_eq!(out.sector_id, None);
        assert_eq!(out.score, None);
    }
}
