//! A sector switch only when the extra step arrives on the leg it flew.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_handoff::{patrol_handoff, HandoffInput};
use crate::patrol_press::{patrol_press, PressInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

/// Current pose, both targets, home, caps, and a tick for the walk, the yaw, and the step.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BerthInput {
    pub x_m: f64,
    pub y_m: f64,
    pub target_x_m: f64,
    pub target_y_m: f64,
    pub next_x_m: f64,
    pub next_y_m: f64,
    pub home_x_m: f64,
    pub home_y_m: f64,
    pub hold_rad: f64,
    pub heading_rad: f64,
    pub max_speed_mps: f64,
    pub max_rate_rad_s: f64,
    pub catch_rate_rad_s: f64,
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub catch_dt_s: f64,
    pub press_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The press result, plus a sector switch only if that step arrived.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BerthOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub took_new: bool,
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub sector_score: Option<f64>,
}

/// Presses, then scores a handoff only when that step arrived.
pub fn patrol_berth(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &BerthInput,
    next: &[SectorCandidate],
) -> Result<BerthOutput, String> {
    let pressed = patrol_press(
        gate,
        &PressInput {
            x_m: inp.x_m,
            y_m: inp.y_m,
            target_x_m: inp.target_x_m,
            target_y_m: inp.target_y_m,
            next_x_m: inp.next_x_m,
            next_y_m: inp.next_y_m,
            home_x_m: inp.home_x_m,
            home_y_m: inp.home_y_m,
            hold_rad: inp.hold_rad,
            heading_rad: inp.heading_rad,
            max_speed_mps: inp.max_speed_mps,
            max_rate_rad_s: inp.max_rate_rad_s,
            catch_rate_rad_s: inp.catch_rate_rad_s,
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            catch_dt_s: inp.catch_dt_s,
            press_dt_s: inp.press_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )?;
    let (aim_x, aim_y) = if pressed.took_new {
        (inp.next_x_m, inp.next_y_m)
    } else {
        (inp.target_x_m, inp.target_y_m)
    };
    let (switch, sector_id, sector_score) = if pressed.captured {
        let handed = patrol_handoff(
            &HandoffInput {
                x_m: pressed.x_m,
                y_m: pressed.y_m,
                target_x_m: aim_x,
                target_y_m: aim_y,
                radius_m: inp.radius_m,
            },
            score,
            next,
        )?;
        (handed.switch, handed.sector_id, handed.score)
    } else {
        (false, None, None)
    };
    Ok(BerthOutput {
        x_m: pressed.x_m,
        y_m: pressed.y_m,
        heading_rad: pressed.heading_rad,
        speed_mps: pressed.speed_mps,
        remaining_m: pressed.remaining_m,
        captured: pressed.captured,
        took_new: pressed.took_new,
        switch,
        sector_id,
        sector_score,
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

    fn sample(
        target_x: f64,
        next_x: f64,
        next_y: f64,
        home_y: f64,
        soc: f64,
        press_dt: f64,
    ) -> BerthInput {
        BerthInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: target_x,
            target_y_m: 0.0,
            next_x_m: next_x,
            next_y_m: next_y,
            home_x_m: 0.0,
            home_y_m: home_y,
            hold_rad: 0.0,
            heading_rad: 0.2,
            max_speed_mps: 4.0,
            max_rate_rad_s: 1.0,
            catch_rate_rad_s: 1.0,
            dt_s: 2.0,
            next_dt_s: 1.0,
            catch_dt_s: 1.0,
            press_dt_s: press_dt,
            radius_m: 1.0,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn a_short_new_leg_does_not_switch() {
        let out = patrol_berth(
            &gate(),
            &score(),
            &sample(10.0, 8.0, 10.0, 0.0, 0.80, 1.0),
            &[juicy()],
        )
        .unwrap();
        assert!(out.took_new);
        assert!((out.y_m - 8.0).abs() < 1e-12);
        assert!(!out.captured);
        assert!(!out.switch);
    }

    #[test]
    fn arriving_on_the_new_order_switches() {
        let out = patrol_berth(
            &gate(),
            &score(),
            &sample(10.0, 8.0, 10.0, 0.0, 0.80, 2.0),
            &[juicy()],
        )
        .unwrap();
        assert!(out.took_new);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 10.0).abs() < 1e-12);
        assert!(out.captured);
        assert!(out.switch);
        assert_eq!(out.sector_id, Some(2));
        assert!((out.sector_score.unwrap() - 119.5).abs() < 1e-12);
    }

    #[test]
    fn arriving_on_the_old_leg_switches() {
        let out = patrol_berth(
            &gate(),
            &score(),
            &sample(10.0, 100.0, 0.0, 50.0, 0.30, 1.0),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.took_new);
        assert!((out.x_m - 10.0).abs() < 1e-12);
        assert!(out.captured);
        assert!(out.switch);
        assert_eq!(out.sector_id, Some(2));
    }

    #[test]
    fn a_hold_does_not_switch() {
        let out = patrol_berth(
            &gate(),
            &score(),
            &sample(100.0, 80.0, 0.0, 50.0, 0.30, 0.0),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.captured);
        assert!((out.x_m - 0.0).abs() < 1e-12);
        assert!(!out.switch);
    }

    #[test]
    fn an_empty_arrival_stays() {
        let out = patrol_berth(
            &gate(),
            &score(),
            &sample(10.0, 8.0, 10.0, 0.0, 0.80, 2.0),
            &[],
        )
        .unwrap();
        assert!(out.captured);
        assert!(!out.switch);
        assert_eq!(out.sector_id, None);
    }
}
