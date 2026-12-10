//! The old station yields only when the new order was refused and that station is in hand.

use crate::patrol_battery_gate::BatteryGateConfig;
use crate::patrol_grip::{patrol_grip, GripInput};
use crate::patrol_handoff::{patrol_handoff, HandoffInput};
use crate::patrol_sector_scorer::{SectorCandidate, SectorScorerConfig};

/// Current pose, both targets, home, caps, and the battery reading.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct YieldInput {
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
    pub dt_s: f64,
    pub next_dt_s: f64,
    pub radius_m: f64,
    pub current_soc: f64,
    pub headwind_factor: f64,
}

/// The grip result, plus a sector switch only from a refused order's old station.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct YieldOutput {
    pub x_m: f64,
    pub y_m: f64,
    pub heading_rad: f64,
    pub applied_rad: f64,
    pub speed_mps: f64,
    pub remaining_m: f64,
    pub captured: bool,
    pub eta_s: f64,
    pub took_new: bool,
    pub switch: bool,
    pub sector_id: Option<u32>,
    pub sector_score: Option<f64>,
}

/// Grips, then scores a handoff only from a captured old station.
pub fn patrol_yield(
    gate: &BatteryGateConfig,
    score: &SectorScorerConfig,
    inp: &YieldInput,
    next: &[SectorCandidate],
) -> Result<YieldOutput, String> {
    let held = patrol_grip(
        gate,
        &GripInput {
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
            dt_s: inp.dt_s,
            next_dt_s: inp.next_dt_s,
            radius_m: inp.radius_m,
            current_soc: inp.current_soc,
            headwind_factor: inp.headwind_factor,
        },
    )?;
    let (switch, sector_id, sector_score) = if !held.took_new && held.captured {
        let handed = patrol_handoff(
            &HandoffInput {
                x_m: held.x_m,
                y_m: held.y_m,
                target_x_m: inp.target_x_m,
                target_y_m: inp.target_y_m,
                radius_m: inp.radius_m,
            },
            score,
            next,
        )?;
        (handed.switch, handed.sector_id, handed.score)
    } else {
        (false, None, None)
    };
    Ok(YieldOutput {
        x_m: held.x_m,
        y_m: held.y_m,
        heading_rad: held.heading_rad,
        applied_rad: held.applied_rad,
        speed_mps: held.speed_mps,
        remaining_m: held.remaining_m,
        captured: held.captured,
        eta_s: held.eta_s,
        took_new: held.took_new,
        switch,
        sector_id,
        sector_score,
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
        target_x: f64,
        next_x: f64,
        next_y: f64,
        home_y: f64,
        heading: f64,
        radius: f64,
        soc: f64,
    ) -> YieldInput {
        YieldInput {
            x_m: 0.0,
            y_m: 0.0,
            target_x_m: target_x,
            target_y_m: 0.0,
            next_x_m: next_x,
            next_y_m: next_y,
            home_x_m: 0.0,
            home_y_m: home_y,
            hold_rad: 0.0,
            heading_rad: heading,
            max_speed_mps: 4.0,
            max_rate_rad_s: 1.0,
            dt_s: 2.0,
            next_dt_s: 1.0,
            radius_m: radius,
            current_soc: soc,
            headwind_factor: 1.0,
        }
    }

    #[test]
    fn the_old_station_yields_when_the_new_order_was_refused() {
        let out = patrol_yield(
            &gate(),
            &score(),
            &sample(3.0, 100.0, 0.0, 50.0, 0.2, 4.0, 0.30),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.took_new);
        assert!(out.captured);
        assert!((out.heading_rad - 0.0).abs() < 1e-12);
        assert!(out.switch);
        assert_eq!(out.sector_id, Some(2));
        assert!((out.sector_score.unwrap() - 119.5).abs() < 1e-12);
    }

    #[test]
    fn an_arrived_new_order_does_not_yield() {
        let out = patrol_yield(
            &gate(),
            &score(),
            &sample(10.0, 8.0, 3.0, 0.0, 0.0, 1.0, 0.80),
            &[juicy()],
        )
        .unwrap();
        assert!(out.took_new);
        assert!(out.captured);
        assert!((out.x_m - 8.0).abs() < 1e-12);
        assert!((out.y_m - 3.0).abs() < 1e-12);
        assert!(!out.switch);
        assert_eq!(out.sector_id, None);
    }

    #[test]
    fn a_yaw_home_does_not_yield() {
        let out = patrol_yield(
            &gate(),
            &score(),
            &sample(100.0, 80.0, 0.0, 50.0, 0.0, 1.0, 0.30),
            &[juicy()],
        )
        .unwrap();
        assert!(!out.took_new);
        assert!(!out.captured);
        assert!((out.heading_rad - FRAC_PI_2).abs() < 1e-12);
        assert!(!out.switch);
    }

    #[test]
    fn an_empty_candidate_list_stays() {
        let out = patrol_yield(
            &gate(),
            &score(),
            &sample(3.0, 100.0, 0.0, 50.0, 0.2, 4.0, 0.30),
            &[],
        )
        .unwrap();
        assert!(out.captured);
        assert!(!out.switch);
        assert_eq!(out.sector_id, None);
    }
}
