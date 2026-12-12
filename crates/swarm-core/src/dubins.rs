//! 2D Dubins shortest-path planner for bounded-curvature vehicles.

use std::f64::consts::TAU;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DubinsError {
    InvalidRadius,
    InvalidPose,
    NoPathFound,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum SegmentType {
    Left,
    Straight,
    Right,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DubinsWord {
    LSL,
    RSR,
    LSR,
    RSL,
    RLR,
    LRL,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Pose2D {
    pub x: f64,
    pub y: f64,
    pub yaw: f64,
}

impl Pose2D {
    fn is_finite(self) -> bool {
        self.x.is_finite() && self.y.is_finite() && self.yaw.is_finite()
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct DubinsPath {
    pub start: Pose2D,
    pub word: DubinsWord,
    pub lengths: [f64; 3],
    pub radius: f64,
}

impl DubinsPath {
    pub fn total_length(&self) -> f64 {
        self.lengths.iter().sum()
    }
}

fn mod2pi(theta: f64) -> f64 {
    let wrapped = theta.rem_euclid(TAU);
    if wrapped >= TAU {
        0.0
    } else {
        wrapped
    }
}

fn solve_word(word: DubinsWord, a: f64, b: f64, d: f64) -> Option<[f64; 3]> {
    let (sa, ca, sb, cb) = (a.sin(), a.cos(), b.sin(), b.cos());
    match word {
        DubinsWord::LSL => {
            let p2 = 2.0 + d * d - 2.0 * (a - b).cos() + 2.0 * d * (sa - sb);
            if p2 < 0.0 {
                return None;
            }
            let t = mod2pi((cb - ca).atan2(d + sa - sb) - a);
            let p = p2.sqrt();
            let q = mod2pi(b - (cb - ca).atan2(d + sa - sb));
            Some([t, p, q])
        }
        DubinsWord::RSR => {
            let p2 = 2.0 + d * d - 2.0 * (a - b).cos() + 2.0 * d * (sb - sa);
            if p2 < 0.0 {
                return None;
            }
            let t = mod2pi(a - (ca - cb).atan2(d - sa + sb));
            let p = p2.sqrt();
            let q = mod2pi(-b + (ca - cb).atan2(d - sa + sb));
            Some([t, p, q])
        }
        DubinsWord::LSR => {
            let p2 = -2.0 + d * d + 2.0 * (a - b).cos() + 2.0 * d * (sa + sb);
            if p2 < 0.0 {
                return None;
            }
            let p = p2.sqrt();
            let th = (-ca - cb).atan2(d + sa + sb) - (-2.0_f64).atan2(p);
            Some([mod2pi(th - a), p, mod2pi(th - b)])
        }
        DubinsWord::RSL => {
            let p2 = d * d - 2.0 + 2.0 * (a - b).cos() - 2.0 * d * (sa + sb);
            if p2 < 0.0 {
                return None;
            }
            let p = p2.sqrt();
            let th = (ca + cb).atan2(d - sa - sb) - 2.0_f64.atan2(p);
            Some([mod2pi(a - th), p, mod2pi(b - th)])
        }
        DubinsWord::RLR => {
            let tmp = (6.0 - d * d + 2.0 * (a - b).cos() + 2.0 * d * (sa - sb)) / 8.0;
            if tmp.abs() > 1.0 {
                return None;
            }
            let p = mod2pi(TAU - tmp.acos());
            let t = mod2pi(a - (ca - cb).atan2(d - sa + sb) + p / 2.0);
            Some([t, p, mod2pi(a - b - t + p)])
        }
        DubinsWord::LRL => {
            let tmp = (6.0 - d * d + 2.0 * (a - b).cos() + 2.0 * d * (sb - sa)) / 8.0;
            if tmp.abs() > 1.0 {
                return None;
            }
            let p = mod2pi(TAU - tmp.acos());
            let t = mod2pi(-a - (ca - cb).atan2(d + sa - sb) + p / 2.0);
            Some([t, p, mod2pi(mod2pi(b) - a - t + mod2pi(p))])
        }
    }
}

pub fn plan_dubins_path(
    start: Pose2D,
    goal: Pose2D,
    radius: f64,
) -> Result<DubinsPath, DubinsError> {
    if !radius.is_finite() || radius <= 0.0 {
        return Err(DubinsError::InvalidRadius);
    }
    if !start.is_finite() || !goal.is_finite() {
        return Err(DubinsError::InvalidPose);
    }
    let dx = goal.x - start.x;
    let dy = goal.y - start.y;
    let d = (dx * dx + dy * dy).sqrt() / radius;
    let theta = dy.atan2(dx);
    let a = mod2pi(start.yaw - theta);
    let b = mod2pi(goal.yaw - theta);
    let words = [
        DubinsWord::LSL,
        DubinsWord::RSR,
        DubinsWord::LSR,
        DubinsWord::RSL,
        DubinsWord::RLR,
        DubinsWord::LRL,
    ];
    words
        .into_iter()
        .filter_map(|w| {
            solve_word(w, a, b, d).map(|l| (w, [l[0] * radius, l[1] * radius, l[2] * radius]))
        })
        .min_by(|(_, l1), (_, l2)| l1.iter().sum::<f64>().total_cmp(&l2.iter().sum::<f64>()))
        .map(|(word, lengths)| DubinsPath {
            start,
            word,
            lengths,
            radius,
        })
        .ok_or(DubinsError::NoPathFound)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f64::consts::FRAC_PI_2;

    #[test]
    fn rejects_invalid_radius() {
        let p = Pose2D {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        };
        assert_eq!(plan_dubins_path(p, p, 0.0), Err(DubinsError::InvalidRadius));
        assert_eq!(
            plan_dubins_path(p, p, -5.0),
            Err(DubinsError::InvalidRadius)
        );
    }

    #[test]
    fn straight_collinear_path_has_exact_length() {
        let start = Pose2D {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        };
        let goal = Pose2D {
            x: 10.0,
            y: 0.0,
            yaw: 0.0,
        };
        let path = plan_dubins_path(start, goal, 2.0).unwrap();
        assert!((path.total_length() - 10.0).abs() < 1e-6);
    }

    #[test]
    fn u_turn_selects_valid_shortest_path() {
        let start = Pose2D {
            x: 0.0,
            y: 0.0,
            yaw: FRAC_PI_2,
        };
        let goal = Pose2D {
            x: 4.0,
            y: 0.0,
            yaw: -FRAC_PI_2,
        };
        let path = plan_dubins_path(start, goal, 2.0).unwrap();
        assert!(path.total_length() > 4.0);
        assert!(path.lengths.iter().all(|&l| l >= 0.0));
    }

    #[test]
    fn rejects_non_finite_start_and_goal_poses() {
        let valid = Pose2D {
            x: 0.0,
            y: 0.0,
            yaw: 0.0,
        };
        let cases = [
            Pose2D {
                x: f64::NAN,
                ..valid
            },
            Pose2D {
                y: f64::INFINITY,
                ..valid
            },
            Pose2D {
                yaw: f64::NEG_INFINITY,
                ..valid
            },
        ];
        for bad in cases {
            assert!(plan_dubins_path(bad, valid, 1.0).is_err());
            assert!(plan_dubins_path(valid, bad, 1.0).is_err());
        }
    }

    #[test]
    fn mod2pi_negative_epsilon_and_full_turns_are_zero() {
        assert_eq!(mod2pi(-1e-16), 0.0);
        assert_eq!(mod2pi(TAU), 0.0);
        assert_eq!(mod2pi(-TAU), 0.0);
    }
}
