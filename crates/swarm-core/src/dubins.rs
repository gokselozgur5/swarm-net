//! 2D Dubins shortest-path planner for bounded-curvature vehicles.

use std::f64::consts::TAU;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DubinsError {
    InvalidRadius,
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
    theta.rem_euclid(TAU)
}
