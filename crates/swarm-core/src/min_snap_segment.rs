//! Fifth-order minimum-jerk quintic polynomial trajectory segment solver.

use core::fmt;

#[derive(Debug, Clone, Copy, PartialEq)]
pub enum MinSnapError {
    InvalidDuration,
    NonFiniteInput,
}

impl fmt::Display for MinSnapError {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::InvalidDuration => write!(f, "duration must be finite and > 0"),
            Self::NonFiniteInput => write!(f, "boundary values must be finite"),
        }
    }
}

impl std::error::Error for MinSnapError {}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Boundary1D {
    pub p0: f64,
    pub v0: f64,
    pub a0: f64,
    pub p1: f64,
    pub v1: f64,
    pub a1: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample1D {
    pub pos: f64,
    pub vel: f64,
    pub acc: f64,
    pub jerk: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quintic1D {
    pub coeffs: [f64; 6],
    pub duration: f64,
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Sample3D {
    pub pos: [f64; 3],
    pub vel: [f64; 3],
    pub acc: [f64; 3],
    pub jerk: [f64; 3],
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Quintic3D {
    pub x: Quintic1D,
    pub y: Quintic1D,
    pub z: Quintic1D,
}

impl Quintic1D {
    pub fn solve(b: Boundary1D, duration: f64) -> Result<Self, MinSnapError> {
        if !duration.is_finite() || duration <= 0.0 {
            return Err(MinSnapError::InvalidDuration);
        }
        let vals = [b.p0, b.v0, b.a0, b.p1, b.v1, b.a1];
        if vals.iter().any(|v| !v.is_finite()) {
            return Err(MinSnapError::NonFiniteInput);
        }
        let (t, t2) = (duration, duration * duration);
        let (t3, t4, t5) = (t2 * t, t2 * t2, t2 * t2 * t);
        let (c0, c1, c2) = (b.p0, b.v0, 0.5 * b.a0);
        let dp = b.p1 - (c0 + c1 * t + c2 * t2);
        let dv = b.v1 - (c1 + 2.0 * c2 * t);
        let da = b.a1 - 2.0 * c2;
        let c3 = 10.0 * dp / t3 - 4.0 * dv / t2 + 0.5 * da / t;
        let c4 = -15.0 * dp / t4 + 7.0 * dv / t3 - da / t2;
        let c5 = 6.0 * dp / t5 - 3.0 * dv / t4 + 0.5 * da / t3;
        Ok(Self {
            coeffs: [c0, c1, c2, c3, c4, c5],
            duration,
        })
    }

    pub fn eval(&self, t: f64) -> Sample1D {
        let tau = t.clamp(0.0, self.duration);
        let (t2, t3, t4, t5) = (tau * tau, tau * tau * tau, tau.powi(4), tau.powi(5));
        let [c0, c1, c2, c3, c4, c5] = self.coeffs;
        Sample1D {
            pos: c0 + c1 * tau + c2 * t2 + c3 * t3 + c4 * t4 + c5 * t5,
            vel: c1 + 2.0 * c2 * tau + 3.0 * c3 * t2 + 4.0 * c4 * t3 + 5.0 * c5 * t4,
            acc: 2.0 * c2 + 6.0 * c3 * tau + 12.0 * c4 * t2 + 20.0 * c5 * t3,
            jerk: 6.0 * c3 + 24.0 * c4 * tau + 60.0 * c5 * t2,
        }
    }
}

impl Quintic3D {
    pub fn solve(
        bx: Boundary1D,
        by: Boundary1D,
        bz: Boundary1D,
        duration: f64,
    ) -> Result<Self, MinSnapError> {
        Ok(Self {
            x: Quintic1D::solve(bx, duration)?,
            y: Quintic1D::solve(by, duration)?,
            z: Quintic1D::solve(bz, duration)?,
        })
    }

    pub fn eval(&self, t: f64) -> Sample3D {
        let (sx, sy, sz) = (self.x.eval(t), self.y.eval(t), self.z.eval(t));
        Sample3D {
            pos: [sx.pos, sy.pos, sz.pos],
            vel: [sx.vel, sy.vel, sz.vel],
            acc: [sx.acc, sy.acc, sz.acc],
            jerk: [sx.jerk, sy.jerk, sz.jerk],
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_1d_boundary_conditions() {
        let b = Boundary1D {
            p0: 1.0,
            v0: 0.5,
            a0: -0.2,
            p1: 5.0,
            v1: -0.3,
            a1: 0.4,
        };
        let seg = Quintic1D::solve(b, 2.0).unwrap();
        let s0 = seg.eval(0.0);
        let s1 = seg.eval(2.0);
        assert!((s0.pos - 1.0).abs() < 1e-10);
        assert!((s0.vel - 0.5).abs() < 1e-10);
        assert!((s0.acc - (-0.2)).abs() < 1e-10);
        assert!((s1.pos - 5.0).abs() < 1e-10);
        assert!((s1.vel - (-0.3)).abs() < 1e-10);
        assert!((s1.acc - 0.4).abs() < 1e-10);
    }

    #[test]
    fn test_1d_clamping_and_errors() {
        let b = Boundary1D {
            p0: 0.0,
            v0: 0.0,
            a0: 0.0,
            p1: 3.0,
            v1: 0.0,
            a1: 0.0,
        };
        let seg = Quintic1D::solve(b, 1.5).unwrap();
        assert_eq!(seg.eval(-1.0).pos, seg.eval(0.0).pos);
        assert_eq!(seg.eval(5.0).pos, seg.eval(1.5).pos);
        assert_eq!(Quintic1D::solve(b, 0.0), Err(MinSnapError::InvalidDuration));
        assert_eq!(
            Quintic1D::solve(b, f64::NAN),
            Err(MinSnapError::InvalidDuration)
        );
        let bad = Boundary1D {
            p0: f64::INFINITY,
            ..b
        };
        assert_eq!(
            Quintic1D::solve(bad, 1.0),
            Err(MinSnapError::NonFiniteInput)
        );
    }

    #[test]
    fn test_3d_midpoint_and_boundaries() {
        let bx = Boundary1D {
            p0: 0.0,
            v0: 0.0,
            a0: 0.0,
            p1: 4.0,
            v1: 0.0,
            a1: 0.0,
        };
        let by = Boundary1D {
            p0: 1.0,
            v0: 0.0,
            a0: 0.0,
            p1: 5.0,
            v1: 0.0,
            a1: 0.0,
        };
        let bz = Boundary1D {
            p0: 2.0,
            v0: 0.0,
            a0: 0.0,
            p1: 6.0,
            v1: 0.0,
            a1: 0.0,
        };
        let seg = Quintic3D::solve(bx, by, bz, 2.0).unwrap();
        let mid = seg.eval(1.0);
        assert!((mid.pos[0] - 2.0).abs() < 1e-10);
        assert!((mid.pos[1] - 3.0).abs() < 1e-10);
        assert!((mid.pos[2] - 4.0).abs() < 1e-10);
    }
}
