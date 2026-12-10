//! Q1.15 signed 16-bit saturating fixed-point arithmetic for FPU-less DSP.

/// Error returned when converting non-finite floats into Q1.15.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Q15Error {
    NonFinite,
}

/// Signed Q1.15 fixed-point value in `[-1.0, 1.0 - 2^-15]`.
#[derive(Debug, Clone, Copy, PartialEq, Eq, PartialOrd, Ord, Default)]
pub struct Q15(pub i16);

impl Q15 {
    pub const ZERO: Self = Self(0);
    pub const MIN: Self = Self(i16::MIN);
    pub const MAX: Self = Self(i16::MAX);
    const SCALE: f32 = 32768.0;

    /// Wraps a raw `i16` Q1.15 representation.
    pub const fn from_raw(raw: i16) -> Self {
        Self(raw)
    }

    /// Returns the underlying raw `i16` representation.
    pub const fn to_raw(self) -> i16 {
        self.0
    }

    /// Converts an `f32` in `[-1.0, 1.0)` to Q1.15 with saturation, rejecting NaN/Inf.
    pub fn from_f32(val: f32) -> Result<Self, Q15Error> {
        if !val.is_finite() {
            return Err(Q15Error::NonFinite);
        }
        let scaled = (val * Self::SCALE).round();
        let clamped = scaled.clamp(i16::MIN as f32, i16::MAX as f32);
        Ok(Self(clamped as i16))
    }

    /// Converts Q1.15 back to `f32`.
    pub fn to_f32(self) -> f32 {
        self.0 as f32 / Self::SCALE
    }

    /// Saturating Q1.15 addition.
    pub const fn saturating_add(self, rhs: Self) -> Self {
        Self(self.0.saturating_add(rhs.0))
    }

    /// Saturating Q1.15 subtraction.
    pub const fn saturating_sub(self, rhs: Self) -> Self {
        Self(self.0.saturating_sub(rhs.0))
    }

    /// Saturating Q1.15 multiplication with round-half-up.
    pub fn saturating_mul(self, rhs: Self) -> Self {
        let prod = (self.0 as i32) * (rhs.0 as i32) + (1 << 14);
        let shifted = prod >> 15;
        Self(shifted.clamp(i16::MIN as i32, i16::MAX as i32) as i16)
    }

    /// Saturating multiply-accumulate: `self + (a * b)`.
    pub fn saturating_mac(self, a: Self, b: Self) -> Self {
        self.saturating_add(a.saturating_mul(b))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn test_float_round_trip_and_guards() {
        assert_eq!(Q15::from_f32(f32::NAN), Err(Q15Error::NonFinite));
        assert_eq!(Q15::from_f32(f32::INFINITY), Err(Q15Error::NonFinite));
        assert_eq!(Q15::from_f32(f32::NEG_INFINITY), Err(Q15Error::NonFinite));
        assert_eq!(Q15::from_f32(1.5).unwrap(), Q15::MAX);
        assert_eq!(Q15::from_f32(-1.5).unwrap(), Q15::MIN);
        let half = Q15::from_f32(0.5).unwrap();
        assert!((half.to_f32() - 0.5).abs() < 1e-4);
    }

    #[test]
    fn test_saturating_ops() {
        assert_eq!(Q15::MAX.saturating_add(Q15::from_raw(1)), Q15::MAX);
        assert_eq!(Q15::MIN.saturating_sub(Q15::from_raw(1)), Q15::MIN);
        assert_eq!(Q15::MIN.saturating_mul(Q15::MIN), Q15::MAX);
        let half = Q15::from_f32(0.5).unwrap();
        let quarter = half.saturating_mul(half);
        assert!((quarter.to_f32() - 0.25).abs() < 1e-4);
        let acc = half.saturating_mac(half, half);
        assert!((acc.to_f32() - 0.75).abs() < 1e-4);
    }
}
