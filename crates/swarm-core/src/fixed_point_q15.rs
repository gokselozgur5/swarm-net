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
}
