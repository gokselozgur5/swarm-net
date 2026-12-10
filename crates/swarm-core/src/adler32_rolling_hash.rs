//! RFC 1950 Adler-32 checksum with O(1) rolling window update and block combine.

/// Largest prime smaller than 65536 (RFC 1950).
pub const MOD_ADLER: u32 = 65_521;

/// Errors returned by [`Adler32RollingHash`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Adler32Error {
    /// Rolling window size must be at least 1 byte.
    ZeroWindowSize,
}

/// Stateful RFC 1950 Adler-32 rolling hash over a fixed-size byte window.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Adler32RollingHash {
    window_size: usize,
    s1: u32,
    s2: u32,
}

impl Adler32RollingHash {
    /// Creates a new rolling Adler-32 hasher for `window_size` bytes.
    pub fn new(window_size: usize) -> Result<Self, Adler32Error> {
        if window_size == 0 {
            return Err(Adler32Error::ZeroWindowSize);
        }
        Ok(Self {
            window_size,
            s1: 1,
            s2: 0,
        })
    }

    /// Returns the configured sliding window size in bytes.
    pub fn window_size(&self) -> usize {
        self.window_size
    }

    /// Returns the current 32-bit Adler-32 checksum.
    pub fn digest(&self) -> u32 {
        (self.s2 << 16) | self.s1
    }

    /// Resets the rolling state to the RFC 1950 initial value.
    pub fn reset(&mut self) {
        self.s1 = 1;
        self.s2 = 0;
    }
}
