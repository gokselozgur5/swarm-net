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

    /// Feeds bytes into the Adler-32 state.
    pub fn update(&mut self, data: &[u8]) {
        for &b in data {
            self.s1 = (self.s1 + u32::from(b)) % MOD_ADLER;
            self.s2 = (self.s2 + self.s1) % MOD_ADLER;
        }
    }

    /// Updates the rolling checksum in O(1) as `out_byte` leaves and `in_byte` enters.
    pub fn slide(&mut self, out_byte: u8, in_byte: u8) -> u32 {
        let w = (self.window_size as u64 % u64::from(MOD_ADLER)) as u32;
        let out_u = u32::from(out_byte);
        let in_u = u32::from(in_byte);
        self.s1 = (self.s1 + MOD_ADLER - out_u + in_u) % MOD_ADLER;
        let sub = (w * out_u + 1) % MOD_ADLER;
        self.s2 = (self.s2 + MOD_ADLER - sub + self.s1) % MOD_ADLER;
        self.digest()
    }
}

/// Computes the one-shot RFC 1950 Adler-32 checksum of `data`.
pub fn adler32(data: &[u8]) -> u32 {
    let mut s1: u32 = 1;
    let mut s2: u32 = 0;
    for &b in data {
        s1 = (s1 + u32::from(b)) % MOD_ADLER;
        s2 = (s2 + s1) % MOD_ADLER;
    }
    (s2 << 16) | s1
}

/// Combines two Adler-32 checksums where `adler2` covers `len2` bytes following `adler1`.
pub fn combine(adler1: u32, adler2: u32, len2: usize) -> u32 {
    let rem = (len2 as u64 % u64::from(MOD_ADLER)) as u32;
    let mut sum1 = adler1 & 0xffff;
    let mut sum2 = (rem * sum1) % MOD_ADLER;
    sum1 = (sum1 + (adler2 & 0xffff) + MOD_ADLER - 1) % MOD_ADLER;
    sum2 = (sum2 + ((adler1 >> 16) & 0xffff) + ((adler2 >> 16) & 0xffff) + MOD_ADLER - rem)
        % MOD_ADLER;
    (sum2 << 16) | sum1
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rejects_zero_window_size() {
        assert_eq!(
            Adler32RollingHash::new(0),
            Err(Adler32Error::ZeroWindowSize)
        );
    }

    #[test]
    fn rfc1950_known_vectors() {
        assert_eq!(adler32(b""), 1);
        assert_eq!(adler32(b"Wikipedia"), 0x11E6_0398);
    }

    #[test]
    fn rolling_slide_matches_oneshot() {
        let data = b"uav-firmware-delta-sync-block";
        let win = 6;
        let mut rolling = Adler32RollingHash::new(win).unwrap();
        rolling.update(&data[..win]);
        assert_eq!(rolling.digest(), adler32(&data[..win]));

        for i in win..data.len() {
            let rolled = rolling.slide(data[i - win], data[i]);
            assert_eq!(rolled, adler32(&data[i - win + 1..=i]));
        }
    }

    #[test]
    fn combine_matches_concatenation() {
        let a = b"telemetry-part-1:";
        let b = b"telemetry-part-2";
        let mut full = Vec::new();
        full.extend_from_slice(a);
        full.extend_from_slice(b);
        assert_eq!(combine(adler32(a), adler32(b), b.len()), adler32(&full));
    }
}
