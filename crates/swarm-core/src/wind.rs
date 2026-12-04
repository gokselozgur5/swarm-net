use crate::Vec3;

/// Deterministic 3D wind disturbance model with steady flow, gusts, and turbulence.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct WindField {
    pub base: Vec3,
    pub gust_amp: Vec3,
    pub gust_freq_hz: f64,
    pub turbulence_amp: f64,
}

impl WindField {
    pub const fn new(base: Vec3, gust_amp: Vec3, gust_freq_hz: f64, turbulence_amp: f64) -> Self {
        Self {
            base,
            gust_amp,
            gust_freq_hz,
            turbulence_amp,
        }
    }

    /// Samples wind velocity/acceleration vector at a 3D position and time `t` (seconds).
    pub fn sample(&self, pos: Vec3, t: f64) -> Vec3 {
        let phase = 2.0 * std::f64::consts::PI * self.gust_freq_hz * t;
        let gust = self.gust_amp.scale(phase.sin());
        let turb = if self.turbulence_amp.abs() > 1e-12 {
            Vec3::new(
                (pos.x * 0.37 + t * 1.3).sin(),
                (pos.y * 0.41 + t * 1.7).cos(),
                (pos.z * 0.29 + t * 1.1).sin(),
            )
            .scale(self.turbulence_amp)
        } else {
            Vec3::default()
        };
        self.base.add(gust).add(turb)
    }
}
