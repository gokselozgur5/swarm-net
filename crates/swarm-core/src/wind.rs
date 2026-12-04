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

#[cfg(test)]
mod tests {
    use super::WindField;
    use crate::Vec3;

    #[test]
    fn steady_wind_ignores_pos_and_time() {
        let wind = WindField::new(Vec3::new(1.5, -0.5, 0.2), Vec3::default(), 0.0, 0.0);
        let a = wind.sample(Vec3::new(0.0, 0.0, 0.0), 0.0);
        let b = wind.sample(Vec3::new(10.0, 20.0, 5.0), 4.2);
        assert_eq!(a, Vec3::new(1.5, -0.5, 0.2));
        assert_eq!(a, b);
    }

    #[test]
    fn gust_oscillates_at_quarter_period() {
        let wind = WindField::new(Vec3::default(), Vec3::new(2.0, 0.0, 0.0), 0.5, 0.0);
        let peak = wind.sample(Vec3::default(), 0.5);
        let trough = wind.sample(Vec3::default(), 1.5);
        assert!((peak.x - 2.0).abs() < 1e-9);
        assert!((trough.x + 2.0).abs() < 1e-9);
    }

    #[test]
    fn turbulence_is_deterministic_and_bounded() {
        let wind = WindField::new(Vec3::default(), Vec3::default(), 0.0, 0.75);
        let pos = Vec3::new(3.0, -2.0, 1.0);
        let s1 = wind.sample(pos, 1.25);
        let s2 = wind.sample(pos, 1.25);
        assert_eq!(s1, s2);
        assert!(s1.x.abs() <= 0.75 + 1e-9);
        assert!(s1.y.abs() <= 0.75 + 1e-9);
        assert!(s1.z.abs() <= 0.75 + 1e-9);
    }
}
