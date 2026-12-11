/// Compact 3D Euclidean vector for swarm kinematics.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Vec3 {
    pub x: f64,
    pub y: f64,
    pub z: f64,
}

impl Vec3 {
    pub const fn new(x: f64, y: f64, z: f64) -> Self {
        Self { x, y, z }
    }

    pub fn add(self, other: Self) -> Self {
        Self::new(self.x + other.x, self.y + other.y, self.z + other.z)
    }

    pub fn sub(self, other: Self) -> Self {
        Self::new(self.x - other.x, self.y - other.y, self.z - other.z)
    }

    pub fn scale(self, s: f64) -> Self {
        Self::new(self.x * s, self.y * s, self.z * s)
    }

    pub fn dot(self, other: Self) -> f64 {
        self.x * other.x + self.y * other.y + self.z * other.z
    }

    pub fn norm(self) -> f64 {
        self.dot(self).sqrt()
    }

    pub fn clamp_norm(self, max_norm: f64) -> Self {
        if max_norm <= 0.0 {
            return Self::new(0.0, 0.0, 0.0);
        }
        let n = self.norm();
        if n > max_norm && n > 1e-12 {
            self.scale(max_norm / n)
        } else {
            self
        }
    }
}

#[cfg(test)]
mod tests {
    use super::Vec3;

    #[test]
    fn ops_and_clamp_work() {
        let a = Vec3::new(3.0, 4.0, 0.0);
        assert!((a.norm() - 5.0).abs() < 1e-9);
        assert!((a.clamp_norm(2.5).norm() - 2.5).abs() < 1e-9);
        assert_eq!(a.add(Vec3::new(1.0, -1.0, 2.0)), Vec3::new(4.0, 3.0, 2.0));
    }
}
