use crate::vec3::Vec3;

/// Supported geometric swarm formation topologies.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FormationKind {
    Line,
    Vee,
    Grid,
    Ring,
}

/// Generate centered 3D formation offsets for `count` agents with `spacing`.
pub fn generate_formation(kind: FormationKind, count: usize, spacing: f64) -> Vec<Vec3> {
    if count == 0 {
        return Vec::new();
    }
    match kind {
        FormationKind::Line => generate_line(count, spacing),
        FormationKind::Vee => generate_vee(count, spacing),
        FormationKind::Grid => generate_grid(count, spacing),
        FormationKind::Ring => generate_ring(count, spacing),
    }
}

fn generate_line(count: usize, spacing: f64) -> Vec<Vec3> {
    let half = (count as f64 - 1.0) * 0.5;
    (0..count)
        .map(|i| Vec3::new((i as f64 - half) * spacing, 0.0, 0.0))
        .collect()
}

/// Generate a V-shaped formation with the leader at the origin.
///
/// Odd-indexed wingmen take `+y` (leader's left in ENU at heading 0) and
/// even-indexed wingmen take `-y`, matching the Python formation layer.
fn generate_vee(count: usize, spacing: f64) -> Vec<Vec3> {
    let mut out = Vec::with_capacity(count);
    out.push(Vec3::new(0.0, 0.0, 0.0));
    for i in 1..count {
        let rank = ((i + 1) / 2) as f64;
        let side = if i % 2 == 1 { 1.0 } else { -1.0 };
        out.push(Vec3::new(-rank * spacing, side * rank * spacing, 0.0));
    }
    out
}

fn generate_grid(count: usize, spacing: f64) -> Vec<Vec3> {
    let cols = (count as f64).sqrt().ceil() as usize;
    let rows = count.div_ceil(cols);
    let half_c = (cols as f64 - 1.0) * 0.5;
    let half_r = (rows as f64 - 1.0) * 0.5;
    (0..count)
        .map(|i| {
            let r = (i / cols) as f64;
            let c = (i % cols) as f64;
            Vec3::new((c - half_c) * spacing, (r - half_r) * spacing, 0.0)
        })
        .collect()
}

fn generate_ring(count: usize, spacing: f64) -> Vec<Vec3> {
    if count == 1 {
        return vec![Vec3::new(0.0, 0.0, 0.0)];
    }
    let step = std::f64::consts::TAU / (count as f64);
    let radius = spacing / (2.0 * (step * 0.5).sin());
    (0..count)
        .map(|i| {
            let angle = (i as f64) * step;
            Vec3::new(radius * angle.cos(), radius * angle.sin(), 0.0)
        })
        .collect()
}

#[cfg(test)]
mod tests {
    use super::{generate_formation, FormationKind};
    use crate::vec3::Vec3;

    #[test]
    fn empty_and_line_formations() {
        assert!(generate_formation(FormationKind::Line, 0, 2.0).is_empty());
        let line = generate_formation(FormationKind::Line, 3, 2.0);
        assert_eq!(
            line,
            vec![
                Vec3::new(-2.0, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(2.0, 0.0, 0.0)
            ]
        );
    }

    #[test]
    fn vee_grid_and_ring_formations() {
        let vee_two = generate_formation(FormationKind::Vee, 2, 2.0);
        assert_eq!(
            vee_two,
            vec![Vec3::new(0.0, 0.0, 0.0), Vec3::new(-2.0, 2.0, 0.0)]
        );
        let vee = generate_formation(FormationKind::Vee, 3, 2.0);
        assert_eq!(
            vee,
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(-2.0, 2.0, 0.0),
                Vec3::new(-2.0, -2.0, 0.0)
            ]
        );
        let vee_four = generate_formation(FormationKind::Vee, 4, 2.0);
        assert_eq!(
            vee_four,
            vec![
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(-2.0, 2.0, 0.0),
                Vec3::new(-2.0, -2.0, 0.0),
                Vec3::new(-4.0, 4.0, 0.0)
            ]
        );

        let grid = generate_formation(FormationKind::Grid, 4, 2.0);
        assert_eq!(grid.len(), 4);
        assert_eq!(grid[0], Vec3::new(-1.0, -1.0, 0.0));
        assert_eq!(grid[3], Vec3::new(1.0, 1.0, 0.0));

        let ring = generate_formation(FormationKind::Ring, 4, 2.0);
        assert_eq!(ring.len(), 4);
        assert!((ring[0].sub(ring[1]).norm() - 2.0).abs() < 1e-9);
        assert_eq!(
            generate_formation(FormationKind::Ring, 1, 2.0),
            vec![Vec3::new(0.0, 0.0, 0.0)]
        );
    }
}
