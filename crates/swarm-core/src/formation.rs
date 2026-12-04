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
