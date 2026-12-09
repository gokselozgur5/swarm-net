use crate::vec3::Vec3;

/// Kinematic state for an agent in ORCA collision avoidance.
#[derive(Debug, Clone, Copy)]
pub struct AgentState {
    pub pos: Vec3,
    pub vel: Vec3,
    pub pref_vel: Vec3,
    pub radius: f64,
    pub max_speed: f64,
}

/// Compute a collision-avoiding velocity using reciprocal repulsion.
pub fn orca_step(agent: &AgentState, neighbors: &[AgentState], horizon: f64) -> Vec3 {
    let mut dv = Vec3::default();
    let h = horizon.max(0.0);
    let inv_h = 1.0 / horizon.max(1e-3);
    for n in neighbors {
        let rel_pos = n.pos.sub(agent.pos);
        let dist = rel_pos.norm();
        if dist < 1e-9 {
            continue;
        }
        let min_sep = agent.radius + n.radius;
        let dir = rel_pos.scale(1.0 / dist);
        let rel_vel = agent.vel.sub(n.vel);
        let closing = rel_vel.dot(dir).max(0.0);
        if dist > min_sep + closing * h {
            continue;
        }
        let overlap = (min_sep - dist).max(0.0);
        dv = dv.sub(dir.scale(0.5 * (overlap * inv_h + closing)));
    }
    agent.pref_vel.add(dv).clamp_norm(agent.max_speed)
}

#[cfg(test)]
mod tests {
    use super::{orca_step, AgentState};
    use crate::vec3::Vec3;

    #[test]
    fn head_on_agents_decelerate_or_deflect() {
        let a = AgentState {
            pos: Vec3::new(0.0, 0.0, 0.0),
            vel: Vec3::new(1.0, 0.0, 0.0),
            pref_vel: Vec3::new(1.0, 0.0, 0.0),
            radius: 0.5,
            max_speed: 2.0,
        };
        let b = AgentState {
            pos: Vec3::new(0.8, 0.0, 0.0),
            vel: Vec3::new(-1.0, 0.0, 0.0),
            pref_vel: Vec3::new(-1.0, 0.0, 0.0),
            radius: 0.5,
            max_speed: 2.0,
        };
        let v = orca_step(&a, &[b], 1.0);
        assert!(v.x < a.pref_vel.x);
    }

    #[test]
    fn accumulates_repulsion_across_multiple_closing_neighbors() {
        let a = AgentState {
            pos: Vec3::new(0.0, 0.0, 0.0),
            vel: Vec3::new(0.0, 0.0, 0.0),
            pref_vel: Vec3::new(0.0, 0.0, 0.0),
            radius: 0.5,
            max_speed: 5.0,
        };
        let n_x = AgentState {
            pos: Vec3::new(2.0, 0.0, 0.0),
            vel: Vec3::new(-1.0, 0.0, 0.0),
            pref_vel: Vec3::new(-1.0, 0.0, 0.0),
            radius: 0.5,
            max_speed: 5.0,
        };
        let n_y = AgentState {
            pos: Vec3::new(0.0, 2.0, 0.0),
            vel: Vec3::new(0.0, -1.0, 0.0),
            pref_vel: Vec3::new(0.0, -1.0, 0.0),
            radius: 0.5,
            max_speed: 5.0,
        };
        let v = orca_step(&a, &[n_x, n_y], 1.0);
        assert!((v.x + 0.5).abs() < 1e-9 && (v.y + 0.5).abs() < 1e-9);
    }
}
