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

fn finite_vec(v: Vec3) -> bool {
    v.x.is_finite() && v.y.is_finite() && v.z.is_finite()
}

const LP_EPS: f64 = 1e-5;

#[derive(Clone, Copy)]
struct Plane {
    point: Vec3,
    normal: Vec3,
}

fn cross(a: Vec3, b: Vec3) -> Vec3 {
    Vec3::new(
        a.y * b.z - a.z * b.y,
        a.z * b.x - a.x * b.z,
        a.x * b.y - a.y * b.x,
    )
}

fn lp1(
    planes: &[Plane],
    plane_no: usize,
    line_point: Vec3,
    line_dir: Vec3,
    radius: f64,
    opt: Vec3,
    direction_opt: bool,
    result: &mut Vec3,
) -> bool {
    let dot = line_point.dot(line_dir);
    let discriminant = dot * dot + radius * radius - line_point.dot(line_point);
    if discriminant < 0.0 {
        return false;
    }
    let root = discriminant.sqrt();
    let mut t_left = -dot - root;
    let mut t_right = -dot + root;
    for plane in planes.iter().take(plane_no) {
        let numerator = plane.point.sub(line_point).dot(plane.normal);
        let denominator = line_dir.dot(plane.normal);
        if denominator * denominator <= LP_EPS {
            if numerator > 0.0 {
                return false;
            }
            continue;
        }
        let t = numerator / denominator;
        if denominator >= 0.0 {
            t_left = t_left.max(t);
        } else {
            t_right = t_right.min(t);
        }
        if t_left > t_right {
            return false;
        }
    }
    let t = if direction_opt {
        if opt.dot(line_dir) > 0.0 {
            t_right
        } else {
            t_left
        }
    } else {
        let closest = line_dir.dot(opt.sub(line_point));
        closest.clamp(t_left, t_right)
    };
    *result = line_point.add(line_dir.scale(t));
    true
}

fn lp2(
    planes: &[Plane],
    plane_no: usize,
    radius: f64,
    opt: Vec3,
    direction_opt: bool,
    result: &mut Vec3,
) -> bool {
    let plane = planes[plane_no];
    let plane_dist = plane.point.dot(plane.normal);
    let radius_sq = radius * radius;
    if plane_dist * plane_dist > radius_sq {
        return false;
    }
    let plane_radius_sq = radius_sq - plane_dist * plane_dist;
    let center = plane.normal.scale(plane_dist);
    if direction_opt {
        let projected = opt.sub(plane.normal.scale(opt.dot(plane.normal)));
        let length_sq = projected.dot(projected);
        *result = if length_sq <= LP_EPS {
            center
        } else {
            center.add(projected.scale((plane_radius_sq / length_sq).sqrt()))
        };
    } else {
        *result = opt.add(plane.normal.scale(plane.point.sub(opt).dot(plane.normal)));
        if result.dot(*result) > radius_sq {
            let radial = result.sub(center);
            let length_sq = radial.dot(radial);
            *result = center.add(radial.scale((plane_radius_sq / length_sq).sqrt()));
        }
    }
    for (i, earlier) in planes.iter().enumerate().take(plane_no) {
        if earlier.normal.dot(earlier.point.sub(*result)) <= 0.0 {
            continue;
        }
        let crossed = cross(earlier.normal, plane.normal);
        if crossed.dot(crossed) <= LP_EPS {
            return false;
        }
        let direction = crossed.scale(1.0 / crossed.norm());
        let line_normal = cross(direction, plane.normal);
        let denom = line_normal.dot(earlier.normal);
        let along = earlier.point.sub(plane.point).dot(earlier.normal) / denom;
        let line_point = plane.point.add(line_normal.scale(along));
        if !lp1(
            planes,
            i,
            line_point,
            direction,
            radius,
            opt,
            direction_opt,
            result,
        ) {
            return false;
        }
    }
    true
}

fn lp3(planes: &[Plane], radius: f64, opt: Vec3, direction_opt: bool, result: &mut Vec3) -> usize {
    if direction_opt {
        *result = opt.scale(radius);
    } else if opt.dot(opt) > radius * radius {
        let n = opt.norm();
        *result = if n > 1e-12 {
            opt.scale(radius / n)
        } else {
            Vec3::new(0.0, 0.0, 0.0)
        };
    } else {
        *result = opt;
    }
    for (i, plane) in planes.iter().enumerate() {
        if plane.normal.dot(plane.point.sub(*result)) > 0.0 {
            let previous = *result;
            if !lp2(planes, i, radius, opt, direction_opt, result) {
                *result = previous;
                return i;
            }
        }
    }
    planes.len()
}

fn slide_along_tight_planes(planes: &[Plane], radius: f64, opt: Vec3, velocity: Vec3) -> Vec3 {
    if velocity.norm() >= 1.0 || opt.norm() <= 1.0 {
        return velocity;
    }
    let room = radius * radius - velocity.dot(velocity);
    if room <= 1e-8 {
        return velocity;
    }
    let tight: Vec<Vec3> = planes
        .iter()
        .filter(|plane| plane.normal.dot(velocity.sub(plane.point)) <= 1e-6)
        .map(|plane| plane.normal)
        .collect();
    if tight.is_empty() {
        return velocity;
    }
    let axes = [
        Vec3::new(0.0, 1.0, 0.0),
        Vec3::new(0.0, -1.0, 0.0),
        Vec3::new(0.0, 0.0, 1.0),
        Vec3::new(0.0, 0.0, -1.0),
    ];
    for axis in axes {
        let mut direction = axis;
        for normal in &tight {
            direction = direction.sub(normal.scale(direction.dot(*normal)));
        }
        let length = direction.norm();
        if length < 1e-8 {
            continue;
        }
        direction = direction.scale(1.0 / length);
        let along = velocity.dot(direction);
        let limit = -along + (along * along + room).sqrt();
        if limit <= 1e-6 {
            continue;
        }
        let mut low = 0.0;
        let mut high = limit;
        for _ in 0..24 {
            let mid = 0.5 * (low + high);
            let candidate = velocity.add(direction.scale(mid));
            let feasible = planes
                .iter()
                .all(|plane| plane.normal.dot(candidate.sub(plane.point)) >= -1e-8);
            if feasible {
                low = mid;
            } else {
                high = mid;
            }
        }
        if low > 1e-4 {
            return velocity.add(direction.scale(low));
        }
    }
    velocity
}

fn lp4(planes: &[Plane], begin: usize, radius: f64, result: &mut Vec3) {
    let mut distance = 0.0;
    for i in begin..planes.len() {
        if planes[i].normal.dot(planes[i].point.sub(*result)) <= distance {
            continue;
        }
        let mut projected = Vec::new();
        for earlier in planes.iter().take(i) {
            let crossed = cross(earlier.normal, planes[i].normal);
            let mut plane = Plane {
                point: Vec3::new(0.0, 0.0, 0.0),
                normal: Vec3::new(0.0, 0.0, 0.0),
            };
            if crossed.dot(crossed) <= LP_EPS {
                if planes[i].normal.dot(earlier.normal) > 0.0 {
                    continue;
                }
                plane.point = planes[i].point.add(earlier.point).scale(0.5);
            } else {
                let line_normal = cross(crossed, planes[i].normal);
                let denom = line_normal.dot(earlier.normal);
                let along = earlier.point.sub(planes[i].point).dot(earlier.normal) / denom;
                plane.point = planes[i].point.add(line_normal.scale(along));
            }
            let normal = earlier.normal.sub(planes[i].normal);
            let n = normal.norm();
            plane.normal = if n > 1e-12 {
                normal.scale(1.0 / n)
            } else {
                normal
            };
            projected.push(plane);
        }
        let previous = *result;
        if lp3(&projected, radius, planes[i].normal, true, result) < projected.len() {
            *result = previous;
        }
        distance = planes[i].normal.dot(planes[i].point.sub(*result));
    }
}

/// Compute a collision-avoiding velocity using 3D ORCA half-plane projection.
pub fn orca_step(agent: &AgentState, neighbors: &[AgentState], horizon: f64) -> Vec3 {
    if !agent.max_speed.is_finite() || agent.max_speed <= 0.0 {
        return Vec3::new(0.0, 0.0, 0.0);
    }
    if !agent.radius.is_finite() || agent.radius < 0.0 {
        return agent.pref_vel.clamp_norm(agent.max_speed);
    }
    if !finite_vec(agent.pos) || !finite_vec(agent.vel) || !finite_vec(agent.pref_vel) {
        return Vec3::new(0.0, 0.0, 0.0);
    }
    let tau = if horizon.is_finite() {
        horizon.max(1e-3)
    } else {
        1e-3
    };
    let mut planes: Vec<Plane> = Vec::with_capacity(neighbors.len());
    let cut_plane = |rel_pos: Vec3, rel_vel: Vec3, dir: Vec3, min_sep: f64, inv_t: f64| {
        let w = rel_vel.sub(rel_pos.scale(inv_t));
        let w_len = w.norm();
        let n = if w_len > 1e-12 {
            w.scale(1.0 / w_len)
        } else {
            dir.scale(-1.0)
        };
        (n, n.scale(min_sep * inv_t - w_len))
    };
    for n in neighbors {
        if !n.radius.is_finite() || n.radius < 0.0 || !finite_vec(n.pos) || !finite_vec(n.vel) {
            continue;
        }
        let rel_pos = n.pos.sub(agent.pos);
        let dist_sq = rel_pos.dot(rel_pos);
        if dist_sq < 1e-18
            && n.vel == agent.vel
            && n.pref_vel == agent.pref_vel
            && n.radius == agent.radius
        {
            continue;
        }
        let min_sep = agent.radius + n.radius;
        let (dist, dir, rel_vel) = if dist_sq < 1e-18 {
            (0.0, Vec3::new(1.0, 0.0, 0.0), agent.vel.sub(n.vel))
        } else {
            let dist = dist_sq.sqrt();
            (dist, rel_pos.scale(1.0 / dist), agent.vel.sub(n.vel))
        };
        let (normal, u) = if dist > min_sep {
            let inv_tau = 1.0 / tau;
            let w = rel_vel.sub(rel_pos.scale(inv_tau));
            let dot = w.dot(rel_pos);
            if dot < 0.0 && dot * dot > min_sep * min_sep * w.dot(w) {
                cut_plane(rel_pos, rel_vel, dir, min_sep, inv_tau)
            } else {
                let perp = rel_vel.sub(dir.scale(rel_vel.dot(dir)));
                let perp_len = perp.norm();
                if perp_len > 1e-12 {
                    let normal = perp
                        .scale((dist_sq - min_sep * min_sep).sqrt() / (dist * perp_len))
                        .sub(dir.scale(min_sep / dist));
                    (normal, normal.scale(-rel_vel.dot(normal)))
                } else {
                    let normal = dir.scale(-1.0);
                    (
                        normal,
                        normal.scale(rel_vel.dot(dir) - (dist - min_sep) * inv_tau),
                    )
                }
            }
        } else {
            cut_plane(rel_pos, rel_vel, dir, min_sep, 1.0 / tau.min(0.1))
        };
        let still = n.vel == Vec3::new(0.0, 0.0, 0.0) && n.pref_vel == Vec3::new(0.0, 0.0, 0.0);
        planes.push(Plane {
            point: agent.vel.add(u.scale(if still { 1.0 } else { 0.5 })),
            normal,
        });
    }
    let mut velocity = Vec3::new(0.0, 0.0, 0.0);
    let failed = lp3(
        &planes,
        agent.max_speed,
        agent.pref_vel,
        false,
        &mut velocity,
    );
    if failed < planes.len() {
        lp4(&planes, failed, agent.max_speed, &mut velocity);
    }
    slide_along_tight_planes(&planes, agent.max_speed, agent.pref_vel, velocity)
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
    fn head_on_nan_horizon_stays_at_the_floor() {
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
        let v = orca_step(&a, &[b], f64::NAN);
        assert_eq!(v.x, -2.0);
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
        let v = orca_step(&a, &[n_x, n_y], 2.0);
        assert!((v.x + 0.25).abs() < 1e-9 && (v.y + 0.25).abs() < 1e-9);
    }

    #[test]
    fn zero_or_negative_speed_limit_returns_zero() {
        let stopped = AgentState {
            pos: Vec3::new(0.0, 0.0, 0.0),
            vel: Vec3::new(0.0, 0.0, 0.0),
            pref_vel: Vec3::new(5e-13, 0.0, 0.0),
            radius: 0.5,
            max_speed: 0.0,
        };
        assert_eq!(orca_step(&stopped, &[], 1.0), Vec3::new(0.0, 0.0, 0.0));
        let reversed = AgentState {
            pos: Vec3::new(0.0, 0.0, 0.0),
            vel: Vec3::new(0.0, 0.0, 0.0),
            pref_vel: Vec3::new(1.0, 0.0, 0.0),
            radius: 0.5,
            max_speed: -1.0,
        };
        assert_eq!(orca_step(&reversed, &[], 1.0), Vec3::new(0.0, 0.0, 0.0));
    }

    #[test]
    fn negative_radius_returns_preferred_velocity() {
        let agent = AgentState {
            pos: Vec3::new(0.0, 0.0, 0.0),
            vel: Vec3::new(0.0, 1.0, 0.0),
            pref_vel: Vec3::new(0.0, 1.0, 0.0),
            radius: -1.0,
            max_speed: 2.0,
        };
        let neighbor = AgentState {
            pos: Vec3::new(1.0, 0.0, 0.0),
            vel: Vec3::new(0.0, 0.0, 0.0),
            pref_vel: Vec3::new(0.0, 0.0, 0.0),
            radius: -1.0,
            max_speed: 2.0,
        };
        let velocity = orca_step(&agent, &[neighbor], 1.0);
        assert_eq!(velocity, Vec3::new(0.0, 1.0, 0.0));
    }

    fn stopped(radius: f64, pref: Vec3, max_speed: f64) -> AgentState {
        AgentState {
            pos: Vec3::new(0.0, 0.0, 0.0),
            vel: Vec3::new(0.0, 0.0, 0.0),
            pref_vel: pref,
            radius,
            max_speed,
        }
    }

    #[test]
    fn coincident_agents_separate_along_unit_x() {
        let mut neighbor = stopped(0.5, Vec3::new(0.0, 1.0, 0.0), 2.0);
        neighbor.pos = Vec3::new(1.0, 2.0, 3.0);
        let mut agent = neighbor;
        agent.pref_vel = Vec3::new(0.0, 0.0, 0.0);
        let velocity = orca_step(&agent, &[neighbor], 1.0);
        assert_eq!(velocity, Vec3::new(-2.0, 0.0, 0.0));
    }

    #[test]
    fn nan_radius_does_not_open_a_half_plane() {
        let agent = stopped(f64::NAN, Vec3::new(0.0, 1.0, 0.0), 2.0);
        let mut blocker = stopped(0.5, Vec3::new(0.0, 0.0, 0.0), 2.0);
        blocker.pos = Vec3::new(0.2, 0.0, 0.0);
        blocker.vel = Vec3::new(-1.0, 0.0, 0.0);
        assert_eq!(orca_step(&agent, &[blocker], 1.0), Vec3::new(0.0, 1.0, 0.0));
        let mut nan_neighbor = stopped(f64::NAN, Vec3::new(0.0, 0.0, 0.0), 2.0);
        nan_neighbor.pos = Vec3::new(0.2, 0.0, 0.0);
        nan_neighbor.vel = Vec3::new(-1.0, 0.0, 0.0);
        let clear = stopped(0.5, Vec3::new(1.0, 0.0, 0.0), 2.0);
        assert_eq!(orca_step(&clear, &[nan_neighbor], 1.0), clear.pref_vel);
    }

    #[test]
    fn non_finite_state_stays_finite() {
        let mut agent = stopped(0.5, Vec3::new(1.0, 0.0, 0.0), 2.0);
        agent.pos.x = f64::NAN;
        assert_eq!(orca_step(&agent, &[], 1.0), Vec3::new(0.0, 0.0, 0.0));
        let mut nan_neighbor = stopped(0.5, Vec3::new(0.0, 0.0, 0.0), 2.0);
        nan_neighbor.pos.x = f64::INFINITY;
        let clear = stopped(0.5, Vec3::new(1.0, 0.0, 0.0), 2.0);
        assert_eq!(
            orca_step(&clear, &[nan_neighbor], f64::INFINITY),
            clear.pref_vel
        );
    }

    #[test]
    fn crowded_half_planes_stay_on_the_speed_sphere() {
        let agent = AgentState {
            pos: Vec3::new(0.0, 0.0, 0.0),
            vel: Vec3::new(0.0, 0.0, 0.0),
            pref_vel: Vec3::new(2.0, 2.0, 0.0),
            radius: 0.5,
            max_speed: 1.0,
        };
        let blocker = AgentState {
            pos: Vec3::new(-0.5, 0.0, 0.0),
            vel: Vec3::new(-2.0, 0.0, 0.0),
            pref_vel: Vec3::new(-2.0, 0.0, 0.0),
            radius: 0.5,
            max_speed: 1.0,
        };
        let velocity = orca_step(&agent, &[blocker, blocker, blocker], 1.0);
        assert!((velocity.x - 1.0).abs() < 1e-6);
        assert!(velocity.y.abs() < 1e-6 && velocity.z.abs() < 1e-6);
        assert!(velocity.norm() <= 1.0 + 1e-9);
    }
}
