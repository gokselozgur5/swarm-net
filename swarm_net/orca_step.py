"""3D ORCA half-plane step. Same math as the Rust orca_step."""

from dataclasses import dataclass
import math

from swarm_net.models import Vec3


@dataclass(frozen=True)
class AgentState:
    """Kinematic state for one ORCA agent."""

    pos: Vec3
    vel: Vec3
    pref_vel: Vec3
    radius: float
    max_speed: float


def _add(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x + b.x, a.y + b.y, a.z + b.z)


def _sub(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.x - b.x, a.y - b.y, a.z - b.z)


def _scale(a: Vec3, factor: float) -> Vec3:
    return Vec3(a.x * factor, a.y * factor, a.z * factor)


def _dot(a: Vec3, b: Vec3) -> float:
    return a.x * b.x + a.y * b.y + a.z * b.z


def _norm(a: Vec3) -> float:
    return math.sqrt(_dot(a, a))


def _clamp_norm(a: Vec3, max_norm: float) -> Vec3:
    if not math.isfinite(max_norm):
        raise ValueError("max_norm must be finite")
    if max_norm <= 0.0:
        return Vec3(0.0, 0.0, 0.0)
    length = _norm(a)
    if max_norm < length <= 1e-12:
        raise ValueError("length above max_norm must exceed 1e-12")
    if length > max_norm and length > 1e-12:
        return _scale(a, max_norm / length)
    return a


def _cut_plane(
    rel_pos: Vec3, rel_vel: Vec3, direction: Vec3, min_sep: float, inv_t: float
) -> tuple[Vec3, Vec3]:
    w = _sub(rel_vel, _scale(rel_pos, inv_t))
    w_len = _norm(w)
    if 0.0 < w_len <= 1e-12:
        raise ValueError("w length must exceed 1e-12")
    normal = _scale(w, 1.0 / w_len) if w_len > 1e-12 else _scale(direction, -1.0)
    return normal, _scale(normal, min_sep * inv_t - w_len)


def _finite_vec(value: Vec3) -> bool:
    return math.isfinite(value.x) and math.isfinite(value.y) and math.isfinite(value.z)


_LP_EPS = 1e-5


def _cross(a: Vec3, b: Vec3) -> Vec3:
    return Vec3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x)


def _lp1(
    planes: list[tuple[Vec3, Vec3]],
    plane_no: int,
    line_point: Vec3,
    line_dir: Vec3,
    radius: float,
    opt: Vec3,
    direction_opt: bool,
) -> Vec3 | None:
    dot = _dot(line_point, line_dir)
    discriminant = dot * dot + radius * radius - _dot(line_point, line_point)
    if discriminant < 0.0:
        return None
    root = math.sqrt(discriminant)
    t_left = -dot - root
    t_right = -dot + root
    for point, normal in planes[:plane_no]:
        numerator = _dot(_sub(point, line_point), normal)
        denominator = _dot(line_dir, normal)
        if denominator * denominator <= _LP_EPS:
            if numerator > 0.0:
                return None
            continue
        t = numerator / denominator
        if denominator >= 0.0:
            t_left = max(t_left, t)
        else:
            t_right = min(t_right, t)
        if t_left > t_right:
            return None
    if direction_opt:
        t = t_right if _dot(opt, line_dir) > 0.0 else t_left
    else:
        closest = _dot(line_dir, _sub(opt, line_point))
        t = min(max(closest, t_left), t_right)
    return _add(line_point, _scale(line_dir, t))


def _lp2(
    planes: list[tuple[Vec3, Vec3]],
    plane_no: int,
    radius: float,
    opt: Vec3,
    direction_opt: bool,
) -> Vec3 | None:
    point, normal = planes[plane_no]
    plane_dist = _dot(point, normal)
    radius_sq = radius * radius
    if plane_dist * plane_dist > radius_sq:
        return None
    plane_radius_sq = radius_sq - plane_dist * plane_dist
    center = _scale(normal, plane_dist)
    if direction_opt:
        projected = _sub(opt, _scale(normal, _dot(opt, normal)))
        length_sq = _dot(projected, projected)
        result = center if length_sq <= _LP_EPS else _add(
            center, _scale(projected, math.sqrt(plane_radius_sq / length_sq))
        )
    else:
        result = _add(opt, _scale(normal, _dot(_sub(point, opt), normal)))
        if _dot(result, result) > radius_sq:
            radial = _sub(result, center)
            length_sq = _dot(radial, radial)
            result = _add(center, _scale(radial, math.sqrt(plane_radius_sq / length_sq)))
    for index, (earlier_point, earlier_normal) in enumerate(planes[:plane_no]):
        if _dot(earlier_normal, _sub(earlier_point, result)) <= 0.0:
            continue
        crossed = _cross(earlier_normal, normal)
        if _dot(crossed, crossed) <= _LP_EPS:
            return None
        direction = _scale(crossed, 1.0 / _norm(crossed))
        line_normal = _cross(direction, normal)
        along = _dot(_sub(earlier_point, point), earlier_normal) / _dot(line_normal, earlier_normal)
        solved = _lp1(
            planes,
            index,
            _add(point, _scale(line_normal, along)),
            direction,
            radius,
            opt,
            direction_opt,
        )
        if solved is None:
            return None
        result = solved
    return result


def _lp3(
    planes: list[tuple[Vec3, Vec3]], radius: float, opt: Vec3, direction_opt: bool
) -> tuple[int, Vec3]:
    if direction_opt:
        result = _scale(opt, radius)
    elif _dot(opt, opt) > radius * radius:
        length = _norm(opt)
        if 0.0 < length <= 1e-12:
            raise ValueError("length outside the radius must exceed 1e-12")
        result = _scale(opt, radius / length) if length > 1e-12 else Vec3(0.0, 0.0, 0.0)
    else:
        result = opt
    for index, (point, normal) in enumerate(planes):
        if _dot(normal, _sub(point, result)) > 0.0:
            previous = result
            solved = _lp2(planes, index, radius, opt, direction_opt)
            if solved is None:
                return index, previous
            result = solved
    return len(planes), result


def _lp4(planes: list[tuple[Vec3, Vec3]], begin: int, radius: float, result: Vec3) -> Vec3:
    distance = 0.0
    for index in range(begin, len(planes)):
        point, normal = planes[index]
        if _dot(normal, _sub(point, result)) <= distance:
            continue
        projected: list[tuple[Vec3, Vec3]] = []
        for earlier_point, earlier_normal in planes[:index]:
            crossed = _cross(earlier_normal, normal)
            if _dot(crossed, crossed) <= _LP_EPS:
                if _dot(normal, earlier_normal) > 0.0:
                    continue
                plane_point = _scale(_add(point, earlier_point), 0.5)
            else:
                line_normal = _cross(crossed, normal)
                along = _dot(_sub(earlier_point, point), earlier_normal) / _dot(
                    line_normal, earlier_normal
                )
                plane_point = _add(point, _scale(line_normal, along))
            difference = _sub(earlier_normal, normal)
            length = _norm(difference)
            plane_normal = _scale(difference, 1.0 / length) if length > 1e-12 else difference
            projected.append((plane_point, plane_normal))
        previous = result
        failed, result = _lp3(projected, radius, normal, True)
        if failed < len(projected):
            result = previous
        distance = _dot(normal, _sub(point, result))
    return result


def _slide_along_tight_planes(
    planes: list[tuple[Vec3, Vec3]], radius: float, opt: Vec3, velocity: Vec3
) -> Vec3:
    if _norm(velocity) >= 1.0 or _norm(opt) <= 1.0:
        return velocity
    room = radius * radius - _dot(velocity, velocity)
    if room <= 1e-8:
        return velocity
    tight = [
        normal
        for point, normal in planes
        if _dot(normal, _sub(velocity, point)) <= 1e-6
    ]
    if not tight:
        return velocity
    for axis in (
        Vec3(0.0, 1.0, 0.0),
        Vec3(0.0, -1.0, 0.0),
        Vec3(0.0, 0.0, 1.0),
        Vec3(0.0, 0.0, -1.0),
    ):
        direction = axis
        for normal in tight:
            direction = _sub(direction, _scale(normal, _dot(direction, normal)))
        length = _norm(direction)
        if length < 1e-8:
            continue
        direction = _scale(direction, 1.0 / length)
        along = _dot(velocity, direction)
        limit = -along + math.sqrt(along * along + room)
        if limit <= 1e-6:
            continue
        low, high = 0.0, limit
        for _ in range(24):
            mid = 0.5 * (low + high)
            candidate = _add(velocity, _scale(direction, mid))
            if all(_dot(normal, _sub(candidate, point)) >= -1e-8 for point, normal in planes):
                low = mid
            else:
                high = mid
        if low > 1e-4:
            return _add(velocity, _scale(direction, low))
    return velocity


def _solve_planes(planes: list[tuple[Vec3, Vec3]], radius: float, opt: Vec3) -> Vec3:
    failed, velocity = _lp3(planes, radius, opt, False)
    if failed < len(planes):
        velocity = _lp4(planes, failed, radius, velocity)
    return _slide_along_tight_planes(planes, radius, opt, velocity)


def orca_step(agent: AgentState, neighbors: list[AgentState], horizon: float) -> Vec3:
    """Return a collision-avoiding velocity for one agent."""
    if not math.isfinite(agent.max_speed) or agent.max_speed <= 0.0:
        return Vec3(0.0, 0.0, 0.0)
    if not math.isfinite(agent.radius) or agent.radius < 0.0:
        return _clamp_norm(agent.pref_vel, agent.max_speed)
    if not _finite_vec(agent.pos) or not _finite_vec(agent.vel) or not _finite_vec(agent.pref_vel):
        return Vec3(0.0, 0.0, 0.0)
    if math.isfinite(horizon) and horizon < 1e-3:
        raise ValueError("horizon must be at least 1e-3")
    tau = max(horizon, 1e-3) if math.isfinite(horizon) else 1e-3
    planes: list[tuple[Vec3, Vec3]] = []
    for neighbor in neighbors:
        if (
            not math.isfinite(neighbor.radius)
            or neighbor.radius < 0.0
            or not _finite_vec(neighbor.pos)
            or not _finite_vec(neighbor.vel)
        ):
            continue
        rel_pos = _sub(neighbor.pos, agent.pos)
        dist_sq = _dot(rel_pos, rel_pos)
        if (
            dist_sq < 1e-18
            and neighbor.vel == agent.vel
            and neighbor.pref_vel == agent.pref_vel
            and neighbor.radius == agent.radius
        ):
            continue
        min_sep = agent.radius + neighbor.radius
        if dist_sq < 1e-18:
            dist = 0.0
            direction = Vec3(1.0, 0.0, 0.0)
        else:
            dist = math.sqrt(dist_sq)
            direction = _scale(rel_pos, 1.0 / dist)
        rel_vel = _sub(agent.vel, neighbor.vel)
        if dist > min_sep:
            inv_tau = 1.0 / tau
            closing = _sub(rel_vel, _scale(rel_pos, inv_tau))
            dot = _dot(closing, rel_pos)
            if dot < 0.0 and dot * dot > min_sep * min_sep * _dot(closing, closing):
                normal, effort = _cut_plane(rel_pos, rel_vel, direction, min_sep, inv_tau)
            else:
                perp = _sub(rel_vel, _scale(direction, _dot(rel_vel, direction)))
                perp_len = _norm(perp)
                if perp_len > 1e-12:
                    normal = _sub(
                        _scale(perp, math.sqrt(dist_sq - min_sep * min_sep) / (dist * perp_len)),
                        _scale(direction, min_sep / dist),
                    )
                    effort = _scale(normal, -_dot(rel_vel, normal))
                else:
                    normal = _scale(direction, -1.0)
                    effort = _scale(normal, _dot(rel_vel, direction) - (dist - min_sep) * inv_tau)
        else:
            normal, effort = _cut_plane(rel_pos, rel_vel, direction, min_sep, 1.0 / min(tau, 0.1))
        still = neighbor.vel == Vec3(0.0, 0.0, 0.0) and neighbor.pref_vel == Vec3(0.0, 0.0, 0.0)
        planes.append((_add(agent.vel, _scale(effort, 1.0 if still else 0.5)), normal))
    return _solve_planes(planes, agent.max_speed, agent.pref_vel)
