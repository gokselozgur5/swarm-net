"""3D no-fly zone primitives and geofence boundary enforcement."""

from dataclasses import dataclass, field
import math
from typing import Iterable, List

from swarm_net.models import Vec3, _opened_number


_UNWRAP_DEPTH = 32


def _unwrap_singleton(value, kinds=(list, tuple, set, frozenset), stop=None):
    """Open nested one-item containers, stopping on a cycle or the depth limit."""
    seen = set()
    for _ in range(_UNWRAP_DEPTH):
        if stop is not None and stop(value):
            return value
        if not isinstance(value, kinds) or len(value) != 1 or id(value) in seen:
            return value
        seen.add(id(value))
        value = value[0] if isinstance(value, (list, tuple)) else next(iter(value))
    return value


def _real_number(value) -> bool:
    """Return True when value is a finite number."""
    return (
        not isinstance(value, bool)
        and isinstance(value, (int, float))
        and math.isfinite(value)
    )


def _point_is_real(pos) -> bool:
    """Return True when pos is a point with finite components."""
    return (
        isinstance(pos, Vec3)
        and _real_number(pos.x)
        and _real_number(pos.y)
        and _real_number(pos.z)
    )


def _finite_corner(corner):
    """Return a finite corner, opening nested one-item sequences or a component."""
    corner = _opened_number(corner)
    if _point_is_real(corner):
        return corner
    if not isinstance(corner, Vec3):
        return None
    coords = tuple(_opened_number(value) for value in (corner.x, corner.y, corner.z))
    if all(_real_number(value) for value in coords):
        return Vec3(*coords)
    return None


def _box_is_real(lo, hi) -> bool:
    """Return True when both corners are finite and ordered."""
    return (
        _point_is_real(lo)
        and _point_is_real(hi)
        and lo.x <= hi.x
        and lo.y <= hi.y
        and lo.z <= hi.z
    )


def _point_from(value):
    """Return a point from a Vec3, three numbers, or x/y/z fields."""
    value = _unwrap_singleton(value)
    if _point_is_real(value):
        return value
    coords = None
    if isinstance(value, (list, tuple)) and len(value) == 3:
        coords = tuple(_opened_number(item) for item in value)
    elif isinstance(value, dict):
        coords = tuple(_opened_number(value.get(name)) for name in ("x", "y", "z"))
    if coords is not None and all(_real_number(item) for item in coords):
        return Vec3(coords[0], coords[1], coords[2])
    return None


def _box_from_center(center, size):
    """Return a box around a center with the given full size."""
    middle, span = _point_from(center), _point_from(size)
    if middle is None or span is None:
        return None
    return NoFlyBox(
        Vec3(middle.x - span.x / 2.0, middle.y - span.y / 2.0, middle.z - span.z / 2.0),
        Vec3(middle.x + span.x / 2.0, middle.y + span.y / 2.0, middle.z + span.z / 2.0),
    )


def _center_xy(center):
    """Return the horizontal center from a point, numbers, or x/y fields."""
    center = _unwrap_singleton(center)
    if isinstance(center, (list, tuple)) and len(center) in (2, 3):
        opened = tuple(_opened_number(item) for item in center)
        if all(_real_number(n) for n in opened):
            return opened[0], opened[1]
    if _point_is_real(center):
        return center.x, center.y
    if isinstance(center, dict):
        x = _opened_number(center.get("x"))
        y = _opened_number(center.get("y"))
        z = _opened_number(center.get("z"))
        if _real_number(x) and _real_number(y) and ("z" not in center or _real_number(z)):
            return x, y
    return None


def _field_corners(value):
    """Return two corners from min and max axis fields."""
    if not isinstance(value, dict):
        return None
    lo = tuple(_opened_number(value.get(name)) for name in ("min_x", "min_y", "min_z"))
    hi = tuple(_opened_number(value.get(name)) for name in ("max_x", "max_y", "max_z"))
    if not all(_real_number(item) for item in (*lo, *hi)):
        return None
    return Vec3(*lo), Vec3(*hi)


def _as_zone(value):
    """Return a zone, reading two corners as a box."""
    if isinstance(value, (NoFlyCylinder, NoFlyBox)):
        return value
    if isinstance(value, GeofenceBounds):
        return NoFlyBox(value.min_corner, value.max_corner)
    if isinstance(value, (list, tuple)) and len(value) == 2:
        lo, hi = _point_from(value[0]), _point_from(value[1])
        if lo is not None and hi is not None:
            return NoFlyBox(lo, hi)
        center, radius = value
        radius = _opened_number(radius)
        xy = _center_xy(center) if _real_number(radius) else None
        if xy is not None:
            return NoFlyCylinder(xy[0], xy[1], radius)
    if isinstance(value, (list, tuple)) and len(value) == 6:
        opened = tuple(_opened_number(item) for item in value)
        if all(_real_number(item) for item in opened):
            return NoFlyBox(Vec3(*opened[:3]), Vec3(*opened[3:]))
    if isinstance(value, (list, tuple)) and len(value) in (3, 4, 5):
        opened = tuple(_opened_number(item) for item in value)
        if all(_real_number(item) for item in opened):
            return NoFlyCylinder(*opened)
    if isinstance(value, dict):
        cx, cy, radius = (
            _opened_number(value.get("center_x")),
            _opened_number(value.get("center_y")),
            value.get("radius"),
        )
        center = value.get("center")
        if not (_real_number(cx) and _real_number(cy)):
            xy = _center_xy(center)
            if xy is None:
                xy = _center_xy(value)
            if xy is not None:
                cx, cy = xy
        radius = _opened_number(radius)
        if _real_number(cx) and _real_number(cy) and _real_number(radius):
            floor = value.get("min_z")
            ceiling = value.get("max_z")
            return NoFlyCylinder(
                cx,
                cy,
                radius,
                0.0 if floor is None else _opened_number(floor),
                float("inf") if ceiling is None else _opened_number(ceiling),
            )
        lo, hi = _point_from(value.get("min_corner")), _point_from(value.get("max_corner"))
        if lo is None or hi is None:
            pair = _field_corners(value)
            if pair is not None:
                lo, hi = pair
        if lo is not None and hi is not None:
            return NoFlyBox(lo, hi)
        box = _box_from_center(value.get("center"), value.get("size"))
        if box is None:
            box = _box_from_center(value, value.get("size"))
        if box is not None:
            return box
    return None


def _zone_entries(zones):
    """Return one zone intact, or the values of a map of zones."""
    if isinstance(zones, GeofenceBounds):
        return (_as_zone(zones),)
    if isinstance(zones, dict):
        one = _as_zone(zones)
        return (one,) if one is not None else tuple(zones.values())
    if isinstance(zones, (list, tuple)) and zones:
        one = _as_zone(zones)
        if one is not None and not all(_as_zone(item) is not None for item in zones):
            return (one,)
    return zones


def _margin(value) -> float:
    """Return a numeric margin, or zero when the reading is not a number."""
    value = _opened_number(value)
    if _real_number(value):
        return float(value)
    return 0.0


def _clip_axis(
    v0: float, dv: float, lo: float, hi: float, t_lo: float, t_hi: float
) -> tuple[float, float] | None:
    if lo > hi:
        lo, hi = hi, lo
    if 0.0 < abs(dv) <= 1e-12 and not (lo <= v0 <= hi):
        raise ValueError("axis span must exceed 1e-12")
    if abs(dv) <= 1e-12:
        return (t_lo, t_hi) if lo <= v0 <= hi else None
    a, b = (lo - v0) / dv, (hi - v0) / dv
    n_lo, n_hi = max(t_lo, min(a, b)), min(t_hi, max(a, b))
    return (n_lo, n_hi) if n_lo <= n_hi else None


@dataclass(frozen=True)
class NoFlyCylinder:
    """Vertical 3D cylindrical no-fly zone."""

    center_x: float
    center_y: float
    radius: float
    min_z: float = 0.0
    max_z: float = float("inf")

    def _measured(self):
        """Return the cylinder numbers, opening a one-item sequence."""
        return tuple(
            _opened_number(value)
            for value in (self.center_x, self.center_y, self.radius, self.min_z, self.max_z)
        )

    def geometry_is_real(self) -> bool:
        """Return True when the cylinder can be measured."""
        center_x, center_y, radius, min_z, top = self._measured()
        return (
            _real_number(center_x)
            and _real_number(center_y)
            and _real_number(radius)
            and radius >= 0.0
            and _real_number(min_z)
            and (top == float("inf") or _real_number(top))
        )

    def contains(self, pos: Vec3, margin: float = 0.0) -> bool:
        """Return True if pos lies inside the cylinder plus margin."""
        if not self.geometry_is_real():
            return False
        center_x, center_y, radius, min_z, max_z = self._measured()
        margin = _margin(margin)
        z0, z1 = (min_z, max_z) if min_z <= max_z else (max_z, min_z)
        if pos.z < z0 - margin or pos.z > z1 + margin:
            return False
        dx = pos.x - center_x
        dy = pos.y - center_y
        return math.hypot(dx, dy) <= radius + margin

    def intersects_segment(self, start: Vec3, end: Vec3, margin: float = 0.0) -> bool:
        """Return True if the segment intersects the cylinder expanded by margin."""
        if not self.geometry_is_real():
            return False
        center_x, center_y, radius, min_z, max_z = self._measured()
        margin = _margin(margin)
        z0, z1 = (min_z, max_z) if min_z <= max_z else (max_z, min_z)
        clipped = _clip_axis(
            start.z,
            end.z - start.z,
            z0 - margin,
            z1 + margin,
            0.0,
            1.0,
        )
        if clipped is None:
            return False
        t_lo, t_hi = clipped
        dx, dy = end.x - start.x, end.y - start.y
        ax = start.x + t_lo * dx
        ay = start.y + t_lo * dy
        sx, sy = (t_hi - t_lo) * dx, (t_hi - t_lo) * dy
        ss = sx * sx + sy * sy
        if 0.0 < ss <= 1e-12:
            raise ValueError("clipped span squared must exceed 1e-12")
        if ss <= 1e-12:
            return math.hypot(ax - center_x, ay - center_y) <= radius + margin
        u = max(
            0.0,
            min(
                1.0,
                ((center_x - ax) * sx + (center_y - ay) * sy) / ss,
            ),
        )
        return (
            math.hypot(ax + u * sx - center_x, ay + u * sy - center_y)
            <= radius + margin
        )


@dataclass(frozen=True)
class NoFlyBox:
    """Axis-aligned 3D box no-fly zone."""

    min_corner: Vec3
    max_corner: Vec3

    def _corner(self, corner: Vec3) -> Vec3 | None:
        """Return a finite corner, opening a one-item component."""
        return _finite_corner(corner)

    def geometry_is_real(self) -> bool:
        """Return True when both corners are finite points."""
        return self._corner(self.min_corner) is not None and self._corner(self.max_corner) is not None

    def _axis(self, a: float, b: float) -> tuple[float, float]:
        return (a, b) if a <= b else (b, a)

    def contains(self, pos: Vec3, margin: float = 0.0) -> bool:
        """Return True if pos lies inside the box plus margin."""
        lo, hi = self._corner(self.min_corner), self._corner(self.max_corner)
        if lo is None or hi is None:
            return False
        margin = _margin(margin)
        lx, hx = self._axis(lo.x, hi.x)
        ly, hy = self._axis(lo.y, hi.y)
        lz, hz = self._axis(lo.z, hi.z)
        return lx - margin <= pos.x <= hx + margin and ly - margin <= pos.y <= hy + margin and lz - margin <= pos.z <= hz + margin

    def intersects_segment(self, start: Vec3, end: Vec3, margin: float = 0.0) -> bool:
        """Return True if the segment intersects the box expanded by margin."""
        lo, hi = self._corner(self.min_corner), self._corner(self.max_corner)
        if lo is None or hi is None:
            return False
        margin = _margin(margin)
        t_lo, t_hi = 0.0, 1.0
        for v0, dv, a, b in (
            (start.x, end.x - start.x, *self._axis(lo.x, hi.x)),
            (start.y, end.y - start.y, *self._axis(lo.y, hi.y)),
            (start.z, end.z - start.z, *self._axis(lo.z, hi.z)),
        ):
            clipped = _clip_axis(v0, dv, a - margin, b + margin, t_lo, t_hi)
            if clipped is None:
                return False
            t_lo, t_hi = clipped
        return True


@dataclass(frozen=True)
class GeofenceBounds:
    """Outer 3D operational bounding box."""

    min_corner: Vec3
    max_corner: Vec3

    def geometry_is_real(self) -> bool:
        """Return True when both corners are finite points."""
        return _finite_corner(self.min_corner) is not None and _finite_corner(self.max_corner) is not None

    def clamp(self, pos: Vec3) -> Vec3:
        """Clamp pos to stay within the operational bounds."""
        lo, hi = _finite_corner(self.min_corner), _finite_corner(self.max_corner)
        if lo is None or hi is None:
            return pos

        def axis(value: float, a: float, b: float) -> float:
            low, high = (a, b) if a <= b else (b, a)
            return min(max(value, low), high)

        return Vec3(
            x=axis(pos.x, lo.x, hi.x),
            y=axis(pos.y, lo.y, hi.y),
            z=axis(pos.z, lo.z, hi.z),
        )


class GeofenceManager:
    """Enforces 3D geofence bounds and no-fly zone rerouting."""

    def __init__(
        self,
        bounds: object = None,
        zones: Iterable[NoFlyCylinder | NoFlyBox] = (),
        safety_margin: float = 2.0,
    ) -> None:
        """Initialize manager with optional bounds and no-fly zones."""
        self.bounds = bounds
        if isinstance(zones, (NoFlyCylinder, NoFlyBox)):
            zones = (zones,)
        elif isinstance(zones, (dict, GeofenceBounds)):
            zones = _zone_entries(zones)
        self.zones: List[NoFlyCylinder | NoFlyBox] = list(zones)
        self.safety_margin = safety_margin

    def _real_zones(self) -> list:
        """Return only zone objects the step can ask about."""
        zones = self.zones
        if isinstance(zones, (NoFlyCylinder, NoFlyBox)):
            return [zones]
        entries = _zone_entries(zones)
        if isinstance(entries, (set, frozenset)):
            entries = tuple(entries)
        if not isinstance(entries, (list, tuple)):
            return []
        flat: list = []
        for item in entries:
            item = _unwrap_singleton(item, (list, tuple), _as_zone)
            if isinstance(item, (set, frozenset)) or (
                isinstance(item, (list, tuple)) and _as_zone(item) is None
            ):
                for inner in item:
                    inner = _unwrap_singleton(inner, (list, tuple), _as_zone)
                    if isinstance(inner, (set, frozenset)) or (
                        isinstance(inner, (list, tuple)) and _as_zone(inner) is None
                    ):
                        flat.extend(inner)
                    else:
                        flat.append(inner)
            else:
                flat.append(item)
        return [zone for item in flat if (zone := _as_zone(item)) is not None]

    def _real_bounds(self) -> GeofenceBounds | None:
        """Return the operational box when it can be measured."""
        bounds = self.bounds
        for _ in range(4):
            if not isinstance(bounds, (set, frozenset, list, tuple)) or len(bounds) != 1:
                break
            bounds = next(iter(bounds))
        if isinstance(bounds, NoFlyBox):
            bounds = GeofenceBounds(bounds.min_corner, bounds.max_corner)
        if isinstance(bounds, dict):
            box = _box_from_center(bounds.get("center"), bounds.get("size"))
            if box is None:
                box = _box_from_center(bounds, bounds.get("size"))
            if box is not None:
                bounds = GeofenceBounds(box.min_corner, box.max_corner)
            else:
                pair = _field_corners(bounds)
                if pair is not None:
                    bounds = GeofenceBounds(*pair)
                else:
                    points = [point for value in bounds.values() if (point := _point_from(value)) is not None]
                    bounds = GeofenceBounds(points[0], points[1]) if len(points) == 2 else None
        elif isinstance(bounds, (list, tuple)) and len(bounds) == 6:
            opened = tuple(_opened_number(item) for item in bounds)
            coords: list[float] = []
            for item in opened:
                if isinstance(item, bool) or not isinstance(item, (int, float)) or not math.isfinite(item):
                    break
                coords.append(float(item))
            if len(coords) == 6:
                bounds = GeofenceBounds(Vec3(*coords[:3]), Vec3(*coords[3:]))
        elif isinstance(bounds, (list, tuple, set, frozenset)) and len(bounds) == 2:
            pair = tuple(bounds)
            lo, hi = _point_from(pair[0]), _point_from(pair[1])
            bounds = GeofenceBounds(lo, hi) if lo is not None and hi is not None else None
        if isinstance(bounds, GeofenceBounds) and bounds.geometry_is_real():
            return bounds
        return None

    def is_safe(self, pos: Vec3) -> bool:
        """Return True if pos is inside bounds and outside all no-fly zones."""
        if not _point_is_real(pos):
            return False
        bounds = self._real_bounds()
        if bounds is not None and bounds.clamp(pos) != pos:
            return False
        return not any(z.contains(pos, self.safety_margin) for z in self._real_zones())

    def clamp_position(self, pos: Vec3) -> Vec3:
        """Clamp pos to operational bounds if configured."""
        bounds = self._real_bounds()
        return bounds.clamp(pos) if bounds is not None else pos

    def _hits_new_zone(self, start: Vec3, end: Vec3) -> bool:
        """Return True when the step enters a zone that does not already hold the start."""
        margin = self.safety_margin
        for zone in self._real_zones():
            if zone.contains(start, margin):
                continue
            if zone.contains(end, margin) or zone.intersects_segment(start, end, margin):
                return True
        return False

    def sidestep(self, start: Vec3, goal: Vec3, step_dist: float) -> Vec3 | None:
        """Return the step that avoids a new zone and stays nearest the goal."""
        span = start.distance_to(goal)
        if span < step_dist:
            step_dist = span
        best, best_dist = None, None
        for deg in range(0, 360, 15):
            rad = math.radians(deg)
            cand = Vec3(start.x + math.cos(rad) * step_dist, start.y + math.sin(rad) * step_dist, start.z)
            if self._hits_new_zone(start, cand):
                continue
            dist = cand.distance_to(goal)
            if best_dist is None or dist < best_dist:
                best, best_dist = cand, dist
        return best

    def skirting(self, start: Vec3, end: Vec3) -> bool:
        return not self.is_safe(start) and not self._hits_new_zone(start, end)

    def crawling_out(self, start: Vec3, end: Vec3, goal: Vec3) -> bool:
        """Return True when a step inside a zone moves closer to the goal."""
        if self.is_safe(start) or start.distance_to(goal) <= end.distance_to(goal):
            return False
        margin = self.safety_margin
        for zone in self._real_zones():
            if zone.contains(start, margin):
                continue
            if zone.contains(end, margin) or zone.intersects_segment(start, end, margin):
                return False
        return True

    def leaving(self, start: Vec3, end: Vec3) -> bool:
        """Return True when the step exits a zone without cutting through another."""
        if self.is_safe(start) or not self.is_safe(end):
            return False
        margin = self.safety_margin
        for zone in self._real_zones():
            if zone.contains(start, margin):
                continue
            if zone.intersects_segment(start, end, margin):
                return False
        return True

    def _segment_is_safe(self, start: Vec3, end: Vec3) -> bool:
        """Return True if the segment does not intersect any no-fly zone."""
        margin = self.safety_margin
        return not any(z.intersects_segment(start, end, margin) for z in self._real_zones())

    def reroute_waypoint(self, start: Vec3, goal: Vec3) -> List[Vec3]:
        """Return safe waypoint list from start to goal, adding detour if blocked."""
        clamped_goal = self.clamp_position(goal)
        if start.distance_to(goal) < clamped_goal.distance_to(goal):
            return [goal]
        if clamped_goal != goal and (
            start.distance_to(clamped_goal) > start.distance_to(goal)
            or self.clamp_position(start) != start
        ):
            return [goal]
        if self.is_safe(clamped_goal) and self._segment_is_safe(start, clamped_goal):
            return [clamped_goal]
        midpoint = Vec3(
            (start.x + clamped_goal.x) * 0.5,
            (start.y + clamped_goal.y) * 0.5,
            (start.z + clamped_goal.z) * 0.5,
        )
        for anchor in (midpoint, start):
            detour = self._find_detour(start, anchor, clamped_goal)
            if detour != clamped_goal:
                return [detour, clamped_goal]
        return [clamped_goal]

    def _find_detour(self, start: Vec3, anchor: Vec3, fallback: Vec3) -> Vec3:
        """Probe offsets from anchor for a point with safe legs to start and goal."""
        step = max(_margin(self.safety_margin) * 2.0, 5.0)
        offsets = ((step, 0.0, 0.0), (-step, 0.0, 0.0), (0.0, step, 0.0), (0.0, -step, 0.0), (0.0, 0.0, step))
        for mult in range(1, 40):
            scale = float(mult)
            for ox, oy, oz in offsets:
                cand = Vec3(anchor.x + ox * scale, anchor.y + oy * scale, anchor.z + oz * scale)
                clamped = self.clamp_position(cand)
                if (
                    self.is_safe(clamped)
                    and self._segment_is_safe(start, clamped)
                    and self._segment_is_safe(clamped, fallback)
                ):
                    return clamped
        return fallback
