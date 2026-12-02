"""Short static-obstacle escapes and conservative live scan zones."""
import json
import math

import numpy as np

from motion_policy import RETREAT_DISTANCE

SHORT_RETREAT_M = 0.25
VERY_SHORT_RETREAT_M = 0.15
RETREAT_SPEED = 0.15
_HARD_PADDING = 0.02
_OUTER_PADDING = 0.07


def body_stop_radius(radius: float) -> float:
    return radius + _HARD_PADDING


def scan_clearance(points: np.ndarray) -> float:
    """Nearest return in base_link; callers separately check scan freshness."""
    return float(np.hypot(points[:, 0], points[:, 1]).min(initial=math.inf))


def closest_return(points: np.ndarray) -> str:
    """Describe the nearest live return in base_link for a stopped robot."""
    if not len(points):
        return 'no LiDAR returns'
    ranges = np.hypot(points[:, 0], points[:, 1])
    i = int(ranges.argmin())
    x, y = points[i, :2]
    return f'closest LiDAR return {ranges[i]:.2f} m (x={x:+.2f}, y={y:+.2f} m)'


def outer_stop_clear(points: np.ndarray, radius: float) -> bool:
    return scan_clearance(points) > (radius+_OUTER_PADDING)/math.cos(math.pi/32)+0.01


def scan_escape_clear(points: np.ndarray, radius: float, direction: int, distance: float,
                      *, require_gain: bool = True) -> bool:
    """Require a return-free swept stop envelope and increasing live clearance."""
    x, y = direction*points[:, 0], points[:, 1]
    front = distance + _OUTER_PADDING-_HARD_PADDING
    dx = x-np.clip(x, 0.0, front)
    envelope = (radius+_HARD_PADDING+1e-5)/math.cos(math.pi/32)
    if np.any(np.hypot(dx, y) <= envelope):
        return False
    if not require_gain:
        return True
    finish = np.hypot(x-distance, y).min(initial=math.inf)
    return finish >= min(scan_clearance(points)+0.025, radius+_OUTER_PADDING+0.01)


def _stop_polygon(radius: float, shift: float) -> str:
    # The hull of two circumscribed disks is a conservative swept disk.
    n = 32
    r = (radius + 1e-5) / math.cos(math.pi/n)
    rim = [(r*math.cos(2*math.pi*i/n), r*math.sin(2*math.pi*i/n)) for i in range(n)]
    points = sorted(set(rim + [(x+shift, y) for x, y in rim]))

    def half(vertices):
        result = []
        for p in vertices:
            while len(result) >= 2:
                a, b = result[-2:]
                if (b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0]) > 0:
                    break
                result.pop()
            result.append(p)
        return result[:-1]

    return json.dumps(half(points) + half(reversed(points)))


def configure_escape_stop(config: dict, radius: float) -> None:
    """Keep full-radius stops for turns, and check the travel side at crawl speed."""
    params = config['collision_monitor']['ros__parameters']
    zone = params['StopZone']
    outer = zone.pop('radius')
    hard = body_stop_radius(radius)
    if hard >= outer or zone.get('type') != 'circle' or zone.get('action_type') != 'stop':
        raise ValueError('Unexpected circular stop zone in cooperative navigation')
    params['BodyStop'] = {'type': 'circle', 'action_type': 'stop',
                          'radius': hard, 'min_points': 2, 'enabled': True, 'visualize': False}
    params['polygons'].insert(0, 'BodyStop')
    zone.update(type='velocity_polygon', holonomic=False,
                velocity_polygons=['crawl_forward', 'crawl_reverse', 'full'])
    zone['crawl_forward'] = dict(points=_stop_polygon(hard, outer-hard),
                                 linear_min=0.02, linear_max=RETREAT_SPEED+0.01,
                                 theta_min=-0.05, theta_max=0.05)
    zone['crawl_reverse'] = dict(points=_stop_polygon(hard, hard-outer),
                                 linear_min=-RETREAT_SPEED-0.01, linear_max=-0.02,
                                 theta_min=-0.05, theta_max=0.05)
    zone['full'] = dict(points=_stop_polygon(outer, 0.0), linear_min=-10.0,
                        linear_max=10.0, theta_min=-10.0, theta_max=10.0)


class WallEscape:
    """Offer each verified straight escape once at an unchanged local start."""

    def __init__(self) -> None:
        self.anchor: tuple | None = None
        self.used: set[tuple] = set()
        self.rejection = ''

    def choose(self, grid: np.ndarray, geometry: tuple, pose: tuple,
               radius: float, *, scan: np.ndarray | None = None,
               reachable: np.ndarray | None = None) -> tuple[tuple, int, float] | None:
        self.rejection = ''
        # The raw costmap distinguishes inflated, lethal and unknown cells.
        # Only the physical-footprint escape may cross inflated cells.
        raw = reachable is not None
        if raw and scan is None:
            self.rejection = 'fresh live scan required'
            return None
        if self.anchor is not None:
            angle = pose[2]-self.anchor[2]
            if (math.dist(pose[:2], self.anchor[:2]) >= 0.12
                    or abs(math.atan2(math.sin(angle), math.cos(angle))) >= 0.25):
                self.anchor, self.used = None, set()
        resolution, ox, oy, yaw = geometry
        x, y, heading = pose
        c, s = math.cos(yaw), math.sin(yaw)
        u, v = c*(x-ox)+s*(y-oy), -s*(x-ox)+c*(y-oy)
        padding = math.ceil((RETREAT_DISTANCE+radius+0.20)/resolution)
        row, col = math.floor(v/resolution), math.floor(u/resolution)
        r0, r1 = max(0, row-padding), min(grid.shape[0], row+padding+1)
        c0, c1 = max(0, col-padding), min(grid.shape[1], col+padding+1)
        if r0 >= r1 or c0 >= c1:
            self.rejection = 'robot is outside the map'
            return None
        region = grid[r0:r1, c0:c1]
        rows, cols = np.nonzero(region >= 254 if raw else region != 0)
        bx = (cols+c0+0.5)*resolution
        by = (rows+r0+0.5)*resolution
        half_cell = resolution/2

        def clearance(a, b):
            # Distance to each blocked cell's square, including unobserved cells.
            edge = min(a, b, grid.shape[1]*resolution-a, grid.shape[0]*resolution-b)
            nearest = np.hypot(np.maximum(abs(bx-a)-half_cell, 0.0),
                               np.maximum(abs(by-b)-half_cell, 0.0))
            return min(edge, float(nearest.min(initial=math.inf)))

        start_clearance = clearance(u, v)
        # Escape crosses the planning buffer, but never the physical body.
        # scan_escape_clear and the live monitor still enforce stopping margins.
        floor = radius
        if start_clearance < floor:
            self.rejection = f'map clearance at robot {start_clearance:.2f} m; need {floor:.2f} m'
            return None
        if scan is None and start_clearance > radius+0.20:
            self.rejection = 'no nearby obstacle in map'
            return None
        # A distant mapped wall may get closer while escaping a nearby live
        # obstacle that is missing from the map. Still require its full clearance.
        map_margin = floor if raw else min(start_clearance, radius+0.20)-0.008
        better = []
        attempted = live_blocked = map_blocked = 0
        no_progress = 0
        for direction in (1, -1):
            for distance in (VERY_SHORT_RETREAT_M, SHORT_RETREAT_M, RETREAT_DISTANCE):
                key = (direction, distance)
                if key in self.used:
                    attempted += 1
                    continue
                steps = math.ceil(distance/min(resolution/4, 0.01))
                du = direction*math.cos(heading-yaw)*distance
                dv = direction*math.sin(heading-yaw)*distance
                end_row, end_col = math.floor((v+dv)/resolution), math.floor((u+du)/resolution)
                exits = bool(raw and 0 <= end_row < grid.shape[0] and 0 <= end_col < grid.shape[1]
                             and grid[end_row, end_col] < 253
                             and (grid[row, col] == 253 or not reachable[end_row, end_col]))
                if scan is not None and not scan_escape_clear(
                        scan, radius, direction, distance, require_gain=not exits):
                    live_blocked += 1
                    continue
                path = [clearance(u+du*i/steps, v+dv*i/steps) for i in range(steps+1)]
                # Half a sample interval covers possible clearance dips between samples.
                if (min(path) < max(floor + distance/(2*steps), map_margin)
                        or (scan is None and path[-1] < start_clearance+0.04)):
                    map_blocked += 1
                    continue
                if raw and not exits and path[-1] < start_clearance+0.025:
                    no_progress += 1
                    continue
                better.append((exits, -distance if exits else float(distance >= SHORT_RETREAT_M),
                               min(path[-1], radius+0.32)-0.20*distance, direction, distance))
        if not better:
            self.rejection = ', '.join(
                f'{count} {reason}' for count, reason in (
                    (live_blocked, 'rejected by live scan'),
                    (map_blocked, 'rejected by map clearance'),
                    (no_progress, 'did not open a route or gain map clearance'),
                    (attempted, 'already tried'),
                ) if count)
            return None
        _, _, _, direction, distance = max(better)
        return ((x+direction*distance*math.cos(heading),
                 y+direction*distance*math.sin(heading), heading), direction, distance)

    def record(self, pose: tuple, direction: int, distance: float) -> None:
        if self.anchor is None:
            self.anchor = pose
        self.used.add((direction, distance))
