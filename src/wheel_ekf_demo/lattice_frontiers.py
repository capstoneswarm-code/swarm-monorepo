"""Map and swept-rectangle checks for differential-drive frontier preflights."""

import math
import json
from collections.abc import Iterable, Sequence

import numpy as np

Pose = tuple[float, float, float]
Extents = tuple[float, float, float, float]
Geometry = tuple[float, float, float, float]


def angle_delta(end: float, start: float) -> float:
    return math.atan2(math.sin(end - start), math.cos(end - start))


class FootprintGrid:
    """Test every grid square touched by the axle-relative rectangle, including its interior."""

    def __init__(self, free: np.ndarray, geometry: Geometry, raw=None, *, outside_free=False):
        self.free = free
        self.raw = raw
        self.outside_free = outside_free
        self.last_block = None
        self.res, self.ox, self.oy, self.yaw = geometry
        self.cos, self.sin = math.cos(self.yaw), math.sin(self.yaw)

    def fits(self, pose: Pose, extents: Extents, margin: float = 0.0) -> bool:
        self.last_block = None
        x, y, yaw = pose
        dx, dy = x - self.ox, y - self.oy
        u, v = self.cos * dx + self.sin * dy, -self.sin * dx + self.cos * dy
        c, s = math.cos(yaw - self.yaw), math.sin(yaw - self.yaw)
        front, rear, left, right = extents
        # Offset from the axle to the geometric centre in the grid's axes.
        u += (c * (front - rear) - s * (left - right)) / 2
        v += (s * (front - rear) + c * (left - right)) / 2
        a, b = (front + rear) / 2 + margin, (left + right) / 2 + margin
        ex, ey = abs(c) * a + abs(s) * b, abs(s) * a + abs(c) * b
        epsilon = 1e-10  # Closed boundaries: contact with an occupied cell counts.
        j0, j1 = math.floor((u-ex-epsilon)/self.res), math.floor((u+ex+epsilon)/self.res)
        i0, i1 = math.floor((v-ey-epsilon)/self.res), math.floor((v+ey+epsilon)/self.res)
        if j0 < 0 or i0 < 0 or j1 >= self.free.shape[1] or i1 >= self.free.shape[0]:
            if not self.outside_free:
                self.last_block = "out-of-map footprint"
                return False
            j0, j1 = max(0,j0), min(self.free.shape[1]-1,j1)
            i0, i1 = max(0,i0), min(self.free.shape[0]-1,i1)
            if j0 > j1 or i0 > i1:
                return True
        window = self.free[i0:i1+1, j0:j1+1]
        if window.all():
            return True
        rows, cols = np.nonzero(~window)
        gx = (cols + j0 + 0.5) * self.res - u
        gy = (rows + i0 + 0.5) * self.res - v
        # The bounding window covers the grid axes. These are the other two
        # separating axes of a square and an oriented rectangle.
        half_cell = self.res * (abs(c) + abs(s)) / 2 + epsilon
        overlap = (np.abs(c*gx + s*gy) <= a + half_cell) & (np.abs(-s*gx + c*gy) <= b + half_cell)
        if overlap.any():
            index = int(np.flatnonzero(overlap)[0])
            row, col = int(rows[index]+i0), int(cols[index]+j0)
            value = None if self.raw is None else int(self.raw[row, col])
            self.last_block = f"blocked cell row={row} col={col} raw={value}"
            return False
        return True


def pose_fits(pose: Pose, extents: Extents, grids: Sequence[FootprintGrid], margin: float = 0.0) -> bool:
    return all(grid.fits(pose, extents, margin) for grid in grids)


def fitting_headings(x: float, y: float, start: Pose, angles: Sequence[float],
                     extents: Extents, grids: Sequence[FootprintGrid], margin: float = 0.) -> list[Pose]:
    bearing = math.atan2(y - start[1], x - start[0])
    # Try approach and current headings first, then headings along cross-corridors.
    targets = [bearing, start[2]]
    nearest = [min(angles, key=lambda h: abs(angle_delta(h, target))) for target in targets]
    ordered = dict.fromkeys([*nearest, *sorted(angles, key=lambda h: abs(angle_delta(h, bearing)) + .35 * abs(angle_delta(h, start[2])))])
    result = []
    for heading in ordered:
        pose = (x, y, heading)
        if pose_fits(pose, extents, grids, margin):
            result.append(pose)
            if len(result) == 4:
                break
    return result


def swept_path_problem(poses: Iterable[Pose], extents: Extents, grids: Sequence[FootprintGrid]) -> str | None:
    """Report the first failing pose/grid; preserve the conservative sweep."""
    def check(pose, margin=0.):
        for index, grid in enumerate(grids):
            if not grid.fits(pose, extents, margin):
                return (f"grid={'SLAM map' if index == 0 else 'global costmap'} "
                        f"pose=({pose[0]:.3f},{pose[1]:.3f},{math.degrees(pose[2]):.1f}deg) "
                        f"sweep_margin={margin:.4f}m {grid.last_block}")
        return None
    poses = iter(poses)
    start = next(poses, None)
    if start is None:
        return "empty trajectory"
    problem = check(start)
    if problem:
        return problem
    radius = math.hypot(max(extents[:2]), max(extents[2:]))
    step = min(grid.res for grid in grids) / 2
    for end in poses:
        dx, dy = end[0] - start[0], end[1] - start[1]
        turn = angle_delta(end[2], start[2])
        travel = math.hypot(dx, dy) + radius * abs(turn)
        if travel:
            problem = check(end)
            if problem:
                return problem
            count = max(1, math.ceil(travel / step))
            # Any body point moves at most this far from its interval midpoint.
            margin = travel / (2 * count)
            for index in range(count):
                t = (index + 0.5) / count
                mid = (start[0] + t*dx, start[1] + t*dy, start[2] + t*turn)
                problem = check(mid, margin)
                if problem:
                    return problem
        start = end
    return None


def swept_path_fits(poses: Iterable[Pose], extents: Extents, grids: Sequence[FootprintGrid]) -> bool:
    return swept_path_problem(poses, extents, grids) is None


def plan_poses(path, start: Pose, goal: Pose, tolerance: float) -> list[Pose]:
    """Require a finite, map-frame path joining the live start and requested goal."""
    if path.header.frame_id != "map" or not 1 <= len(path.poses) <= 8192:
        return []
    result = []
    for item in path.poses:
        p, q = item.pose.position, item.pose.orientation
        if item.header.frame_id not in ("", "map") or not all(
            math.isfinite(v) for v in (p.x, p.y, q.x, q.y, q.z, q.w)
        ) or abs(q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w - 1.0) > .01:
            return []
        result.append((p.x, p.y, math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))))
    if math.dist(start[:2], result[0][:2]) > .05 or math.dist(result[-1][:2], goal[:2]) > tolerance:
        return []
    if math.dist(start[:2], goal[:2]) > tolerance and math.dist(result[0][:2], result[-1][:2]) < .01:
        return []
    # The controller starts at the live pose; explicitly check that small
    # start-to-path connector. Do not invent a segment from the planner
    # endpoint to a requested goal that is within its allowed tolerance.
    return [start, *result]


def remaining_path(poses: Sequence[Pose], start: Pose, index: int, extents: Extents):
    """Advance monotonically along the accepted path, without jumping to distant loops.

    Search a short arc-length window; heading contributes to the metric for pivots.
    Return a connector from the live pose to the remaining path for revalidation.
    """
    if not poses or not 0 <= index < len(poses):
        raise ValueError("Missing accepted route")
    radius = math.hypot(max(extents[:2]), max(extents[2:]))
    def metric(a, b):
        return math.dist(a[:2], b[:2]) + radius * abs(angle_delta(a[2], b[2]))
    end, distance = index, 0.
    while end + 1 < len(poses) and distance < .25:
        distance += metric(poses[end], poses[end+1]); end += 1
    best = min(range(index, end+1), key=lambda i: metric(start, poses[i]))
    return best, [start, *poses[best:]]


def stopping_path_problem(poses, zone, obstacle_grids):
    """Screen planned motion against the actual configured StopZone bands.

    Known obstacles only: the separate full-body sweep still requires observed
    free costmap cells. Nominal segment velocity is estimated at the upper
    mini-demo speed; the actual controller/monitor remains authoritative.
    """
    bands = []
    for name in zone['velocity_polygons']:
        z = zone[name]
        xs, ys = zip(*json.loads(z['points']))
        bands.append((name, z, (max(xs),-min(xs),max(ys),-min(ys))))
    vmax = next(z['linear_max'] for name,z,_ in bands if name == 'straight_ahead')
    wmax = next(z['theta_max'] for name,z,_ in bands if name == 'pivot')
    for a,b in zip(poses,poses[1:]):
        dx,dy = b[0]-a[0], b[1]-a[1]
        dist = math.hypot(dx,dy); turn = angle_delta(b[2],a[2])
        if dist < .001 and abs(turn) < .005:
            continue
        v = 0. if dist < .001 else math.copysign(vmax, dx*math.cos(a[2]+turn/2)+dy*math.sin(a[2]+turn/2))
        # Reverse uses the configured lower reverse speed bound.
        if v < 0.:
            v = next(z['linear_min'] for name,z,_ in bands if name == 'straight_back')
        w = math.copysign(wmax,turn) if not v else max(-wmax,min(wmax,abs(v)*turn/max(dist,.001)))
        name, _, envelope = next((n,z,e) for n,z,e in bands if z['linear_min'] <= v <= z['linear_max'] and z['theta_min'] <= w <= z['theta_max'])
        problem = swept_path_problem([a,b], envelope, obstacle_grids)
        if problem:
            return f"predicted StopZone {name}: {problem}"
    return None
